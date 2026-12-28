/*
 * NavBot ESP32 Firmware — Phase 1 & 2 Real-Time Bridge
 * - Drives L298N Dual H-Bridge via hardware LEDC PWM
 * - Reads MPU6050 (I2C GPIO 21/22) & HC-SR04 (GPIO 18/19)
 * - Streams sensor telemetry at 50 Hz over Wi-Fi UDP to ROS 2 host
 * - Receives motor PWM commands "L,R\n" (-255..255) with 500 ms watchdog stop
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include "secrets.h"

// -------- Wi-Fi & ROS 2 Host Config --------
const uint16_t UDP_PORT = 8888;

// -------- Pinout (Safe ESP32 DevKit GPIOs) --------
// Left Motor (L298N)
const int ENA_PIN = 25;
const int IN1_PIN = 26;
const int IN2_PIN = 27;
// Right Motor (L298N)
const int ENB_PIN = 32;
const int IN3_PIN = 33;
const int IN4_PIN = 14;
// HC-SR04 Ultrasonic
const int TRIG_PIN = 18;
const int ECHO_PIN = 19;
// MPU6050 I2C: SDA=21, SCL=22
const uint8_t MPU_ADDR = 0x68;

// PWM settings (ESP32 Arduino Core 2.x/3.x compatible)
const int PWM_FREQ = 1000;
const int PWM_RES  = 8; // 0..255
#if ESP_ARDUINO_VERSION_MAJOR < 3
const int CH_LEFT  = 0;
const int CH_RIGHT = 1;
#endif

WiFiUDP udp;
IPAddress remoteIP;
uint16_t remotePort = 0;
bool hasRemote = false;

unsigned long lastCmdMs = 0;
unsigned long lastTelemMs = 0;
const unsigned long WATCHDOG_MS = 500;
const unsigned long TELEM_INTERVAL_MS = 20; // 50 Hz

void setMotor(int inA, int inB, int pwmPin, int ch, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else if (speed < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }
  int duty = abs(speed);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pwmPin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void stopMotors() {
  setMotor(IN1_PIN, IN2_PIN, ENA_PIN, 0, 0);
  setMotor(IN3_PIN, IN4_PIN, ENB_PIN, 1, 0);
}

void initMPU6050() {
  Wire.begin(21, 22);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up
  Wire.endTransmission(true);
}

bool readMPU6050(float &ax, float &ay, float &az, float &gz_rad) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) < 14) return false;

  int16_t rawAx = (Wire.read() << 8) | Wire.read();
  int16_t rawAy = (Wire.read() << 8) | Wire.read();
  int16_t rawAz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // temp
  Wire.read(); Wire.read(); // gx
  Wire.read(); Wire.read(); // gy
  int16_t rawGz = (Wire.read() << 8) | Wire.read();

  ax = (rawAx / 16384.0f) * 9.80665f;
  ay = (rawAy / 16384.0f) * 9.80665f;
  az = (rawAz / 16384.0f) * 9.80665f;
  // +/-250 deg/s -> 131 LSB/(deg/s) -> rad/s
  gz_rad = (rawGz / 131.0f) * (PI / 180.0f);
  return true;
}

float readUltrasonicCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long dur = pulseIn(ECHO_PIN, HIGH, 15000); // 15 ms timeout (~2.5 m)
  if (dur == 0) return -1.0f;
  return dur * 0.0343f * 0.5f;
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(ENB_PIN, PWM_FREQ, PWM_RES);
#else
  ledcSetup(CH_LEFT, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA_PIN, CH_LEFT);
  ledcSetup(CH_RIGHT, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENB_PIN, CH_RIGHT);
#endif
  stopMotors();
  initMPU6050();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.localIP());

  udp.begin(UDP_PORT);
}

void loop() {
  // 1. Handle incoming motor commands: "L,R\n"
  int pktSize = udp.parsePacket();
  if (pktSize > 0) {
    char buf[64];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      remoteIP = udp.remoteIP();
      remotePort = udp.remotePort();
      hasRemote = true;

      int leftPwm = 0, rightPwm = 0;
      if (sscanf(buf, "%d,%d", &leftPwm, &rightPwm) == 2) {
        setMotor(IN1_PIN, IN2_PIN, ENA_PIN, 0, leftPwm);
        setMotor(IN3_PIN, IN4_PIN, ENB_PIN, 1, rightPwm);
        lastCmdMs = millis();
      }
    }
  }

  // 2. Watchdog safety stop
  if (millis() - lastCmdMs > WATCHDOG_MS) {
    stopMotors();
  }

  // 3. Stream telemetry at 50 Hz once ROS 2 host has pinged us
  if (hasRemote && (millis() - lastTelemMs >= TELEM_INTERVAL_MS)) {
    lastTelemMs = millis();
    float ax = 0, ay = 0, az = 0, gz = 0;
    bool imuOk = readMPU6050(ax, ay, az, gz);
    float distCm = readUltrasonicCm();

    char out[96];
    snprintf(out, sizeof(out), "T,%.3f,%.3f,%.3f,%.4f,%.1f,%d\n",
             ax, ay, az, gz, distCm, imuOk ? 1 : 0);
    udp.beginPacket(remoteIP, remotePort);
    udp.print(out);
    udp.endPacket();
  }
}
