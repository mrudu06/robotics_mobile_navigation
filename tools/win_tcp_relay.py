import re
import socket
import subprocess
import sys
import threading

LISTEN_HOST = "0.0.0.0"
LISTEN_PORT = 8888
ESP32_MAC = "5c-01-3b-be-ae-f4"
DEFAULT_IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.137.93"
TARGET_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8888


def candidate_ips() -> list[str]:
    ips = []
    try:
        out = subprocess.check_output(["arp", "-a"], text=True, stderr=subprocess.DEVNULL)
        for line in out.splitlines():
            if ESP32_MAC in line.lower():
                m = re.search(r"(192\.168\.137\.\d+)", line)
                if m and m.group(1) not in ips:
                    ips.append(m.group(1))
    except Exception:
        pass
    if DEFAULT_IP not in ips:
        ips.append(DEFAULT_IP)
    return ips


def connect_esp32() -> tuple[socket.socket, str]:
    last_exc = OSError("No candidate ESP32 IPs")
    for ip in candidate_ips():
        try:
            remote = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            remote.settimeout(0.5)
            remote.connect((ip, TARGET_PORT))
            remote.settimeout(None)
            remote.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return remote, ip
        except OSError as exc:
            last_exc = exc
            try:
                remote.close()
            except OSError:
                pass
    raise last_exc


def pipe(src: socket.socket, dst: socket.socket):
    try:
        while True:
            data = src.recv(1024)
            if not data:
                break
            dst.sendall(data)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.close()
            except OSError:
                pass


def handle_client(client: socket.socket):
    try:
        remote, target_ip = connect_esp32()
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"[relay] bridged client -> {target_ip}:{TARGET_PORT}", flush=True)
    except OSError as exc:
        print(f"[relay] connect failed ({candidate_ips()}): {exc}", flush=True)
        client.close()
        return

    threading.Thread(target=pipe, args=(client, remote), daemon=True).start()
    threading.Thread(target=pipe, args=(remote, client), daemon=True).start()


def main():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((LISTEN_HOST, LISTEN_PORT))
    srv.listen(5)
    print(f"[relay] {LISTEN_HOST}:{LISTEN_PORT} (candidates {candidate_ips()})", flush=True)
    while True:
        c, _ = srv.accept()
        handle_client(c)


if __name__ == "__main__":
    main()
