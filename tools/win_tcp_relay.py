import socket
import sys
import threading

LISTEN_HOST = "0.0.0.0"
LISTEN_PORT = 8888
TARGET_HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.137.240"
TARGET_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8888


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
        remote = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        remote.connect((TARGET_HOST, TARGET_PORT))
        remote.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError as exc:
        print(f"[relay] connect {TARGET_HOST}:{TARGET_PORT} failed: {exc}", flush=True)
        client.close()
        return

    threading.Thread(target=pipe, args=(client, remote), daemon=True).start()
    threading.Thread(target=pipe, args=(remote, client), daemon=True).start()


def main():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((LISTEN_HOST, LISTEN_PORT))
    srv.listen(5)
    print(f"[relay] {LISTEN_HOST}:{LISTEN_PORT} -> {TARGET_HOST}:{TARGET_PORT}", flush=True)
    while True:
        c, _ = srv.accept()
        handle_client(c)


if __name__ == "__main__":
    main()
