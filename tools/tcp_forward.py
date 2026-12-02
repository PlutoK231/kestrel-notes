#!/usr/bin/env python3
"""
tcp_forward.py - forward one TCP port to another address (T8, Windows + WSL2 + Docker Desktop).

    python3 tools/tcp_forward.py LISTEN_HOST LISTEN_PORT TARGET_HOST TARGET_PORT

Why: with Docker Desktop, the simulator container's "--network host" is Docker's own VM, not the
laptop, so the control panel (port 8080 in that container) cannot be opened from Windows' browser
or WSL. tools/panel_port.sh starts this forwarder twice: inside the simulator container
(0.0.0.0:8180 -> 127.0.0.1:8080) and in a small published container (laptop's localhost:8080 ->
the Docker VM's 8180). Plain Python, no packages; one thread per connection.
"""

import socket
import sys
import threading


def pipe(a, b):
    try:
        while True:
            data = a.recv(65536)
            if not data:
                break
            b.sendall(data)
    except OSError:
        pass
    finally:
        for s in (a, b):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


def main():
    lh, lp, th, tp = sys.argv[1], int(sys.argv[2]), sys.argv[3], int(sys.argv[4])
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((lh, lp))
    srv.listen(64)
    print(f"forwarding {lh}:{lp} -> {th}:{tp}", flush=True)
    while True:
        c, _ = srv.accept()
        try:
            t = socket.create_connection((th, tp), timeout=5)
            t.settimeout(None)
        except OSError:
            c.close()
            continue
        threading.Thread(target=pipe, args=(c, t), daemon=True).start()
        threading.Thread(target=pipe, args=(t, c), daemon=True).start()


if __name__ == "__main__":
    main()
