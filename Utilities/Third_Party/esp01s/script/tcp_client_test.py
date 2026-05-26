#!python3
"""
TCP Client Test for ESP01s mDNS + TCP Server

Usage:
    python script/tcp_client_test.py                    # mDNS resolve esp01s.local
    python script/tcp_client_test.py --ip 192.168.x.x   # direct IP
    python script/tcp_client_test.py --port 3333        # custom port
    python script/tcp_client_test.py --interactive      # interactive mode
    python script/tcp_client_test.py --count 20         # ping count (default 10)
"""

import socket
import argparse
import time
import sys

HOSTNAME = "esp01s.local"
PORT = 3333

def mdns_resolve(hostname, timeout=3.0):
    try:
        ip = socket.gethostbyname(hostname)
        return (ip, PORT)
    except socket.gaierror:
        try:
            from zeroconf import Zeroconf, ServiceBrowser, ServiceStateChange
        except ImportError:
            return None
        found = []
        def on_change(zc, svc_type, name, state_change):
            if state_change is ServiceStateChange.Added:
                info = zc.get_service_info(svc_type, name)
                if info:
                    found.append((socket.inet_ntoa(info.addresses[0]), info.port))
        zc = Zeroconf()
        try:
            ServiceBrowser(zc, "_tcp.local.", handlers=[on_change])
            deadline = time.time() + timeout
            while time.time() < deadline and not found:
                time.sleep(0.1)
            return found[0] if found else None
        finally:
            zc.close()


def tcp_test(ip, port, count=10, interactive=False):
    print(f"\n{'='*50}")
    print(f"TCP Client Test - {ip}:{port}")
    print(f"{'='*50}\n")

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(5.0)

    try:
        sock.connect((ip, port))
        print(f"[OK] Connected to {ip}:{port}\n")
    except Exception as e:
        print(f"[ERR] Connection failed: {e}")
        return

    rtts = []
    success = 0
    fail = 0

    try:
        if interactive:
            print("[Interactive mode] Type messages, press Enter to send. Ctrl+C to quit.\n")
            sock.settimeout(1.0)
            while True:
                msg = input("> ")
                if not msg:
                    continue
                data = msg.encode()
                try:
                    start = time.time()
                    sock.sendall(data)
                    resp = b""
                    while not resp.endswith(data):
                        try:
                            chunk = sock.recv(256)
                            if not chunk:
                                break
                            resp += chunk
                        except socket.timeout:
                            break
                    rtt = (time.time() - start) * 1000
                    print(f"  RTT: {rtt:.1f}ms  Response: {resp.decode(errors='replace').strip()}")
                    rtts.append(rtt)
                except Exception as e:
                    print(f"  [ERR] {e}")

        else:
            for i in range(1, count + 1):
                msg = f"Hello from PC! ping #{i}"
                data = msg.encode()
                try:
                    start = time.time()
                    sock.sendall(data)
                    sock.settimeout(3.0)
                    resp = b""
                    while True:
                        try:
                            chunk = sock.recv(256)
                            if not chunk:
                                break
                            resp += chunk
                            if msg.encode() in resp:
                                break
                        except socket.timeout:
                            break
                    rtt = (time.time() - start) * 1000
                    sock.settimeout(5.0)
                    resp_str = resp.decode(errors="replace").strip()
                    rtts.append(rtt)
                    success += 1
                    print(f"  #{i:2d}  RTT:{rtt:7.1f}ms  [OK]  resp={resp_str[:60]}")
                except Exception as e:
                    fail += 1
                    print(f"  #{i:2d}  [FAIL] {e}")
                time.sleep(0.2)

    except KeyboardInterrupt:
        print("\n[Interrupted]")
    finally:
        sock.close()

    print(f"\n{'='*50}")
    print(f"Results: {success} success, {fail} failed")
    if rtts:
        print(f"RTT: min={min(rtts):.1f}ms  avg={sum(rtts)/len(rtts):.1f}ms  max={max(rtts):.1f}ms")
    print(f"{'='*50}\n")


def main():
    parser = argparse.ArgumentParser(description="TCP Client Test for ESP01s")
    parser.add_argument("--ip", help="ESP01s IP address (skip mDNS)")
    parser.add_argument("--port", type=int, default=PORT, help=f"TCP port (default: {PORT})")
    parser.add_argument("--count", type=int, default=10, help="Number of pings (default: 10)")
    parser.add_argument("--interactive", "-i", action="store_true", help="Interactive mode")
    args = parser.parse_args()

    if args.ip:
        ip = args.ip
        port = args.port
        print(f"[mDNS] Skipped, using IP: {ip}")
    else:
        print(f"[mDNS] Resolving {HOSTNAME}...")
        result = mdns_resolve(HOSTNAME)
        if result:
            ip, port = result
            print(f"[mDNS] Resolved: {ip}:{port}")
        else:
            print(f"[mDNS] Failed to resolve {HOSTNAME}")
            ip = input("Enter ESP01s IP address: ").strip()
            port = args.port

    tcp_test(ip, port, args.count, args.interactive)


if __name__ == "__main__":
    main()
