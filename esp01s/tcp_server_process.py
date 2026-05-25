import socket, time

s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("0.0.0.0", 8080))
s.listen(1)
s.settimeout(30)
print("TCP_SERVER_READY")
import sys; sys.stdout.flush()
try:
    c, a = s.accept()
    print(f"TCP_CLIENT_CONNECTED:{a}")
    sys.stdout.flush()
    c.settimeout(8)
    d = c.recv(4096)
    msg = d.decode(errors="replace")[:200]
    print(f"TCP_DATA_RECEIVED:{len(d)}B")
    print(msg)
    sys.stdout.flush()
    c.send(b"HTTP/1.1 200 OK\r\nContent-Length: 28\r\n\r\nHello from PC TCP Server!\r\n")
    print("TCP_REPLY_SENT")
    c.close()
except socket.timeout:
    print("TCP_TIMEOUT")
except Exception as e:
    print(f"TCP_ERROR:{e}")
    sys.stdout.flush()
s.close()
