import socket, json, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("127.0.0.1", 9877)); s.settimeout(0.3)
t0 = time.time(); n = 0; last = None
while time.time() - t0 < 12:
    try:
        d, _ = s.recvfrom(2048)
    except socket.timeout:
        continue
    n += 1; p = json.loads(d)
    k = (p["mode"], round(p["vx"], 3), round(p["wz"], 3))
    if k != last:
        print("t=%5.2fs mode=%d vx=%+.3f wz=%+.3f" % (time.time() - t0, *k), flush=True)
        last = k
print("总包数 %d" % n, flush=True)
