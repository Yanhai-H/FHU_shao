import socket, json, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("127.0.0.1", 9877)); s.settimeout(0.5)
t0 = time.time(); n = 0; last = None
while time.time() - t0 < 10:
    try:
        d, _ = s.recvfrom(2048)
    except socket.timeout:
        continue
    n += 1; p = json.loads(d); key = (p["mode"], p["vx"], p["wz"])
    if key != last:
        print("t=%5.2fs seq=%-4d mode=%d vx=%+.2f wz=%+.2f" % (time.time()-t0, p["seq"], *key), flush=True)
        last = key
print("总计 %d 包，平均 %.1f Hz" % (n, n/10.0), flush=True)
