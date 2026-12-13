import socket, json, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("127.0.0.1", 9870)); s.settimeout(0.5)
t0 = time.time(); last = None
while time.time() - t0 < 12:
    try:
        d, _ = s.recvfrom(65535)
    except socket.timeout:
        continue
    try:
        j = json.loads(d)
    except Exception:
        continue
    key = (j.get("nav_packets"), j.get("nav_mode"), round(j.get("nav_age_ms", 0)))
    if key != last:
        print("t=%5.2f nav_packets=%-4s nav_mode=%s nav_sent=%s nav_age_ms=%8.1f nav_tx_seq=%s"
              % (time.time()-t0, j.get("nav_packets"), j.get("nav_mode"), j.get("nav_sent"),
                 j.get("nav_age_ms", -1), j.get("nav_tx_seq")), flush=True)
        last = key
