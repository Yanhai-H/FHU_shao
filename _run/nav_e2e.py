import json, socket, sys, time, threading

recv = []
stop = threading.Event()

def listen():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", 9870))
    s.settimeout(0.5)
    while not stop.is_set():
        try:
            d, _ = s.recvfrom(65535)
        except socket.timeout:
            continue
        try:
            recv.append((time.time(), json.loads(d)))
        except ValueError:
            pass

t = threading.Thread(target=listen, daemon=True)
t.start()
time.sleep(0.4)

snd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
def cmd(mode, vx, wz):
    snd.sendto(json.dumps({"mode": mode, "vx": vx, "wz": wz}).encode(), ("127.0.0.1", 9877))

# 阶段 A：不发任何指令（0~2s）→ 期望 nav_age_ms = -1、nav_sent = 0
time.sleep(2.0)
a = [j for _, j in recv]
first = a[-1] if a else {}
print("A 无指令:      nav_age_ms=%s nav_packets=%s nav_sent=%s nav_mode=%s"
      % (first.get("nav_age_ms"), first.get("nav_packets"), first.get("nav_sent"), first.get("nav_mode")))

# 阶段 B：发一条 0.45/-0.20（2~5s）→ 期望 nav_packets≈1，age 小
cmd(1, 0.45, -0.20)
time.sleep(3.0)
b = [j for _, j in recv][-1]
print("B 刚发指令:    nav_age_ms=%.1f nav_packets=%s nav_wz=%s nav_vx=%s"
      % (b.get("nav_age_ms", -1), b.get("nav_packets"), b.get("nav_wz"), b.get("nav_vx")))

# 阶段 C：停发 1.2s（>500ms 超时）→ 期望 age 涨过 500，nav_mode 应为 0（若串口活着）
time.sleep(1.2)
c = [j for _, j in recv][-1]
print("C 超时后:      nav_age_ms=%.1f nav_mode=%s nav_sent=%s"
      % (c.get("nav_age_ms", -1), c.get("nav_mode"), c.get("nav_sent")))

# 阶段 D：再发一条极端值，验证限幅记账（无串口时 nav_sent 仍为 0，但 packets 要涨）
cmd(1, 99.0, -99.0)
time.sleep(1.0)
d = [j for _, j in recv][-1]
print("D 极端值:      nav_packets=%s（包数应 +1）" % d.get("nav_packets"))
stop.set()
