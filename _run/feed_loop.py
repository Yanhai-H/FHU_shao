import socket, struct, time

RAW = '/home/feihu/sp_vision_25/_run/frames/camera_raw.jpg'
ANN = '/home/feihu/sp_vision_25/_run/frames/camera_annotated.jpg'
raw = open(RAW, 'rb').read()
ann = open(ANN, 'rb').read()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
fid = 1


def send(port, data, fid):
    CH = 1400
    n = (len(data) + CH - 1) // CH
    for i in range(n):
        s.sendto(b"IMG1" + struct.pack(">IHH", fid, i, n) + data[i * CH:(i + 1) * CH],
                 ("127.0.0.1", port))


while True:
    send(9874, raw, fid); fid += 1
    send(9875, ann, fid); fid += 1
    time.sleep(0.1)
