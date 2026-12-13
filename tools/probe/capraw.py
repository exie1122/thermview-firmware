"""Capture frames to a .npy file (N, 62, 80) uint16 deci-Kelvin, plus a .seq.npy of device sequence numbers.
usage: capraw.py COMx seconds out.npy [REG=VAL ...]   e.g. 20=00 25=00 D0=00 for module filters off"""
import sys, time, struct, serial
import numpy as np

port, secs, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
regs = [tuple(int(x, 16) for x in a.split("=")) for a in sys.argv[4:]]
HDR = b"   #2808GFRA"


def frame(body):
    ln = "%04X" % (len(body) + 4)
    return ("   #%s%s%04X" % (ln, body, (sum(ln.encode()) + sum(body.encode())) & 0xFFFF)).encode()


s = serial.Serial(port, 115200, timeout=0.002, write_timeout=1)


def wreg(a, v):
    s.write(frame("WREG%02X%02X" % (a, v)))
    time.sleep(0.05)


wreg(0xB1, 0)
time.sleep(0.3)
for a, v in regs:
    wreg(a, v)
wreg(0xB4, 1)
s.reset_input_buffer()
wreg(0xB1, 3)
time.sleep(0.5)  # let filters settle and drop the first frames
s.reset_input_buffer()
buf = bytearray()
t0 = time.perf_counter()
while time.perf_counter() - t0 < secs:
    buf += s.read(65536)
wreg(0xB1, 0)
s.close()

frames, seqs = [], []
i = 0
while True:
    i = buf.find(HDR, i)
    if i < 0 or len(buf) < i + 12 + 10240:
        break
    body = bytes(buf[i + 12:i + 12 + 10240])
    seqs.append(struct.unpack_from("<I", body, 4)[0])
    frames.append(np.frombuffer(body, "<u2", 80 * 62, 320).reshape(62, 80))
    i += 12 + 10240
a = np.stack(frames)
np.save(out, a)
np.save(out.replace(".npy", ".seq.npy"), np.array(seqs))
gaps = np.diff(seqs)
print(f"{len(a)} frames, {len(a) / secs:.1f} fps, missing {int((gaps - 1).sum())}, mean {a.mean():.1f} dK")
