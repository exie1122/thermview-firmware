"""Replay Thermview's option writes during capture and flag banded, torn or out-of-range frames.
usage: bandtest.py COMx [mode]    mode = value for register 0x3E (default: leave as booted)"""
import sys, time, struct, serial
import numpy as np

port = sys.argv[1]
mode = sys.argv[2] if len(sys.argv) > 2 else None
W, H = 80, 62
HDR = b"   #2808GFRA"


def frame(body):
    ln = "%04X" % (len(body) + 4)
    return ("   #%s%s%04X" % (ln, body, (sum(ln.encode()) + sum(body.encode())) & 0xFFFF)).encode()


s = serial.Serial(port, 115200, timeout=0.002, write_timeout=1)
buf = bytearray()
frames = []          # (time, scenario, pixels, dbg)
scen = "start"


def pump(secs):
    global buf
    t_end = time.perf_counter() + secs
    while time.perf_counter() < t_end:
        buf += s.read(65536)
        while True:
            i = buf.find(HDR)
            if i < 0:
                buf = buf[-16:]
                break
            if len(buf) < i + 12 + 10240 + 4:
                buf = buf[i:]
                break
            body = bytes(buf[i + 12:i + 12 + 10240])
            buf = buf[i + 12 + 10240:]
            dbg = struct.unpack_from("<40I", body, 0)
            px = np.frombuffer(body, "<u2", W * H, 320).reshape(H, W).astype(np.float64)
            frames.append((time.perf_counter(), scen, px, dbg))


def wreg(a, v):
    s.write(frame("WREG%02X%02X" % (a, v)))


wreg(0xB1, 0)
time.sleep(0.3)
s.reset_input_buffer()
if mode:
    wreg(0x3E, int(mode, 16))
wreg(0xB4, 1)
wreg(0xB1, 3)
pump(1.5)

STEPS = [
    ("filter Off", [(0x25, 0), (0x20, 0), (0xD0, 0)]),
    ("filter Low", [(0x20, 3), (0x25, 1), (0xD0, 2), (0xD0, 3)]),
    ("filter High", [(0x25, 3), (0x20, 3), (0xD0, 0)]),
    ("filter Low", [(0x20, 3), (0x25, 1), (0xD0, 2), (0xD0, 3)]),
    ("rate 1/2", [(0xB4, 2)]),
    ("rate 1/3", [(0xB4, 3)]),
    ("rate full", [(0xB4, 1)]),
    ("gain auto", [(0xB9, 1)]),
    ("gain 0.5", [(0xB9, 3)]),
    ("gain 1.0", [(0xB9, 0)]),
]
for name, writes in STEPS:
    scen = name
    for a, v in writes:
        wreg(a, v)
    pump(1.5)
wreg(0xB1, 0)
time.sleep(0.2)
s.close()


def band(px):
    rows = px.mean(axis=1)
    cols = px.mean(axis=0)
    dr = np.abs(np.diff(rows))
    dc = np.abs(np.diff(cols))
    return dr.max(), np.median(dr), dc.max(), np.median(dc)


prev = None
print(f"{len(frames)} frames")
print("scenario      n   bad  range(dK)        rowjump max/med  coljump max/med  torn")
for name in ["start"] + [n for n, _ in STEPS]:
    pass
seen = []
for name in ["start"] + [n for n, _ in STEPS]:
    if name not in seen:
        seen.append(name)
for name in seen:
    fs = [f for f in frames if f[1] == name]
    if not fs:
        continue
    bad = 0
    torn = 0
    worst = (0, 0, 0, 0)
    lo, hi = 1e9, -1e9
    for t, sc, px, dbg in fs:
        lo, hi = min(lo, px.min()), max(hi, px.max())
        b = band(px)
        if px.min() < 2000 or px.max() > 4500:
            bad += 1
        if b[0] > worst[0]:
            worst = b
        if prev is not None:
            dr = np.abs(px - prev).mean(axis=1)
            if dr.max() > 20 * max(1.0, np.median(dr)) and dr.max() > 30:
                torn += 1
        prev = px
    print(f"{name:12s} {len(fs):3d} {bad:4d}  {lo:6.0f}..{hi:6.0f}   {worst[0]:7.1f}/{worst[1]:5.1f}    {worst[2]:7.1f}/{worst[3]:5.1f}   {torn}")

# Dump the worst frame by row jump for a look
w = max(frames, key=lambda f: band(f[2])[0])
np.save("worst_frame.npy", w[2])
print("worst row-jump frame in", w[1], "seq", w[3][1], "mode", w[3][25])
