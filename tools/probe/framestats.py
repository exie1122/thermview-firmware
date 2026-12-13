"""Compare image statistics between firmware modes (register 0x3E).
usage: framestats.py COMx seconds mode [mode ...]"""
import sys, time, struct, statistics as st, serial
port, secs = sys.argv[1], float(sys.argv[2]); modes = [int(m, 0) for m in sys.argv[3:]] or [0]
def frame(body):
    ln = "%04X" % (len(body) + 4)
    return ("   #%s%s%04X" % (ln, body, (sum(ln.encode()) + sum(body.encode())) & 0xFFFF)).encode()
s = serial.Serial(port, 115200, timeout=0.002, write_timeout=1)
def cmd(c, wait=0.1):
    s.write(frame(c)); time.sleep(wait); s.read(1 << 20)
cmd("WREGB100", 0.2); cmd("WREGB401")
P = b"   #2808GFRA"
for m in modes:
    cmd("WREG3E%02X" % m); cmd("WREGB103", 0.6); s.reset_input_buffer()
    buf = bytearray(); t0 = time.perf_counter()
    while time.perf_counter() - t0 < secs:
        buf += s.read(65536)
    cmd("WREGB100", 0.2)
    frames = []; pos = 0
    while True:
        i = buf.find(P, pos)
        if i < 0 or i + 12 + 10244 > len(buf): break
        pl = buf[i + 12: i + 12 + 10240]
        frames.append((struct.unpack_from("<40I", pl, 0), struct.unpack_from("<4960H", pl, 320))); pos = i + 12 + 10244
    if len(frames) < 3: print(f"mode {m}: only {len(frames)} frames"); continue
    px = [f[1] for f in frames]
    means = [sum(p) / len(p) for p in px]
    rough = [sum(abs(p[i] - p[i + 1]) for i in range(len(p) - 1) if (i + 1) % 80) / (62 * 79) for p in px]
    temporal = [sum(abs(a - b) for a, b in zip(p, q)) / 4960 for p, q in zip(px, px[1:])]
    dup = [sum(p[i] == p[i + 1] for i in range(len(p) - 1)) / 4959 for p in px]
    lo = min(min(p) for p in px); hi = max(max(p) for p in px)
    print(f"mode {m:#04x}: {len(frames)} frames, {(len(frames)-1)/secs:.1f} fps-ish | mean {st.mean(means):7.1f} (sd {st.pstdev(means):.2f}) "
          f"range {lo}..{hi} | neighbour diff {st.mean(rough):.2f} | frame-to-frame diff {st.mean(temporal):.2f} | equal neighbours {st.mean(dup)*100:.1f}%")
cmd("WREG3E00")
s.close()
