"""Read Thermview timing probes from a patched firmware over USB.
usage: tvtiming.py COMx [seconds] [B4] [REG=VAL ...]  (extra registers are restored afterwards)"""
import sys, time, struct, statistics as st, serial
port = sys.argv[1]; secs = float(sys.argv[2]) if len(sys.argv) > 2 else 6; div = int(sys.argv[3]) if len(sys.argv) > 3 else 1
def frame(body):
    ln = "%04X" % (len(body) + 4)
    return ("   #%s%s%04X" % (ln, body, (sum(ln.encode()) + sum(body.encode())) & 0xFFFF)).encode()
s = serial.Serial(port, 115200, timeout=0.002, write_timeout=1)
s.write(frame("WREGB100")); time.sleep(0.2); s.read(1 << 20)
s.write(frame("RREGB4")); time.sleep(0.1); r = s.read(4096); i = r.find(b"RREG"); b4 = int(r[i+4:i+6], 16)
def rreg(a):
    s.reset_input_buffer(); s.write(frame("RREG%02X" % a)); time.sleep(0.05); r = s.read(4096); i = r.find(b"RREG"); return int(r[i+4:i+6], 16)
extra = [(int(a, 16), int(v, 16)) for a, v in (x.split("=") for x in sys.argv[4:])]
saved = [(a, rreg(a)) for a, _ in extra]
for a, v in extra: s.write(frame("WREG%02X%02X" % (a, v))); time.sleep(0.05)
s.write(frame("WREGB4%02X" % div)); time.sleep(0.1)
s.write(frame("WREGB103")); time.sleep(0.8); s.reset_input_buffer()
buf = bytearray(); arrivals = []; t0 = time.perf_counter()
while time.perf_counter() - t0 < secs:
    n = s.read(65536)
    if n:
        buf += n; arrivals.append((time.perf_counter(), len(buf)))
s.write(frame("WREGB100")); time.sleep(0.2); s.read(1 << 20)
s.write(frame("WREGB4%02X" % b4)); time.sleep(0.1)
for a, v in saved: s.write(frame("WREG%02X%02X" % (a, v))); time.sleep(0.05)
s.close()
P = b"   #2808GFRA"; pos = 0; rows = []
while True:
    i = buf.find(P, pos)
    if i < 0 or i + 12 + 10244 > len(buf): break
    pl = buf[i + 12: i + 12 + 10240]
    d = struct.unpack_from("<40I", pl, 0)
    hdr_counter = struct.unpack_from("<H", pl, 160)[0]
    end = i + 12 + 10244
    host_t = next(t for t, l in arrivals if l >= end)
    rows.append((d, hdr_counter, host_t)); pos = end
rows = [r for r in rows if r[0][0] == 0x54564442]
if len(rows) < 3: sys.exit(f"only {len(rows)} instrumented frames")
M = 0xFFFFFFFF
def med(xs):
    xs = list(xs); return st.median(xs) / 1000.0 if xs else float("nan")
D = lambda a, b: (a - b) & M
pairs = list(zip(rows, rows[1:]))
out_fps = (len(rows) - 1) / (rows[-1][2] - rows[0][2])
print(f"B4={div} (was {b4}) {' '.join(sys.argv[4:])} (was {' '.join('%02X=%02X' % x for x in saved)}), {len(rows)} frames, output {out_fps:.2f} fps, mode {rows[-1][0][25]}")
isr_per = [D(b[0][2], a[0][2]) for a, b in pairs]
print(f"sensor frames captured per sent frame: {st.median(isr_per)}  (total captured {D(rows[-1][0][2], rows[0][0][2])} for {len(rows)-1} sent)")
print(f"captured frame readout (first to last DATA_AV): {med(D(r[0][18], r[0][17]) for r in rows if r[0][16]):6.1f} ms")
print(f"start-to-start of consecutive captures:        {med(D(r[0][26], r[0][27]) for r in rows):6.1f} ms")
print(f"end of capture -> next capture start:          {med(D(r[0][26], r[0][28]) for r in rows):6.1f} ms")
print(f"ISR busy per captured frame: {st.median([D(b[0][8], a[0][8]) / max(1, D(b[0][2], a[0][2])) for a, b in pairs])/1000:.1f} ms")
print(f"loop period between sends:   {med(D(b[0][4], a[0][4]) for a, b in pairs):6.1f} ms")
print(f"loops per send:              {st.median([D(b[0][23], a[0][23]) for a, b in pairs])}")
print(f"DataFrameProcess:            {med(r[0][7] for r in rows[1:]):6.1f} ms   (process calls per send {st.median([D(b[0][24], a[0][24]) for a, b in pairs])})")
print(f"  of which filters:          {med(r[0][12] for r in rows):6.1f} ms (STARK {med(r[0][13] for r in rows):.1f}, median {med(r[0][14] for r in rows):.1f}, KXMS {med(r[0][15] for r in rows):.1f})")
print(f"queue -> USB task:           {med(D(r[0][9], r[0][6]) for r in rows):6.1f} ms")
print(f"wait for FIFO room:           {med(b[0][30] for a, b in pairs):6.1f} ms")
print(f"frame in FIFO -> sent:        {med(b[0][11] for a, b in pairs):6.1f} ms")
print(f"frames dropped as stale:      {D(rows[-1][0][29], rows[0][0][29])}")
tagged = [r for r in rows if r[0][16]]
if tagged:
    print(f"capture end -> queued:       {med(D(r[0][6], r[0][18]) for r in tagged):6.1f} ms   (tagged {len(tagged)}/{len(rows)})")
    lat = [D(b[0][10], a[0][18]) for a, b in pairs if a[0][16]]
    print(f"capture end -> USB done:     {med(lat):6.1f} ms")
    print(f"capture start -> USB done:   {med(D(b[0][10], a[0][17]) for a, b in pairs if a[0][16]):6.1f} ms")
    gaps = [D(r[0][2], r[0][16]) & 0xFFFF for r in tagged]
    print(f"sent frame is N captures old: {st.median(gaps)}  (newest captured seq minus sent tag)")
print(f"Kalman update:               {med(r[0][31] for r in rows):6.2f} ms")
k = rows[-1][0]
if k[32]:
    print(f"Kalman verify: {k[32]} frames; output pixels differing {k[33]} (max {k[34]} units), "
          f"P differing {k[35]} (max {k[36]} ulp), x differing {k[37]} (max {k[38]} ulp), other {k[39]:#x}")
idx = lambda v: f"C{v & 0xFF} P{(v >> 8) & 0xFF} T{(v >> 16) & 0xFF} S{v >> 24}"
for r in rows[1:4]:
    d = r[0]
    print("  idx before rx", idx(d[19]), "| after rx", idx(d[20]), "| after getptr", idx(d[21]), "| after process(prev)", idx(d[22]), "| tag", d[16], "newest", d[2])
