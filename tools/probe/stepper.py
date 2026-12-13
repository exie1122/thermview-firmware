import serial, sys, time
def frame(body):
    ln = "%04X" % (len(body) + 4)
    return ("   #%s%s%04X" % (ln, body, (sum(ln.encode()) + sum(body.encode())) & 0xFFFF)).encode()
s = serial.Serial(sys.argv[1], 115200, timeout=0.2, write_timeout=1)
print("open", flush=True)
def cmd(c, wait=0.15):
    t = time.perf_counter()
    try:
        s.write(frame(c))
    except serial.SerialTimeoutException:
        print(f"{c}: WRITE TIMEOUT", flush=True); sys.exit(2)
    time.sleep(wait); r = s.read(1 << 20)
    acks = [r[i:i+20] for i in range(len(r)) if r[i:i+4] == b"   #" and r[i+8:i+12] != b"GFRA"]
    print(f"{c}: {len(r)} bytes, {r.count(b'GFRA')} frames, acks {acks[:3]} in {(time.perf_counter()-t)*1000:.0f} ms", flush=True)
for c in sys.argv[2:]:
    if c.startswith("sleep"):
        time.sleep(float(c[5:])); r = s.read(1 << 20); print(f"{c}: {len(r)} bytes, {r.count(b'GFRA')} frames", flush=True)
    else:
        cmd(c)
s.close(); print("closed", flush=True)
