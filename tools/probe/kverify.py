"""Run the firmware's Kalman verify mode (register 0x3E bit 2) and report the differences.
usage: kverify.py COMx seconds"""
import sys, time, struct, serial

port, secs = sys.argv[1], float(sys.argv[2])


def frame(body):
    ln = "%04X" % (len(body) + 4)
    return ("   #%s%s%04X" % (ln, body, (sum(ln.encode()) + sum(body.encode())) & 0xFFFF)).encode()


s = serial.Serial(port, 115200, timeout=0.002, write_timeout=1)


def cmd(c, wait=0.1):
    s.write(frame(c))
    time.sleep(wait)
    s.read(1 << 20)


cmd("WREGB100", 0.2)
cmd("WREGB401")
cmd("WREG3E04")
cmd("WREGB103", 0.3)
s.reset_input_buffer()
buf = bytearray()
t0 = time.perf_counter()
while time.perf_counter() - t0 < secs:
    buf += s.read(65536)
cmd("WREGB100", 0.2)
cmd("WREG3E00")
s.close()

P = b"   #2808GFRA"
i = buf.rfind(P, 0, len(buf) - 10256)
if i < 0:
    sys.exit("no frame received")
d = struct.unpack_from("<40I", buf, i + 12)
print(f"verify frames {d[32]}: output pixels differing {d[33]} (max {d[34]} units), "
      f"P differing {d[35]} (max {d[36]} ulp), x differing {d[37]} (max {d[38]} ulp), "
      f"misc flags {d[39]:#x}, last pass {d[31] / 1000:.1f} ms")
