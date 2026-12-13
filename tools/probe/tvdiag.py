"""Read the Thermview firmware diagnostics (TVDG pages 0-4)."""
import sys, time, serial
REASONS = {0: "unknown", 1: "power on", 2: "external pin", 3: "software", 4: "panic", 5: "int wdt", 6: "task wdt",
           7: "other wdt", 8: "deep sleep", 9: "brownout", 10: "sdio", 11: "usb", 12: "jtag"}
def frame(body):
    ln = "%04X" % (len(body) + 4)
    return ("   #%s%s%04X" % (ln, body, (sum(ln.encode()) + sum(body.encode())) & 0xFFFF)).encode()
s = serial.Serial(sys.argv[1], 115200, timeout=0.5, write_timeout=1)
def page(p):
    s.reset_input_buffer(); s.write(frame("TVDG" + (str(p) if p else ""))); time.sleep(0.2); r = s.read(4096)
    i = r.find(b"TVDG")
    if i < 0: sys.exit(f"no TVDG reply: {r[:80]!r}")
    ln = int(r[i - 4:i], 16) - 8
    h = r[i + 4:i + 4 + ln]
    return [int(h[k:k + 8], 16) for k in range(0, len(h), 8)]
v = page(0)
names = ["reset", "uptime_ms", "heap_int", "heap_int_min", "heap_psram", "panics", "core", "exception", "pc", "a0", "a1", "exccause", "excvaddr"]
for n, x in zip(names, v):
    print(f"{n:13s} {x:#010x} {x}" + (f"  ({REASONS.get(x, '?')})" if n == "reset" else ""))
print("panic bt     ", " ".join(f"{x:#010x}" for x in v[13:] if x))
w = page(1)
print(f"wedges {w[0]}, age {w[1]} ms, reason {w[2]}, cmd {b''.join(x.to_bytes(4, 'little') for x in w[3:7])!r}")
regn = ["GINTSTS", "GINTMSK", "DAINT", "DAINTMSK", "DIEPEMPMSK", "DIEPMSK", "EP0 DIEPCTL", "EP0 DIEPINT", "EP0 DIEPTSIZ", "EP0 DTXFSTS",
        "EP2 DIEPCTL", "EP2 DIEPINT", "EP2 DIEPTSIZ", "EP2 DTXFSTS", "EP2 DOEPCTL", "EP2 DOEPTSIZ"]
for n, x in zip(regn, w[7:23]):
    print(f"  {n:13s} {x:#010x}")
for p, name in zip((2, 3, 4), ("TinyUSB", "senxorTask", "usbSerialTask")):
    print(f"{name:13s}", " ".join(f"{x:#010x}" for x in page(p) if x))
