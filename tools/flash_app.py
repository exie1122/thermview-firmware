"""Flash build/senxorESP32S3.bin to the app partition (0x10000) only, keeping NVS.

If the module runs the Thermview firmware, opening its port at 1200 baud reboots it
into the ROM download mode. Otherwise hold BOOT and tap RESET; this waits for the
ROM port (303A:1001) to appear."""
import os, subprocess, sys, time
import serial, serial.tools.list_ports as lp

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "senxorESP32S3", "build", "senxorESP32S3.bin")
WAIT = float(os.environ.get("FLASH_WAIT", "900"))

def find(vid, pid):
    return [p.device for p in lp.comports() if p.vid == vid and p.pid == pid]

import threading
pending = []
def touch(dev):
    try:
        s = serial.Serial(dev, 1200); time.sleep(0.1); s.close()
        print(f"1200 baud touch on {dev}", flush=True)
    except Exception as e:
        print(f"touch on {dev} failed: {e}", flush=True)

t0 = time.time(); last = 0
print("waiting for the ROM download port (1200 baud touch, or hold BOOT and tap RESET)", flush=True)
flashed = False
while not flashed:
    if time.time() - t0 > WAIT:
        sys.exit("no download port appeared")
    rom = find(0x303A, 0x1001)
    if rom:
        # older Thermview builds give the ROM about one second before a watchdog reset, so start at once
        port = rom[0]
        print(f"download port {port} after {time.time() - t0:.1f} s", flush=True)
        base = [sys.executable, "-m", "esptool", "--chip", "esp32s3", "-p", port]
        r = subprocess.run(base + ["-b", "921600", "--before", "default_reset", "--after", "no_reset",
                                   "write_flash", "0x10000", BIN])
        if r.returncode == 0:
            flashed = True
            break
        print("esptool failed, retrying", flush=True)
        last = 0
        continue
    # a wedged camera can hang the open, so touch from a thread and retry every few seconds
    if time.time() - last > 4 and not any(t.is_alive() for t in pending):
        for dev in find(0x0416, 0xB002):
            th = threading.Thread(target=touch, args=(dev,), daemon=True); th.start(); pending.append(th)
        last = time.time()
    time.sleep(0.05)
# A reset from the USB-Serial/JTAG RTS line comes back in download mode on this board;
# the RTC watchdog reset boots the app. esptool then reports the vanished port, which is expected.
subprocess.run(base + ["--before", "no_reset", "--after", "watchdog_reset", "chip_id"],
               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
t1 = time.time()
while not find(0x0416, 0xB002):
    if time.time() - t1 > 20:
        sys.exit("flashed, but the camera port did not come back (tap RESET)")
    time.sleep(0.25)
print(f"camera port {find(0x0416, 0xB002)[0]} back after {time.time() - t1:.1f} s", flush=True)
