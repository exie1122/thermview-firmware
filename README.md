# Thermview firmware for the Waveshare ESP32-S3 thermal module

Faster firmware for Waveshare's ESP32-S3 thermal camera module (Meridian SenXor, 80×62), used over
USB with [Thermview](https://github.com/exie1122/thermview). Based on Waveshare's `senxorESP32S3`
demo: the `main` branch is their code unchanged (commit 33ec8e7), this branch has the changes.
Measured on the module over USB:

| | Stock | This firmware |
|---|---|---|
| Frame rate | 7.7 fps (3-frame averaging) | 29.4 fps |
| Capture end to frame on the PC, module filters on | 145 ms | 44 ms |
| Same, module filters off (Thermview denoises on the PC) | | 21 ms |

## Install

You need the module, a USB-C data cable, and Python 3 with `pip install esptool pyserial`.
Download `thermview-firmware.bin` from this repo's
[Releases](https://github.com/exie1122/thermview-firmware/releases) and `tools/nvs_set_str.py`.
Only the app and one setting are written; everything else on the module is kept.

1. Put the module in download mode: hold BOOT, tap RESET, let go of BOOT. A new serial port shows
   up (USB ID 303A:1001); it is `COMx` below.
2. Back up the whole flash, so you can go back to the stock firmware (modules ship with 2 or
   16 MB; `ALL` reads whatever is there):
   ```
   python -m esptool --chip esp32s3 -p COMx read_flash 0 ALL backup.bin
   ```
3. Switch the module from Wi-Fi to USB mode (setting `BFI_OP_MODE` = `1` in NVS namespace
   `meridian`):
   ```
   python -m esptool --chip esp32s3 -p COMx read_flash 0x9000 0x6000 nvs.bin
   python nvs_set_str.py nvs.bin meridian BFI_OP_MODE 1 nvs_usb.bin
   ```
   If it says the key is already present, the mode was set before (for example with Waveshare's
   BluFi app, `op_mode`); set it to USB there and skip `nvs_usb.bin` below.
4. Write the setting and the firmware:
   ```
   python -m esptool --chip esp32s3 -p COMx --after watchdog_reset write_flash 0x9000 nvs_usb.bin 0x10000 thermview-firmware.bin
   ```
   `--after watchdog_reset` matters: esptool's default reset leaves this board in download mode.
5. The module restarts and shows up as a SenXor EVK (USB ID 0416:B002) on another port. If it
   doesn't, tap RESET or replug it. Start Thermview; it finds the module and connects by itself.

Later updates need no buttons: `python tools/flash_app.py thermview-firmware.bin` opens the
module's port at 1200 baud, which reboots it into download mode, writes the app and restarts it.

To undo everything: download mode as in step 1, then
`python -m esptool --chip esp32s3 -p COMx --after watchdog_reset write_flash --flash_mode keep --flash_size keep --flash_freq keep 0 backup.bin`.
The sensor's own calibration is stored on the sensor, not in the ESP32's flash, so none of this
touches it.

Only USB mode has been tested with this firmware. Thermview turns the module's own filters off
when it connects and denoises on the PC instead; other SenXor software works too, but with the
module's filters on (44 ms).

## Changes

- **USB.** All CDC transfers start in the TinyUSB task (`tvTxPump` via `usbd_defer_func`). The stock
  code started them from two tasks on different cores; the DWC2 driver is not safe for that, so
  transfers got lost and the port froze. TinyUSB runs on core 0. Transfers are up to 512 bytes;
  this needs `CONFIG_TINYUSB_CDC_RX_BUFSIZE` >= 2x that, or TinyUSB never arms the OUT endpoint
  and host commands stall. If no frame data leaves for 1.5 s while the host is connected and the
  IN endpoint is not armed, the module records the USB registers (TVDG page 1) and restarts.
- **SPI.** `Drv_SPI_ReadWords` sets the bus up once per burst instead of once per pixel (ISR time
  19.3 -> 10.7 ms per frame); register access takes a spinlock. The data-ready ISR runs on core 0.
- **Sensor clock.** 3 MHz from the APB clock with Meridian's standard SenXorLib, instead of
  4 MHz with SenXorLib4M (`TV_SYSCLK_3M` in `CMakeLists.txt`). 29.4 fps instead of 22.7, same
  temperatures (within 0.04 K) and the same per-frame noise (3.4 K raw), so more frames for the
  same noise.
- **Kalman filter.** `updateEstimate` replaced (`-Wl,--wrap`) by a single-precision version,
  12.1 -> 2.6 ms per frame. Checked on the module against the library over 227 frames: every
  output pixel identical; about 13% of the internal P values differ by 1 ulp.
- **Send after processing.** Each frame is queued as soon as `DataFrameProcess` finishes it,
  instead of one loop later. Gated on the library's `DataProcessComplete` going 0 -> 1, because
  with averaging (register 0xB4 > 1) most passes only add the raw frame to a running sum.
- **Defaults.** 0xB4 = 1 (no averaging) at boot.

## Registers

0x3E (this firmware only) holds mode bits: bit 0 send after processing (default on), bit 1 stock
SPI reads, bit 2 Kalman verify (runs the library and the float version from the same state and
compares), bit 3 library Kalman. Frames carry 40 probe words in the unused first 160 bytes of
GFRA (magic 0x54564442); `tools/probe/tvtiming.py` decodes them. `TVDG` pages 0-4 hold reset
reason, panic and stall records (`tools/probe/tvdiag.py`).

## Build and flash from source

Built with ESP-IDF v5.4.4. On Windows, in PowerShell:

```
$env:IDF_PATH = "C:\esp\esp-idf-v5.4.4"     # your ESP-IDF folder
tools\idf.ps1 build                          # runs idf.py at low priority
python tools\flash_app.py                    # flashes senxorESP32S3\build\senxorESP32S3.bin
```

Elsewhere: `. $IDF_PATH/export.sh`, then `idf.py build` in `senxorESP32S3`.

`flash_app.py` writes the app partition only (0x10000), so NVS (USB mode, calibration) is kept.
No buttons: it sends a 1200-baud touch, the firmware resets into ROM download mode, and esptool
reboots it into the app afterwards. The stock firmware doesn't do the touch, and neither does a
broken app: hold BOOT and tap RESET while it waits. `FLASH_WAIT` sets how long it waits for the
port, in seconds (default 900).

## Probe tools (`tools/probe`, need pyserial and numpy)

- `tvtiming.py COMx secs B4 [REG=VAL...]`: fps, readout, processing, USB and latency breakdown.
- `bandtest.py COMx`: replays Thermview's option writes and flags broken or torn frames.
- `kverify.py COMx secs`: Kalman verify mode summary.
- `capraw.py COMx secs out.npy [REG=VAL...]`: records frames for offline work.
- `tvdiag.py COMx`, `framestats.py`, `stepper.py`: diagnostics.
