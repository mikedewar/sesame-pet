# Camera build history

Everything learned getting the Waveshare ESP32-S3-CAM-OV5640 to deliver a usable MJPEG stream. Kept as a narrative so the next person (likely future-me) can skip the dead ends.

Context: the board was delivered with the factory LVGL-launcher firmware. The goal was a clean MJPEG stream at ~800×600, on Mike's LAN, surviving reflashes and dropped clients.

The journey had three big phases:

1. **Getting the stock Waveshare `01_simple_video_server` example to build and boot at all** (six independent fixes).
2. **Chasing a YUV422 byte-slip glitch** that looked like a hardware fault but was an S3 silicon limitation.
3. **Porting the driver** from Espressif's new `esp_video` component to the legacy `esp32-camera` v2.2.0 — the only route that actually works on S3 + DVP.

Plus a scatter of smaller gotchas on top.

---

## Phase 1 — six fixes to make `01_simple_video_server` build and boot

The Waveshare "simple video server" example is where everyone starts. Out-of-the-box it fails in six distinct places. Each had to be found and fixed before the first frame appeared.

### Fix 1: PSRAM config

`sdkconfig.defaults` ships with quad-SPI PSRAM settings. This board has **Octal PSRAM at 80 MHz**. The result of leaving it on quad is subtle — boots, then crashes the moment the camera driver allocates a DMA buffer.

```
CONFIG_SPIRAM=y
CONFIG_SPIRAM_MODE_OCT=y
CONFIG_SPIRAM_SPEED_80M=y
```

### Fix 2: Flash size

Default is 2 MB. This board has **16 MB**. The partition table reserves 5 MB for `factory` + a 5900 KB `model` spiffs partition (left over from `02_esp_sr`), so flashing fails before the app even starts.

```
CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y
```

### Fix 3: USB-serial-JTAG console

Default routes `ESP_LOG` to UART0 pins, which aren't exposed. Logs are silent, boot looks dead.

```
CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y
```

### Fix 4: Enable the customised dev-board pin map

```
CONFIG_EXAMPLE_SELECT_CUSTOMIZED_DEV_BOARD=y
```

Without this, Kconfig silently falls back to a different Waveshare SKU's pin map (one that targets a smaller sensor board), and all of your `CONFIG_EXAMPLE_DVP_*_PIN` overrides are ignored. Camera init succeeds, DMA starts, frames arrive — all noise, because XCLK/PCLK/D0–D7 are wrong.

### Fix 5: Call `bsp_io_expander_init()` at boot

This is the big one. The board's CH32V003 IO expander gates the OV5640's power rail. `main()` in the vanilla example **does not call `bsp_io_expander_init()`**. The function exists as a weak symbol in the BSP; nothing invokes it; result: camera has no VCC, SCCB reads come back all-ones, driver says "sensor not found."

Fix: call it explicitly at the top of `app_main()`:

```c
#include "bsp/esp-bsp.h"
void app_main(void) {
    ESP_ERROR_CHECK(bsp_io_expander_init());
    // ... rest of init
}
```

### Fix 6: Remove the `gc0308.h` include

`main.c` includes `gc0308.h` — a different sensor's driver header — alongside OV5640. If both are enabled in the component config, link fails with duplicated function names. Delete the include, delete the `CONFIG_CAMERA_OV2640=y` + `CONFIG_CAMERA_GC0308=y` lines, leave only OV5640.

---

After these six fixes: boot logs, Wi-Fi joins, camera initialises, HTTP server comes up. A frame appears at `:81/stream`.

Then the fun began.

---

## Phase 2 — the YUV422 byte-slip glitch

**Symptom:** every third or fourth frame had the top ~1/4 of the image shifted horizontally by one byte. Colour cast was correct, luminance was correct, but the Cb/Cr bytes were offset by one — so the chroma smeared diagonally.

**Not** tearing. **Not** sync loss. **Not** PSRAM bandwidth. The frame boundary was perfect. The HSYNC was perfect. The glitch rode along inside a frame.

### Things tried that DIDN'T help

- **Reseat the FPC ribbon.** Original hypothesis: intermittent data-line contact. No effect, and the fault was perfectly reproducible, not random.
- **Lower XCLK rate** (20 → 10 → 6 MHz). The hypothesis was PCLK phase margin. No effect — glitch rate was identical at every XCLK.
- **PCLK divider changes** in the sensor. No effect.
- **DMA buffer count up to 4** (from 2). No effect — if anything, slightly worse because more frames in flight.
- **Cache coherence** — adding `Cache_Invalidate_Range` before reading frame buffers. No effect.
- **Change flash SPI mode** (DIO vs QIO). No effect (as expected, but tried).

### Things tried that PARTIALLY helped

- **OV5640 register `0x4740 ← 0x22` (PCLK polarity flip).** Reduced the slip rate from ~1 in 4 frames to ~1 in 20 frames. Not a fix, but a strong signal: the issue is at the PCLK edge, not in DMA or the sensor's YUV pipeline.

### Root cause

The ESP32-S3's LCD_CAM peripheral — the on-chip DMA engine that pulls DVP data into memory — **does not reset its byte phase on HSYNC**. Instead it latches on PCLK rising edges continuously for the whole frame. If PCLK ever mis-counts by one cycle during HBLANK (and the datasheet allows PCLK to drift during HBLANK, strictly speaking), the LCD_CAM's byte counter is now one byte ahead of where the sensor thinks it is. YUV422 is a **two-byte repeating unit** (Y Cb / Y Cr / Y Cb / ...) — a one-byte slip swaps Y with Cb/Cr for the rest of the line.

This is an S3 silicon limitation, confirmed indirectly in Espressif forum threads and present in the ESP32-P4's later I²S-cam block too. The polarity flip at reg 0x4740 helps because it moves the sampling point further from the ambiguous PCLK transition.

**There is no software fix for YUV on S3 + DVP.**

### The workaround that actually works

Switch the pipeline to **JPEG-on-sensor**. The OV5640 has a hardware JPEG encoder; configure it to emit JPEG-compressed byte streams instead of YUV422. Now the LCD_CAM is DMAing an opaque byte stream that doesn't care about Y/Cb/Cr alignment — a one-byte slip at HBLANK has no two-byte-pair invariant to violate. The JPEG decoder on the client side handles it.

Config:

```c
camera_config_t config = { /* ... */ };
config.pixel_format = PIXFORMAT_JPEG;
config.frame_size   = FRAMESIZE_SVGA;   // 800×600
config.jpeg_quality = 12;               // 0 best / 63 worst; 12 is a decent tradeoff
config.fb_count     = 2;
config.grab_mode    = CAMERA_GRAB_LATEST;
config.xclk_freq_hz = 20 * 1000 * 1000; // 20 MHz
```

Clean frames. Finally.

### Replica board test

To rule out "our specific unit is broken," a second identical board was flashed and showed **exactly the same YUV422 slip pattern** under YUV422 mode, and exactly the same clean frames under JPEG mode. Not our hardware. It's the S3.

---

## Phase 3 — driver port: `esp_video` → legacy `esp32-camera`

This is where it got worse before it got better.

Espressif's current recommendation for camera work on ESP-IDF v5 is the new `esp_video` component (v4L2-style, video-device-based). Waveshare's examples use `esp_video` v1.4.1. **It does not work for DVP on the ESP32-S3.**

### What fails under `esp_video` on S3+DVP

- JPEG mode: sensor init succeeds, first frame arrives truncated (~2 KB vs expected ~30 KB), subsequent frames alternate truncated/empty.
- The internal path assumes the S3's LCD_CAM can be queried for "end of frame" via a signal that the S3 doesn't actually expose on DVP — only on the newer MIPI-CSI path (hence "works on the P4").
- No amount of pixel-format / buffer-count / clock tweaking rescues it.

Espressif's GitHub issues (early-mid 2026) confirm this is a known limitation: `esp_video` on S3 supports MIPI-CSI (the P4 has it, the S3 doesn't), and officially supports USB cams on S3 but not DVP.

### Port to legacy `esp32-camera` v2.2.0

The legacy `espressif/esp32-camera` component (used all over the ESP32-CAM AI-Thinker clone universe since ~2019) talks to LCD_CAM directly and handles the quirks by hand. Dropped in:

```yaml
# idf_component.yml
dependencies:
  espressif/esp32-camera: ^2.2.0
```

Remove `esp_video` from dependencies. Rewrite the camera init call to use `esp_camera_init(&config)` and the frame-pull loop to use `esp_camera_fb_get()` / `esp_camera_fb_return()`.

Immediately started working. The byte-slip workaround (JPEG-on-sensor from Phase 2) carried straight over.

### Side-effect: USB reset works again

Under `esp_video`, something in the init sequence left USB-serial-JTAG in a state where `esptool --before default_reset` couldn't actually reset the chip. Workflow was: physical unplug/replug the USB cable between every flash.

Under legacy `esp32-camera`, USB reset works. Normal `idf.py flash` loops are back on the menu. Reason unknown — probably something in how `esp_video` reconfigures the USB-JTAG unit during its probe sequence.

---

## Smaller fixes layered on top

### Autofocus

OV5640 has a voice-coil AF motor that needs microcode loaded into the sensor's on-board MCU before focus commands work. Espressif ships the blob as part of `esp32-camera`. Enable with:

```c
esp_camera_af_init();           // loads the blob
esp_camera_af_single();         // one-shot AF
// or esp_camera_af_continuous() for AF tracking
```

Without `af_init()`, the sensor stays focused at infinity, which is fine for lanscape but terrible for anything under ~2 m.

### VFlip / mirror

The camera, as mounted on the robot, sends an upside-down mirrored image. Fix at the sensor, not in post:

```c
sensor_t *s = esp_camera_sensor_get();
s->set_vflip(s, 1);
s->set_hmirror(s, 1);
```

Costs no CPU time — the sensor does it internally before the ISP.

### Stream wedge (unresolved)

After the first clean frames, running the stream for ~hours or dropping a client mid-stream would wedge `:81/stream`: the httpd worker thread blocked in `httpd_resp_send_chunk` forever, holding the current framebuffer and preventing the next `fb_get` from completing. `:81/capture` kept working (one-shot). Only recovery today is a USB power-cycle.

Possible fixes (not yet tried):

- Set `httpd_config.send_timeout` and recv_timeout to small values.
- Watchdog task that rate-checks frame flow and reboots/resets the http server if no frame has been sent in N seconds.
- Keep-alive pings in the MJPEG stream.

### DHCP IP drift

The firmware doesn't reserve its IP. Lease has landed on `.26` (2026-12-13) and `.36` (2026-12-14) so far. The stream proxy on the Pi (`esp32-cam-proxy.service`) reads `ESP32_CAM_IP` from env and needs restarting when the lease changes. Recovery recipe: `sudo arp-scan --localnet | grep 90:70:69:fe:57:28` → set env → restart proxy.

Longer-term: DHCP reservation in the eero, or static IP in firmware. Neither done yet.

### mDNS doesn't work

The example declares an mDNS name (`esp-web.local`) but the service doesn't actually respond on the LAN. Something in the mdns init is being skipped or stepped on. Haven't dug in. Use IP, not hostname.

### PWR button recovery, esptool.py hard_reset

The PWR button on this board is **soft-latch**, not reset. Unplugging USB can leave the board latched off; replugging just enumerates the always-on USB-JTAG unit, giving the illusion the board is alive when the CPU isn't actually running. See [`hardware/esp32-s3-cam.md`](hardware/esp32-s3-cam.md#pwr-button-is-soft-off-not-reset).

Recovery, no physical touch needed:

```bash
esptool.py --chip esp32s3 --port /dev/ttyACM0 \
  --before default_reset --after hard_reset run
```

### esptool missing stub flasher

On Debian, `esptool`'s Python package doesn't ship with `stub_flasher_32s3.json` (or s2/32/s3beta2). Without the stub, `read_flash` runs at ROM speed — around **3 KB/s regardless of baud**. Copy the JSON files from upstream esptool v4.7.0's `espressif/esptool/targets/stub_flasher/` directory into `/usr/lib/python3/dist-packages/esptool/targets/stub_flasher/`.

---

## Durable lessons

- **For any new ESP32 camera board, start with legacy `esp32-camera`, not `esp_video`.** Only move to `esp_video` on P4 / MIPI-CSI hardware where it's actually designed to run.
- **Default to JPEG-on-sensor on the S3.** YUV-anything is a trap on S3+DVP.
- **The IO expander is a mandatory boot step on this board.** `bsp_io_expander_init()` is not called by the stock example and the camera has no power until it is.
- **PWR button is soft-latch. USB is JTAG-only.** Unplugging doesn't necessarily power-cycle the ESP32; `esptool --after hard_reset` is the no-touch recovery.
- **mDNS is unreliable on the Waveshare example firmware.** Use MAC-based IP discovery.
- **Replica-board testing catches "it's broken, no it's the silicon" fast.** A second identical unit paid for itself.

---

## References

- Board reference: [`hardware/esp32-s3-cam.md`](hardware/esp32-s3-cam.md)
- Full topology: [`wiring.md`](wiring.md)
- Memory files on pi-diane: `esp32s3-cam-project.md`, `esp32s3-cam-glitch-investigation-2026-12-14.md`, `esp32s3-cam-dhcp-ip.md`, `esp32s3-cam-pwr-button-recovery.md`
