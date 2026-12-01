# ESP32-P4 hyperspectral scanner

Port of the Raspberry Pi scanner in `code/CameraPi/` to an ESP32-P4. The full plan is in
the project's port plan document. This folder is an ESP-IDF project.

**Status: all five milestones in code, plus the registration and smile calibration shots.**
HQ Camera (Sony IMX477) raw capture, the scan motor with limit-switch calibration, the USB
webcam viewfinder and line grab, the scan loop, files on the microSD card, the Pi
calibration file, and on-device registration and smile calibration. It is all controlled
over Wi-Fi. It builds for the ESP32-P4 but has not been run on hardware yet.

## Hardware

| Part | Notes |
| --- | --- |
| Waveshare ESP32-P4-WIFI6-DEV-KIT | ESP32-P4, 32 MB PSRAM, ESP32-C6 for Wi-Fi, MIPI CSI, TF slot, USB-A host |
| Raspberry Pi HQ Camera (IMX477) | Same camera and optics as the Pi build |
| or an OV9281 board | Alternative: 1 MP monochrome global shutter, Pi-style 15-pin board (Arducam, Innomaker, Waveshare); see below |
| Camera cable | Match the board's CSI connector to the camera's 15-pin 1 mm FPC |
| microSD card | 32 GB or larger, A1/U3, FAT32 or exFAT |
| A4988 stepper driver | Kept from the Pi build (milestone 3) |
| 5 V 3 A USB-C supply | Board, camera and webcam |

## Build and flash

Needs ESP-IDF v5.5 or newer ([install guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32p4/get-started/)).

```sh
cd esp32
idf.py set-target esp32p4
idf.py menuconfig        # Hyperspectral scanner -> Wi-Fi: set your network
idf.py build flash monitor
```

The first build downloads `esp_wifi_remote`, `esp_hosted` and `usb_host_uvc` from the
Espressif component registry.

The ESP32-C6 on the board must run the ESP-Hosted slave firmware. Boards normally ship
with it flashed. If Wi-Fi fails to start, flash it from the
[esp-hosted-mcu](https://github.com/espressif/esp-hosted-mcu) repository.

## Board settings to check

All under `idf.py menuconfig` -> Hyperspectral scanner:

- **Sensor** (Hyperspectral camera menu): *Detect* (default) tries the HQ Camera, then the
  OV9281. Pick one to skip the probe.
- **Camera I2C SDA/SCL** default to GPIO7/GPIO8. Confirm against the board schematic.
- **Camera power enable GPIO.** The camera board stays off until CAM_GPIO on its connector is
  high. Set this if the board routes that pin to a GPIO.
- **MIPI PHY LDO** (channel 3, 2500 mV) and **SD card LDO** (channel 4) match Espressif's
  and Waveshare's P4 boards.

## OV9281 monochrome camera

The OV9281 is an alternative to the HQ Camera: 1280x800 pixels of 3 um, no colour filter, a
global shutter, and 10-bit output. Without the Bayer filter every pixel sees every
wavelength, so a spectrum is sampled at every column instead of every other one per colour,
and nothing needs de-Bayering.

- **Driver**: `components/ov9281/`, written for this project. ESP-IDF's `esp_cam_sensor` does
  have an OV9281 driver, but only 8-bit output at 640x400 or 1280x720 and no exposure longer
  than one frame (about 20 ms), so it is not used. Ours runs the full 1280x800 array at
  RAW10, 2 lanes at 800 Mbit/s, exposures up to about 476 ms, gain 1 to 15.9. Register values
  come from the mainline Linux `ov9282` driver.
- **Values**: frames are kept packed as sent (`IMG_nnnnn.r10`, RAW10, 1.3 MB). Everything after
  the camera works on the 12-bit scale, so 10-bit samples are shifted up by 2 when unpacked
  (black level 64 becomes 256, the same as the HQ camera). Scan files say `"sensor":"ov9281"`,
  `"mono":true`, `"sensor_bits":10`.
- **Calibration**: each section of `calibration.json` now records the sensor that took it.
  Registration, slit, smile and wavelength taken with the HQ camera are ignored on the
  OV9281 (the web page lists them); take them again. The scan window (from the Pi file or
  menuconfig) is moved to the same patch of the new sensor, measured from the frame centre and
  scaled by pixel size, until you set one with `POST /api/calibration/window?ul=x0,y0&lr=x1,y1`.
  The smile is taken out one pixel at a time instead of one Bayer cell. The Pi's wavelength
  list is moved the same way and only used as a starting guess for the lamp fit.
- **Pi tools**: `read_raw.py` and `read_scan.py` read both sensors. The Pi's viewer
  de-Bayers the windows; for an OV9281 scan `read_scan.py --pickle` adds `'mono': True`.

## Motor wiring

The motor code is a port of `code/CameraPi/motor.py`. Pins are set under
menuconfig -> Hyperspectral scanner -> Scan motor. Check the defaults against the
board's header before wiring.

| A4988 / switch | Pi BCM pin | ESP32-P4 default |
| --- | --- | --- |
| STEP | 20 | GPIO20 |
| DIR | 26 | GPIO21 |
| SLEEP | 16 | GPIO22 |
| MS1-MS3 (tied, high = 1/16 step) | 19 | GPIO23 |
| Limit switch "white" | 13 | GPIO45 |
| Limit switch "green" | 6 | GPIO46 |

Run the A4988's logic supply (VDD) from the board's 3.3 V, so its inputs match the P4's
3.3 V GPIO. The motor supply (VMOT) stays as it was on the Pi build. The switches are read
as high when closed, with the P4's internal pull-downs. Untick "Switches read high when
closed" if yours pull to ground instead.

**Calibrate** steps clockwise at 1/16 step until one switch closes, backs off, then
steps counter-clockwise to the other switch, and centres between them. That point
becomes 0 degrees. It takes about 30 s and runs in the background while the page shows
progress. Starting with a switch already closed is refused, as on the Pi.

## USB webcam

Plug the webcam into the DEV-KIT's USB-A port and set its jumper to host mode. Any
UVC webcam that offers MJPEG at the configured size works (default 640x480 at 30 fps,
menuconfig -> Hyperspectral scanner -> USB webcam). It can be plugged in or out at any time.

- **Viewfinder:** the page shows the live stream with the scan band drawn as two red lines.
  The band rows default to the Pi calibration (`scan` = 103 to 318). The stream is served
  on port 81 (web port + 1), because a stream never ends and would block the main server.
- **Line grab:** for the scan, each frame is decoded by the P4's hardware JPEG decoder and
  its centre column is kept, as `doScan` did on the Pi. **Test line grab** on the page runs
  this once and reports the time it took.

## Scanning

**Start scan** on the page runs the same sweep as `doScan` on the Pi. If needed it
calibrates the motor first. It then moves to +45 degrees and, at each 1/16 step down to
-45 degrees:

1. grabs the webcam line from a fresh webcam frame (the registered line, or the centre
   column without a registration; see below),
2. captures one raw frame from the HQ Camera and keeps the calibration window, with the
   smile taken out when there is a smile calibration,
3. writes both to the card,
4. steps the motor.

Afterwards it returns to 0. The page shows progress and the time per step, and **Cancel**
stops cleanly with a readable partial file. A 90 degree sweep is about 800 frames, and
the default window (466,198)-(738,786) makes about 256 MB per scan. The window is set
under menuconfig -> Hyperspectral scanner -> Scan, or per scan with
`window=x0,y0,x1,y1`. All zeros saves whole frames.

Each scan writes `hsi/SCAN_nnnnn.hsi` plus overview webcam frames `SCAN_nnnnn_ov0.jpg`
(start), `_ov1` (centre) and `_ov2` (end). The file format is described at the top of
`main/scan.h`. Read it on a computer with:

```sh
python3 tools/read_scan.py SCAN_00003.hsi            # summary + RGB preview (SCAN_00003_rgb.png)
python3 tools/read_scan.py SCAN_00003.hsi --pickle   # SCAN_00003.pkl in the Pi's scan format
python3 tools/read_scan.py SCAN_00003.hsi --cube     # raw windows as a (frames, h, w) .npy
```

The `--pickle` output loads in `databaseUtilities.DataLook` and `viewer.py` unchanged.
Its raw windows are uint16 rather than int64, which DataLook handles the same way.

## Calibration from the Pi

The ESP32 uses the same calibration as the Pi. Convert the Pi pickle once on a computer
and copy the JSON to the card:

```sh
python3 tools/convert_calibration.py ../code/CameraPi/pi2web_calibration2.pkl calibration.json
# copy calibration.json to the SD card as hsi/calibration.json
```

At boot the scanner reads `hsi/calibration.json` and takes from it the raw window
(`hsiInfo` ul/lr, padded by 2 pixels like `captureServer.py`), the scan band drawn on
the viewfinder, the target circle and the webcam offset. Without the file it uses the
menuconfig defaults, which are the same numbers from `pi2web_calibration2.pkl`. The
wavelength list and the pi-to-webcam polynomial are kept in the JSON for later tools.

The viewfinder draws the target circle at centre + webcam offset, like the Pi page.
To correct it, press **Set target offset** and click where the HQ camera target really
is on the viewfinder. The new offset is saved back into `calibration.json`. Each scan
header records which calibration it was taken with.

## Registration, smile and wavelength calibration

Calibration shots taken on the scanner itself, from the **Calibration** box on the page. Results go
into `hsi/calibration.json` (created if the card has none) and are used by every scan after.

1. **Registration** (slit and grating out). Point at a flat, well lit, detailed scene (a
   poster or newspaper) at your usual scanning distance, since the two cameras sit side by
   side and the match is exact only at the distance it was taken. Press **Take registration
   snapshot**. The HQ camera and the webcam each take one frame, and the scanner finds the
   map from HQ camera pixels to webcam pixels (rotation, scale, mirror and shift by a
   Fourier-Mellin search, then an affine and a quadratic fit to the image intensities). It
   reports how well the two matched (above 0.5 is good), and the viewfinder then shows the
   slit as a green line. Takes a few seconds.
2. **Slit position** (optional; grating out, slit in, evenly lit). **Find slit** locates the
   slit line on the HQ camera frame. Without it the slit is taken to be at the centre column
   of the frame (1014). It can also be typed in by hand.
3. **Smile** (slit and grating in). Point at a broadband source that fills the slit.
   Daylight (a white card in sun, or the sky) is best, since its absorption lines give sharp
   features to match. A halogen lamp works too. Press **Take smile shot**. Each block of 8
   rows is matched against the centre rows, colour by colour, and a quadratic is fitted to
   the shifts. The centre rows keep their wavelengths.
4. **Wavelength** (slit and grating in, after the smile). Put a fluorescent lamp in the scene:
   a tube or an energy-saving bulb, switched on, small enough to sit inside the swept view.
   Set the sweep (30 degrees by default) and press **Scan fluorescent lamp**. The scanner
   sweeps like a normal scan without writing a scan file. Each frame's rows have their smile
   taken out, and the row pairs whose spectra show sharp emission lines are added up; the
   frames that saw the lamp best (at least half the best frame's line contrast) make the
   lamp spectrum. In it the scanner finds the lines, fits each with a Gaussian (separate
   heights for the two Bayer colours of a row), and matches them to the lamp's known lines:
   mercury 404.7, 435.8, 546.1 and 577.0/579.1 nm, and the phosphor lines Tb 487.7 and
   542.4 nm and Eu 611.6 nm. Close pairs (Tb 542.4 next to Hg 546.1, and the Hg 577/579
   doublet) are fitted as two lines a known distance apart, so the mercury line keeps its
   exact wavelength; a pair too close to split is matched at its mean. A quadratic (straight
   line with fewer than four lines) is then fitted from raw column to wavelength, weighting
   the mercury lines most. At least two mercury lines must match. The search starts from the
   Pi's wavelength list in `calibration.json` (or the previous fit) but finds the lines even
   if that is 80 nm or 30% off. With a sweep of 0 the motor stays still and 16 frames are
   added: point the slit straight at the lamp. Automatic exposure starts at 20 ms and halves
   whenever a frame saturates; saturated rows are left out. **Cancel** stops the scan.
   The result is the wavelength of every raw column for smile-corrected rows. The lines run
   from about 405 to 612 nm, so the red end of the window past 612 nm is extrapolated; expect
   a few tenths of a nm inside the lines and up to about half a nm at the red end.

Exposure is automatic unless one is typed in. The page warns if the shot was saturated or
dim. Each shot keeps its raw frame on the card (`CAL_REG.r12`, `CAL_SLIT.r12`,
`CAL_SMILE.r12`, `CAL_WL.r12` (the frame that saw the lamp best), each with a `.json`, plus
the webcam's `CAL_REG.jpg` and the lamp spectrum `CAL_WL.csv`: column, wavelength, counts).
Retake the wavelength scan after the smile shot changes, since it is measured on
smile-corrected rows.

**During a scan**, with a registration the webcam line has one pixel per raw window row:
the webcam pixel that sees the same point as that row of the slit (`"line": "registered"`
in the scan header). Without one, it is the webcam's centre column as before. With a smile
calibration, each raw window row is shifted back by its smile before it is written. The
shift moves in whole Bayer cells plus a fraction, interpolating between pixels of the same
colour, so the Bayer pattern is kept. The scan header records the smile curve that was
applied. Both can be turned off per scan with the two boxes under **Scan**, or
`line=centre` and `smile=0` in the API. With a wavelength calibration, the scan header's
`"wavelength"` holds the column-to-wavelength polynomial (`"rows_match": false` warns that the
scan's smile setting differs from the wavelength scan's). `tools/read_scan.py` prints the
window's wavelength range, `ScanFile.wavelengths()` gives one wavelength per window column, and
`--pickle` puts them in the info dict as `'wavelengths'`.

Check the results on a computer:

```sh
python3 tools/check_calibration.py calibration.json --reg CAL_REG.json --jpg CAL_REG.jpg
python3 tools/check_calibration.py calibration.json --smile
python3 tools/check_calibration.py calibration.json --wavelength CAL_WL.csv
```

The first writes `CAL_REG_check.png`, the webcam frame with the HQ camera frame laid over it
in a checkerboard. Edges should run straight across the squares. The second lists the
measured shift of each row block against the fit, and plots it if matplotlib is installed.
The third lists the lamp lines that matched with their residuals, and plots the lamp
spectrum against wavelength with the known lines marked (`calibration_wavelength.png`).

The calibration maths (`main/calib_math.c`) is plain C, and `make -C test` runs it on
synthetic images: registrations at several rotations, scales and a mirror, a blank scene
that must be refused, smile on spectra with and without absorption lines, the slit, and
wavelength scans: a tri-phosphor lamp in a few frames of a daylight scene (with smile, Bayer
colours, noise and a saturated frame), sharper lines, a starting guess 35 nm and 15% off, a
mercury-only lamp, and a scan without a lamp that must be refused.

## Using it

Browse to the address printed on the serial console (or join the `hsi-scanner` access
point, password `hyperspectral`, and browse to http://192.168.4.1/).

- **Capture** saves `hsi/IMG_nnnnn.r12` (the raw frame, 2028x1080 RAW12 packed, 3.3 MB; with
  the OV9281 `IMG_nnnnn.r10`, 1280x800 RAW10, 1.3 MB) and `hsi/IMG_nnnnn.json` (sensor, format,
  exposure, gain, Bayer order or `mono`, time, comment). `hsi/index.csv`
  lists every capture, like the Pi's image database.
- **Test pattern** set to colour bars checks the whole camera path without optics (the
  OV9281 shows grey bars for any pattern).
- Files can be downloaded from the page, or read straight off the card.

HTTP API: `GET /api/status`, `GET /api/capture?exposure=66666&gain=1.0&pattern=0&comment=...`,
`GET /api/files`, `GET /files/<name>`, `POST /api/time?epoch_ms=...`,
`GET /api/motor/status`, `POST /api/motor/calibrate`, `POST /api/motor/move?angle=-45`,
`POST /api/motor/sleep`, `GET /api/webcam/status`, `GET /api/webcam/test`,
`POST /api/scan/start?angle=90&exposure=66666&comment=...`, `GET /api/scan/status`,
`POST /api/scan/cancel`, `GET /api/calibration`, `POST /api/calibration/offset?col=..&row=..`,
`POST /api/calibration/window?ul=466,198&lr=738,786`,
`POST /api/calibrate/start?step=registration|slit|smile|wavelength&exposure=0` (wavelength also
takes `angle=30`, 0 = hold still), `GET /api/calibrate/status`, `POST /api/calibrate/cancel`,
`POST /api/calibrate/slit?x=1014&dxdy=0`, `POST /api/calibrate/clear?what=registration|slit|smile|wavelength`,
and the viewfinder stream at `http://<scanner>:81/webcam`. `scan/start` also takes `line=centre`
and `smile=0` to skip the calibration.

## Reading frames on a computer

```sh
python3 tools/read_raw.py IMG_00001.json            # stats and a PNG preview
python3 tools/read_raw.py IMG_00001.json --npy      # unpacked uint16 array for numpy
python3 tools/read_raw.py IMG_00001.json --window 466 198 738 786   # Pi calibration window
```

## First bring-up checklist

1. Serial log shows `found IMX477, chip id 0x0477` (or `found OV9281 at 0x60, chip id 0x9281`).
   If not: cable orientation, the enable GPIO, and the I2C pins.
2. Capture with the colour-bar test pattern. The PNG preview should show clean vertical
   bars. Scrambled bars mean the byte order needs fixing (try `--swap-words`).
3. Capture a real scene at 66666 us and compare with a Pi capture of the same scene.
4. Motor: with the camera away from both switches, press each switch by hand and check
   `switch_a` and `switch_b` change on the page. Then run Calibrate and check it reports
   about 160 degrees between the switches.
5. Webcam: the serial log shows `webcam streaming 640x480 MJPEG`, the page shows live
   video, and Test line grab returns 480 pixels in well under 50 ms.
6. Scan: run a 5 degree scan first (about 45 frames), check `last_step_ms` on the page
   (expect about 150 to 250 ms at 66 ms exposure), then open it with `read_scan.py`.
7. Calibration: take the registration snapshot and check the green slit line sits where the
   HQ camera looks (hold a small bright object on it). Then the smile shot in daylight, and
   compare a scan's spectra across rows with and without **Correct smile**.

## Layout

| Path | What it is |
| --- | --- |
| `main/` | Application: camera capture, webcam, scan loop, SD storage, Wi-Fi, web server and page |
| `components/imx477/` | IMX477 sensor driver (I2C register control) |
| `components/ov9281/` | OV9281 sensor driver (I2C register control, 1280x800 RAW10) |
| `main/raw_unpack.h` | Unpacks RAW12 and RAW10 rows to 12-bit values |
| `components/stepper/` | A4988 stepper and limit switches, port of `motor.py` |
| `components/imx477/imx477_regs.h` | Sensor register tables, generated by `tools/gen_imx477_regs.py` |
| `tools/read_raw.py` | Unpacks captured frames into numpy arrays and PNG previews |
| `tools/read_scan.py` | Reads scan files, makes the RGB preview, converts to the Pi pickle format |
| `main/calib_math.c` | Registration, slit and smile maths (no ESP-IDF calls; tested on a computer by `test/`) |
| `main/cal_steps.c` | The calibration shots: capture, auto exposure, results into `calibration.json` |
| `tools/check_calibration.py` | Checks the registration and smile on a computer |
| `tools/convert_calibration.py` | Converts the Pi calibration pickle to `calibration.json` for the SD card |
| `tools/gen_imx477_regs.py` | Regenerates the register tables from the Raspberry Pi Linux driver |

The register tables are values read out of the Raspberry Pi Linux `imx477` driver (GPL-2.0)
by `tools/gen_imx477_regs.py`, and out of the mainline Linux `ov9282` driver for the OV9281.
They are sensor settings, and no driver code is reused.
