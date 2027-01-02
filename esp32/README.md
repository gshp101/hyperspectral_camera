# ESP32-P4 hyperspectral scanner

Port of the Raspberry Pi scanner in `code/CameraPi/` to an ESP32-P4. The full plan is in
the project's port plan document. This folder is an ESP-IDF project.

**Status: all five milestones in code, plus the registration and smile calibration shots.**
HQ Camera (Sony IMX477) raw capture, the scan motor with limit-switch calibration, the USB
webcam viewfinder and line grab, the scan loop, files on the microSD card, the Pi
calibration file, and on-device registration and smile calibration. It is all controlled
over Wi-Fi. New to ESP-IDF? Start at [Install, build and run](#install-build-and-run). It builds for the ESP32-P4 but has not been run on hardware yet.

## Hardware

| Part | Notes |
| --- | --- |
| Waveshare ESP32-P4-WIFI6-DEV-KIT | ESP32-P4, 32 MB PSRAM, ESP32-C6 for Wi-Fi, MIPI CSI, TF slot, USB-A host |
| Raspberry Pi HQ Camera (IMX477) | Same camera and optics as the Pi build |
| or an OV9281 board | Alternative: 1 MP monochrome global shutter, Pi-style 15-pin board (Arducam, Innomaker, Waveshare); see below |
| Camera cable | Match the board's CSI connector to the camera's 15-pin 1 mm FPC |
| microSD card | 32 GB or larger, A1/U3, formatted FAT32 (not exFAT) |
| A4988 stepper driver | Kept from the Pi build (milestone 3) |
| 5 V 3 A USB-C supply | Board, camera and webcam |

## Install, build and run

This walks through everything from a computer with nothing installed to a scan on the card.
It is written for macOS; Linux and Windows differences are at the end of each step and in
[Linux and Windows](#linux-and-windows).

### 1. Install the tools (macOS)

ESP-IDF is Espressif's build system. It is not a Homebrew package: `brew install` only
installs what it needs, and `idf.py` comes from cloning ESP-IDF itself (step 2).

Install Homebrew from <https://brew.sh> if you don't have it, then:

```sh
xcode-select --install                 # compilers and git, if not already installed
brew install cmake ninja dfu-util python3 git
```

On an Apple silicon Mac, if `install.sh` in step 2 reports a tool that won't run (`bad CPU
type in executable`), install Rosetta 2 with `softwareupdate --install-rosetta --agree-to-license`
and run it again.

### 2. Get ESP-IDF

This project needs ESP-IDF **v5.5.5** (v5.5.2 or a later v5.5.x also works). Current
boards have revision 3 ESP32-P4 chips, and v5.5.1 and older can only build for revision 1
chips: flashing a revision 3 board then fails (see Troubleshooting).
ESP-IDF v6.0 has not been tried.

```sh
mkdir -p ~/esp
cd ~/esp
git clone -b v5.5.5 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf
./install.sh esp32p4
```

`--recursive` matters: without it the submodules are missing and the build fails in
odd ways. If you already cloned without it, run `git submodule update --init --recursive`
inside `esp-idf`. `install.sh` downloads the compiler and a Python environment into
`~/.espressif` and takes several minutes.

**Already have an older ESP-IDF** (for example v5.4) in `~/esp/esp-idf`? Switch that clone
to v5.5.5 rather than cloning again:

```sh
cd ~/esp/esp-idf
git fetch --tags
git checkout v5.5.5
git submodule update --init --recursive
./install.sh esp32p4                 # installs the v5.5 compiler and Python packages
```

Then open a **new** terminal, run `get_idf` (step 3) and check `idf.py --version` says
v5.5.5. The same steps move an older v5.5 (such as v5.5.1) to v5.5.5. If you had already
tried to build this project with the old version, clear its
leftovers once in `hyperspectral_camera/esp32`: `rm -rf build sdkconfig dependencies.lock`
(this resets your menuconfig settings, so set Wi-Fi again in step 5).

### 3. Load ESP-IDF in your terminal

`install.sh` does not put `idf.py` on your path. Every new terminal window needs:

```sh
. ~/esp/esp-idf/export.sh
```

To make that one word, add an alias to `~/.zshrc` (the default shell on macOS; use
`~/.bashrc` for bash):

```sh
echo "alias get_idf='. ~/esp/esp-idf/export.sh'" >> ~/.zshrc
source ~/.zshrc
```

Then type `get_idf` in each new terminal before using `idf.py`. Check it worked:

```sh
idf.py --version          # should print ESP-IDF v5.5.5
```

### 4. Get this project

```sh
cd ~                       # or wherever you keep code
git clone https://github.com/gshp101/hyperspectral_camera.git
cd hyperspectral_camera/esp32
```

### 5. Set the target and configure

```sh
idf.py set-target esp32p4
idf.py menuconfig
```

`set-target` is needed once (it is also in `sdkconfig.defaults`, but running it makes sure
the build folder is set up for the P4). It creates the `sdkconfig` file that holds your
settings; it is not in git, so your Wi-Fi password stays on your computer.

In menuconfig, use the arrow keys and Enter to move, Space to tick, `S` to save and `Q`
to quit. Go to **Hyperspectral scanner** and set:

- **Wi-Fi -> Network to join** and **Network password**: your home or lab Wi-Fi. It must be
  a **2.4 GHz** network: the ESP32-C6 has no 5 GHz radio. Leave the network empty to have the scanner always run
  its own Wi-Fi network instead (see step 9).
- **Wi-Fi -> POSIX time zone**: for example `PST8PDT,M3.2.0,M11.1.0` for US Pacific,
  `EST5EDT,M3.2.0,M11.1.0` for US Eastern, `GMT0BST,M3.5.0/1,M10.5.0` for the UK.
- **Scan motor**, **HQ Camera** and **USB webcam** pins: see [Board settings to
  check](#board-settings-to-check) and [Motor wiring](#motor-wiring) below. The defaults
  are fine for a first build.

#### Keep your settings across updates

Updates sometimes change `sdkconfig.defaults`, and an existing `sdkconfig` ignores those
changes until you delete it, which also deletes your Wi-Fi password and other settings.
Save your own settings once, in `sdkconfig.local`:

```sh
python3 tools/save_local_config.py
```

It compares your `sdkconfig` with a fresh one made from `sdkconfig.defaults` and writes every
option you changed in menuconfig (Wi-Fi, time zone, pins, sensor...) to `sdkconfig.local`.
The build applies that file on top of `sdkconfig.defaults` whenever it makes a new
`sdkconfig`, and git ignores it, so the password never leaves your computer. Run the script
again after you change something in menuconfig (`--dry-run` only prints what it would save).
Run it before `git pull`, not after: after a pull it would take the old defaults in your
`sdkconfig` for settings of yours, and keep them.
After that, updating is always:

```sh
git pull
rm sdkconfig
idf.py build
```

For just the network and time zone, a one-line version also works:

```sh
grep -E '^CONFIG_HSI_(WIFI_SSID|WIFI_PASSWORD|AP_SSID|AP_PASSWORD|HOSTNAME|NTP_SERVER|TIMEZONE)=' sdkconfig > sdkconfig.local
```

### 6. Build

```sh
idf.py build
```

The first build needs internet: it downloads `esp_wifi_remote`, `esp_hosted`, `mdns` and
`usb_host_uvc` from the Espressif component registry into `managed_components/`, then
compiles everything (a few minutes the first time, seconds after that). It ends with
`Project build complete`.

### 7. Connect the board and find its serial port

Plug the DEV-KIT into the Mac with a USB-C **data** cable (some charging cables have no
data wires) on the board's USB-C port marked for UART/programming. Then list the serial
ports:

```sh
ls /dev/cu.*
```

Run it once with the board unplugged and once plugged in; the new entry is the board.
It is usually `/dev/cu.usbmodem…` or `/dev/cu.wchusbserial…`. Always use the `cu.`
name on a Mac, not the `tty.` one, which can hang.

### 8. Flash and watch the log

```sh
idf.py -p /dev/cu.usbmodem1101 flash monitor      # use your port from step 7
```

`flash` writes the firmware; `monitor` then shows the board's log. Quit the monitor with
**Ctrl+]**. If the port is busy, close anything else that has it open (another monitor,
the Arduino IDE, a serial terminal). If flashing cannot connect, hold **BOOT**, press and
release **RESET**, release **BOOT**, and try again.

A good boot ends with lines like:

```
found IMX477, chip id 0x0477
joined "MyWiFi", browse to http://192.168.1.57/
ready at http://192.168.1.57/
```

Errors such as `SD card not available`, `camera not available` or `webcam (USB host) not
available` name the part to check; the rest of the scanner still starts without it.
After the first flash you can rebuild and reflash in one go with
`idf.py -p <port> build flash monitor`.

### 9. Connect to the scanner over Wi-Fi

The scanner runs in one of two modes. A hardware switch can force hub mode, see
[Wi-Fi: hub or station](#wi-fi-hub-or-station).

- **Station** (joins your network): used when the switch is open or not wired, and a network
  is set in menuconfig. The log prints the address, for example `http://192.168.1.57/`. Open
  it in a browser on any computer or phone on the same network.
- **Hub** (its own access point): used when the switch is closed, when no network is set, or
  when it cannot join the network within 20 seconds (the log says `falling back to access
  point`). Join the Wi-Fi network `hsi-scanner` with password `hyperspectral`, then browse to
  <http://192.168.4.1/>. The name and password are under menuconfig -> Hyperspectral
  scanner -> Wi-Fi. Your computer has no internet while it is on this network.

In both modes the scanner also answers at <http://hsi-scanner.local/> (the hostname set in
menuconfig plus `.local`). Type the `http://` as well, or the browser may search for the name
instead. If the name does not open but the IP address does, check on the Mac with
`ping hsi-scanner.local`: a guest network or a router that isolates its clients blocks these
names, and a VPN can too. On recent macOS the browser also needs permission under System
Settings -> Privacy & Security -> Local Network.

You don't need the USB cable once you know the address; any 5 V 3 A USB-C supply will do.
Without the cable, use the address from the last time, or check your router's device list.

The page sets the scanner's clock from your browser each time it loads, so file times are
right even in hub mode with no internet time server.

### 10. Take a test capture

Before mounting the optics, check the camera path. The quickest check is the **HQ camera
check** box on the page: it says whether the sensor was found (and if not, where start-up
stopped and which I2C addresses answered), and **Test HQ camera** shows one frame in colour
straight away, with no SD card needed. **Live view** keeps taking frames (a few per second)
until you stop it; to focus, tick **Zoom** (the centre of the frame at full resolution) and
turn the lens until the focus score next to the buttons is at its highest. Try it first with **Colour bars**: clean vertical
bars mean the cable and data path work; then turn the pattern off and point it at a lit scene.

To check a saved raw file on the computer as well:

1. Set **Test pattern** to colour bars and press **Capture**. The file list shows
   `IMG_00001.r12` and `IMG_00001.json`.
2. Download both (click them in the file list) and check them on the computer:

   ```sh
   python3 -m pip install numpy pillow       # once
   python3 tools/read_raw.py IMG_00001.json  # writes a PNG preview next to it
   ```

   Clean vertical bars mean the camera works. Then turn the test pattern off and capture
   a real scene. The rest of the [First bring-up checklist](#first-bring-up-checklist)
   covers the motor, webcam and scan.

### 11. Run a scan

1. Copy the Pi calibration to the card if you have one (see [Calibration from the
   Pi](#calibration-from-the-pi)).
2. On the page, press **Calibrate** under the motor once after power-up (Start scan does
   it for you if you forget).
3. Point the scanner, check the viewfinder, and press **Start scan**. Try a small angle
   (5 degrees) first. A full 90 degree scan is about 800 frames and takes a few minutes;
   the page shows progress, and **Cancel** stops it with a readable partial file.

### 12. Get the data off the card

Two ways:

- **Over Wi-Fi:** click the files in the page's file list, or fetch them from a terminal:

  ```sh
  curl -O http://192.168.1.57/files/SCAN_00001.hsi
  ```

  A 256 MB scan takes a while over Wi-Fi; the card is faster for big files.
- **From the card:** power the scanner off, take the microSD card out and put it in the
  computer (with an adapter if needed). Everything is in the `hsi/` folder: scans
  (`SCAN_nnnnn.hsi` and the `_ov0/1/2.jpg` overview frames), single captures
  (`IMG_nnnnn.r12` + `.json`), `index.csv`, `calibration.json` and the calibration shots.
  Eject the card properly before removing it, and don't pull it from the scanner while a
  scan or capture is running.

`tools/scan_db.py` does either one for every new scan, keeps them in a database on the disk you
choose and makes the hypercubes: see [Scan database](#scan-database). To look at a single file
as described in [Scanning](#scanning):

```sh
python3 -m pip install numpy pillow matplotlib   # once
python3 tools/read_scan.py SCAN_00001.hsi
```

### Linux and Windows

**Linux** (Ubuntu/Debian): install the prerequisites, then do steps 2 to 12 the same way.

```sh
sudo apt-get install git wget flex bison gperf python3 python3-pip python3-venv \
  cmake ninja-build ccache libffi-dev libssl-dev dfu-util libusb-1.0-0
sudo usermod -a -G dialout $USER      # serial port access; log out and back in after
```

The serial port is `/dev/ttyACM0` or `/dev/ttyUSB0` (`ls /dev/ttyACM* /dev/ttyUSB*`).
Put the `get_idf` alias in `~/.bashrc`.

**Windows:** use Espressif's [ESP-IDF Windows
installer](https://docs.espressif.com/projects/esp-idf/en/v5.5.5/esp32p4/get-started/windows-setup.html)
and choose v5.5.5 and the ESP32-P4 target. It installs everything and adds an "ESP-IDF 5.5
PowerShell" shortcut; run `idf.py` from that window (no `export.sh` step). The port is
`COM3` or similar: check Device Manager -> Ports. Use `python` in place of `python3` for
the tools.

### Troubleshooting

| Problem | Fix |
| --- | --- |
| Viewfinder says "no USB device" after updating | Hub support is new in `sdkconfig.defaults`, and an existing `sdkconfig` keeps the old setting. Delete `esp32/sdkconfig` (save your settings first, see [Keep your settings across updates](#keep-your-settings-across-updates)), then build again (or turn on Component config -> USB-OTG -> Support Hubs in menuconfig). Then try the other USB-A ports or the other jumper position. |
| `esp-hosted ... major version mismatch — OTA coprocessor from host` | The ESP32-C6's Wi-Fi firmware is older than the P4's ESP-Hosted. Wi-Fi usually still works, but update the C6: see [ESP32-C6 Wi-Fi firmware](#esp32-c6-wi-fi-firmware). |
| Camera check says "I2C answered: nothing" | The sensor isn't powered or the bus is wrong: ribbon cable seated and the right way round at both ends, the camera I2C pins and power enable GPIO in menuconfig -> Hyperspectral scanner -> HQ Camera. |
| Camera check: found on I2C but "no frame arrived over MIPI CSI" | I2C works but image data doesn't: reseat the ribbon cable at both ends and check the MIPI LDO settings in menuconfig. |
| `idf.py: command not found` | ESP-IDF isn't loaded in this terminal. Run `get_idf` (or `. ~/esp/esp-idf/export.sh`). If that file doesn't exist, ESP-IDF isn't cloned yet: do step 2. `brew install` alone never provides `idf.py`. |
| `Version solving failed: no versions of idf match >=5.5.2` (or `>=5.5`) | Your ESP-IDF is older than v5.5.2 (check with `idf.py --version`). Switch it to v5.5.5 as in step 2 under "Already have an older ESP-IDF", open a new terminal, run `get_idf`, delete `build`, `sdkconfig` and `dependencies.lock` in `esp32/`, and run `idf.py set-target esp32p4` again. |
| `export.sh` complains about the Python environment or missing tools | Run `./install.sh esp32p4` again in `~/esp/esp-idf`. After upgrading Python with Homebrew, delete `~/.espressif/python_env` and rerun `install.sh`. |
| `get_idf: command not found` | The alias isn't loaded yet: open a new terminal, or `source ~/.zshrc`. |
| Build fails on a missing submodule or header inside `esp-idf` | Run `git submodule update --init --recursive` in `~/esp/esp-idf`. |
| Build fails downloading components | The first build needs internet access to `components.espressif.com`. Retry on another network if a firewall blocks it. |
| Build complains the target is wrong, or odd config errors after changing ESP-IDF | `idf.py fullclean`, then `idf.py set-target esp32p4` and build again. |
| No new `/dev/cu.*` port appears | Try another cable (it must carry data) and the other USB-C port on the board. Avoid USB hubs while testing. If the port shows as `wchusbserial` and still won't open, install the WCH CH34x driver from wch-ic.com. |
| `Resource busy` or `Permission denied` on the port | Another program has it open: quit other monitors, the Arduino IDE or `screen`. On Linux, add yourself to `dialout` (above). |
| `Failed to connect` / `No serial data received` while flashing | Hold **BOOT**, tap **RESET**, release **BOOT**, and flash again. Lower the speed with `-b 115200`. |
| `bootloader/bootloader.bin requires chip revision in range v0.1 - v1.99 (this chip is revision v3.2)` | The firmware was built for revision 1 chips, and your board has a revision 3 chip. This happens with ESP-IDF v5.5.1 and older, which can't build for revision 3. Don't use `--force`. Switch ESP-IDF to v5.5.5 as in step 2, open a new terminal, run `get_idf`, delete `build`, `sdkconfig` and `dependencies.lock` in `esp32/`, then `idf.py set-target esp32p4` and build and flash again. `sdkconfig.defaults` then builds for revision v3.0 and later. |
| Flash refuses a revision 1 chip (`requires chip revision in range v3.0 - v3.99`) | Older boards have revision 1 chips. In menuconfig -> Component config -> Hardware Settings -> Chip revision, tick "Select ESP32-P4 revisions <3.0" and pick Rev v1.0 as the minimum, then `idf.py fullclean build flash`. |
| Monitor shows garbage | Exit with Ctrl+] and start it with `idf.py -p <port> monitor`; it picks the right speed. |
| Log stops at `wifi init (is the C6 running ESP-Hosted slave firmware?)` | The ESP32-C6 needs the ESP-Hosted firmware (see below). |
| `could not join "…", falling back to access point` | Wrong network name or password (both are case-sensitive), a 5 GHz-only network, or out of range. Fix it in menuconfig and reflash, or use hub mode. |
| Page won't load in station mode | The computer must be on the same network as the scanner. Some guest networks block devices from seeing each other. |
| `SD card not available`, or `failed to mount card (13)` | Error 13 means the card has no FAT32 file system. ESP-IDF can't read exFAT, which is how cards over 32 GB come formatted. On a Mac, find the card with `diskutil list` (for example `/dev/disk4`; check the size so you don't pick the wrong disk), then `diskutil eraseDisk FAT32 HSI MBRFormat /dev/disk4`. This erases the card. Disk Utility's "MS-DOS (FAT)" with "Master Boot Record" does the same. |

### ESP32-C6 Wi-Fi firmware

The P4 has no radio: Wi-Fi runs on the board's ESP32-C6, which talks to the P4 with
ESP-Hosted. Both chips must run the same ESP-Hosted version. Boards ship with an older C6
firmware, so the boot log says:

```
esp-hosted fw versions: host=3.1.0 coprocessor=0.0.0
major version mismatch — OTA coprocessor from host
```

The P4 firmware carries a matching C6 firmware (`c6_firmware/esp_hosted_c6.bin`) and can
install it over the link between the two chips. No extra cable or tool is needed.

The update is done once per board, so the page no longer has a button for it. If a
board still needs it (the boot log shows `coprocessor=0.0.0`):

1. Build and flash the P4 as usual (steps 6 and 8). Wi-Fi works with the old C6 firmware.
2. Check the versions: open `http://<scanner address>/api/c6` in the browser.
3. Start the update from a terminal on the same network:
   `curl -X POST http://<scanner address>/api/c6/update`. Leave the board powered. It
   takes about a minute; reload `/api/c6` or watch the serial monitor for progress.
4. The board restarts by itself. The boot log should then say
   `esp-hosted fw versions: host=3.1.0 coprocessor=3.1.0 (match)`.

If the update fails part way, the C6 keeps running its old firmware (it only switches
after the whole image has arrived and checked out), so Wi-Fi still works and you can try
again.

The C6 firmware is Espressif's standard ESP-Hosted coprocessor build
(`examples/wifi/sta/cp` in [esp-hosted-mcu](https://github.com/espressif/esp-hosted-mcu)).
`main/idf_component.yml` pins ESP-Hosted to the 3.1 series to match it. To move to a newer
ESP-Hosted, change that pin, run `idf.py build` once, then `tools/build_c6_firmware.sh` to
rebuild the C6 image, and build and flash the P4 again.

## Wi-Fi: hub or station

A switch picks how the scanner does Wi-Fi when it powers up:

| Switch | Mode | How to reach it |
|---|---|---|
| Open (default, also when nothing is wired) | **Station**: joins the network set in menuconfig | <http://hsi-scanner.local/> or `http://<ip shown in the log>/` |
| Closed | **Hub**: runs its own network, `hsi-scanner` (password `hyperspectral`) | join that network, then <http://192.168.4.1/> or <http://hsi-scanner.local/> |

Wire a plain on/off switch between **GPIO32** and **GND**. The pin uses the P4's internal
pull-up, so no resistor is needed. Don't connect the switch to 3.3 V or 5 V. The firmware uses
GPIO32 for nothing else. On the ESP32-P4-WIFI6-DEV-KIT it is pin 26 of the 40-pin header, and
the pin beside it in the same row (25) is GND. On other boards go by the printed number, or
pick another pin under menuconfig -> Hyperspectral scanner -> Wi-Fi -> Hub mode switch GPIO
(-1 turns the switch off). "Hub mode when the switch is closed" can be unticked to swap the
sense.

The switch is read only at boot, so flip it and then press reset. In station mode the scanner
still falls back to hub mode if it cannot join the network within 20 seconds, and runs as a hub
whenever no network is set. The hub network name, password, channel and client limit are in the
same menu. In hub mode there is no internet time server, so the web page sets the scanner's clock
from the browser when it loads. `/api/status` reports the mode as `"wifi": "station"`, `"hub"`
or `"hub (fallback)"`.

### Wi-Fi status LED

An LED on **GPIO33** shows the state of the network:

| LED | Meaning |
|---|---|
| Blinking | Setting up the network, or it lost the network it had joined |
| On | Running as a hub (also when it fell back to hub mode) |
| Off | Joined your network |

Wire GPIO33 -> 330 ohm resistor -> LED long leg, LED short leg -> GND. On the
ESP32-P4-WIFI6-DEV-KIT, GPIO33 is pin 29 of the 40-pin header and the pin beside it (30) is GND.
The LED is off when the board has no power too. The pin and polarity are in the same menu
(-1 turns the LED off).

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
board's header before wiring. Switch A used to default to GPIO45, but on the Waveshare
DEV-KIT boards that pin also switches the microSD card's power, so it is now GPIO47, next
to GPIO46 (switch B) on the header. If you wired it to GPIO45, move the wire to GPIO47 and
build with a fresh `sdkconfig` (or set the pin in menuconfig).

| A4988 / switch | Pi BCM pin | ESP32-P4 default |
| --- | --- | --- |
| STEP | 20 | GPIO20 |
| DIR | 26 | GPIO21 |
| SLEEP | 16 | GPIO22 |
| MS1-MS3 (tied, high = 1/16 step) | 19 | GPIO23 |
| Limit switch "white" | 13 | GPIO47 |
| Limit switch "green" | 6 | GPIO46 |

Run the A4988's logic supply (VDD) from the board's 3.3 V, so its inputs match the P4's
3.3 V GPIO. The motor supply (VMOT) stays as it was on the Pi build. The switches are read
as high when closed, with the P4's internal pull-downs. Untick "Switches read high when
closed" if yours pull to ground instead.

Fit two 10k resistors at the A4988 end, so the motor stays still while the board boots:

| Resistor | From | To |
| --- | --- | --- |
| 10k | SLEEP (GPIO22) | GND |
| 10k | STEP (GPIO20) | GND |

The P4's pins float from power-up until the firmware sets them, and the A4988 does not
hold STEP itself, so without the resistors the driver can wake up and take electrical noise
for steps, and the motor can jerk when VMOT and the board are switched on together. Before the
first Calibrate, SLEEP should read below 1 V. RESET may stay joined to SLEEP. The firmware
does not use ENABLE.

**Calibrate** steps clockwise at 1/16 step until one switch closes, backs off, then
steps counter-clockwise to the other switch, and centres between them. That point
becomes 0 degrees. It takes about 30 s and runs in the background while the page shows
progress. Starting with a switch already closed is refused, as on the Pi.

The switches are polled after every step, like the Pi did, and a switch only counts as
closed when 8 reads over 0.7 ms all say closed. `switch_glitches` in
`/api/motor/status` counts the reads since the last Calibrate that were closed on only
some of those samples: spikes the motor current puts on the switch wires. A count that
climbs into the thousands during a calibration means the wiring is noisy; twisting each
switch pair, routing it away from the motor cable, or adding a 10k resistor to ground
plus a 100 nF capacitor at each input will quiet it.

## USB webcam

Plug the webcam into one of the DEV-KIT's USB-A ports. The USB jumper picks which ports
are live: one port is wired straight to the P4 and the other three go through the board's
CH334 USB hub, and which jumper position enables which depends on the board revision (see
Waveshare's FAQ). Either works: the firmware supports the hub. If the page says "no USB
device", move the webcam to another port or move the jumper. Any
UVC webcam that offers MJPEG at the configured size works (default 640x480 at 30 fps,
menuconfig -> Hyperspectral scanner -> USB webcam). It can be plugged in or out at any time.

- **Viewfinder:** the page shows the live picture. After a registration (below) it also shows the
  field of the hyperspectral camera and the slit. The page asks for one
  frame after another on port 81 (web port + 1), so several browsers can watch at once.
- **Line grab:** for the scan, each frame is decoded by the P4's hardware JPEG decoder and
  its centre column is kept, as `doScan` did on the Pi. **Test line grab** on the page runs
  this once and reports the time it took.
- **No picture?** Open **USB log** under the viewfinder: it lists every USB device the
  board sees (vendor:product ID, speed, whether it is behind the hub, and whether it is a
  webcam), and the serial log has the USB host's own port and enumeration messages. If
  nothing at all appears when the webcam is plugged in, no port is reaching the P4. The
  viewfinder box also says why: no USB device at all (port, jumper,
  power), a USB device that isn't a webcam, or a webcam that won't open at the configured
  size (the box lists the MJPEG sizes it offers, and the firmware falls back to the nearest
  one). The serial log shows the same, with lines from `webcam`.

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

A late or damaged webcam picture only repeats the line of the step before; ten in a row stop the
scan. The end of the file records why a scan stopped early, and `read_scan.py` and `scan_db.py`
(`sync`, `convert`, `show`) say so, as they do when a scan has no wavelength calibration.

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
python3 tools/read_scan.py SCAN_00003.hsi --hypercube   # SCAN_00003_cube.pkl for hsview
```

The `--pickle` output loads in `databaseUtilities.DataLook` and `viewer.py` unchanged.
Its raw windows are uint16 rather than int64, which DataLook handles the same way.

## Scan database

`tools/scan_db.py` runs on the computer and does what `databaseUtilities.py` did for the Pi:
it downloads the scans the computer does not have yet, records them in a SQLite database and
converts them to hypercubes, all on one disk. Only `clean` needs firmware as new as the tool.

```sh
python3 -m pip install numpy pillow               # once
cd esp32/tools
python3 scan_db.py init --disk /Volumes/MyDisk/Scans --scanner 192.168.1.57   # once
python3 scan_db.py sync                           # new scans over Wi-Fi, cubes included
python3 scan_db.py import /Volumes/CARD           # or from the SD card in a card reader
python3 scan_db.py list --since 2026-12-01 --search shelf
python3 scan_db.py show 12                        # every parameter of scan 12
python3 scan_db.py comment 12 "cloudy"
python3 scan_db.py clean                          # sync, then free the scanner's card
python3 scan_db.py view 12                        # open the cube in hsview
```

- **On the disk:** `scan_database.db`, a folder per scan below `scans/` (the `.hsi` file, the
  overview pictures, `_cube.pkl` and `_rgb.png`), and the last 7 copies of the database in
  `backups/`. If the disk is not connected the tool stops instead of writing somewhere else.
- **Recorded for each scan:** date, comment, whether it is complete, sensor, frames, angle, step,
  exposure, gain, window, duration, wavelength range, whether the webcam line was registered and
  the smile corrected, and the scanner's whole header. `list` shows the main ones, `show` all.
- **Ids** are the database's own, because the scanner numbers its files from 1 again on a new
  card. A scan taken over Wi-Fi is not taken again from the card, or the other way round.
- **Dates** are the scanner's. If its clock was not set (no internet, and the web page not opened
  since power-up) the download time is used and marked with `?`.
- **Cubes** open in [hsview](https://github.com/gshp101/hyperspectral-viewer), with `view 12` or
  *File → Open cube*. They have the format of the Pi's `DataLook.asHSI`: rows, columns, bands, with
  the black level taken off. `view` needs `hsview` on the path (its environment activated), or
  `--hsview` with its location.
- **The RGB picture** in the cube is made of the webcam pixels under the viewfinder's slit line, one
  column per step, with the cube's rows and columns. In hsview, set *Reference* to *Overlay* to
  lay it over the bands, or to *Show* to see it alone. It lines up with the cube only for scans taken
  with the registration calibration; `convert` says so when a scan has none. It is black where the
  slit line runs outside the webcam's picture. hsview starts with it hidden (*None*).
- **RGB picture beside the bands?** Then the slit line was in the wrong place on the viewfinder when
  the scan was taken. Put it right for the next scans (wavelength step, or *Place slit line by hand*).
  For a scan you have, compare one small bright thing in both pictures and move the RGB picture by the
  difference, right and down: `scan_db.py convert 12 --shift-rgb 77 -50`.
- **Which way round:** the registration tells which way up the picture is, and the
  last frame is on the left as on the Pi. If yours come out mirrored or upside down, run
  `scan_db.py init --flip-columns` (or `--flip-rows`) once, then `scan_db.py convert 12` for the ones
  already made. Colour scans (HQ camera) are converted with plain RGB-to-grey weights, not the
  Pi's responsivity curves. Without a wavelength calibration the cube has no wavelengths.
- **Room:** a cube takes about twice the space of its scan. `sync --no-cube` leaves them out and
  `convert` makes them later.
- `delete 12` removes the files from the disk after asking, and keeps the row so that `sync` does
  not fetch the scan again. The scanner's card is not touched.
- `clean` syncs, checks that each scan's copy on the disk is undamaged and is the same scan as
  on the card, lists them, asks, and deletes them and their overview pictures from the card. Scans
  that fail a check stay, and so do single captures, calibration files and `index.csv`. A scan you
  removed with `delete` stays too, as the last copy, unless you add `--deleted-too`. `--dry-run`
  only says what would go, without syncing or deleting.
- Single captures (`IMG_nnnnn`) and calibration shots are not taken in.
- `sync` refuses while a scan is running, and the scanner's web page may not answer during a
  download.
- **Speed:** the scanner compresses scans while it sends them, with nothing lost, to about a third of
  their size. After each scan `sync` prints the speed and how long the scanner spent on the
  card, on compression and on the network.
- **Slow downloads:** close the scanner's web page, since its viewfinder shares the radio, and
  connect the computer to the router by cable if you can. `import` from a card
  reader avoids Wi-Fi altogether.

`python3 scan_db.py --help` lists the commands. The database can be opened with any SQLite tool.

## Calibration from the Pi

The ESP32 uses the same calibration as the Pi. Convert the Pi pickle once on a computer
and copy the JSON to the card:

```sh
python3 tools/convert_calibration.py ../code/CameraPi/pi2web_calibration2.pkl calibration.json
# copy calibration.json to the SD card as hsi/calibration.json
```

At boot the scanner reads `hsi/calibration.json` and takes from it the raw window
(`hsiInfo` ul/lr, padded by 2 pixels like `captureServer.py`), the target circle and the webcam offset. Without the file it uses the
menuconfig defaults, which are the same numbers from `pi2web_calibration2.pkl`. The
wavelength list and the pi-to-webcam polynomial are kept in the JSON for later tools.

The viewfinder draws the target circle at centre + webcam offset, like the Pi page.
To correct it, press **Set target offset** and click where the HQ camera target really
is on the viewfinder. The new offset is saved back into `calibration.json`. Each scan
header records which calibration it was taken with.

## Registration, smile and wavelength calibration

Calibration shots taken on the scanner itself, from the **Calibration** box on the page. Results go
into `hsi/calibration.json` (created if the card has none) and are used by every scan after.

**Lenses and grating.** The top of the box shows what the calibration is using: the focal lengths of
the objective, collimator and camera lens, the grating's lines per mm and tilt, and the angle of the
telescope arm. Until they are set there, the menuconfig values count (6, 12 and 16 mm, 300 lines/mm at
10 degrees, arm 9.8 degrees). They are kept in `calibration.json`, and every shot records the ones
it was taken with. After swapping a part, type its new number and press **Use these**. What was
measured before is then converted:

| | follows | what changes |
|---|---|---|
| Registration | the three lenses, arm angle | the field around the slit; the slit line stays where it is |
| Slit | camera lens | its distance from the middle of the frame |
| Smile | camera lens, grating | how strong it is and how it stretches over the rows |
| Wavelength | camera lens, grating | nm per column and the wavelength in the middle |
| Resolution (nm) | collimator, grating | the width of a line in the last lamp scan |

The conversion takes every part to sit exactly where the design has it, so it is an estimate: focus,
then take the shots again when you can. The page says which results are converted ones. The file keeps
what was measured, so going back to the old numbers gives the old calibration back. If no part was
swapped and only the numbers were wrong, tick the box: the shots taken under the wrong numbers are kept
as measured, and only the slit line of the angled arm, which is worked out from the camera lens and
the arm angle, is worked out again.

The page also shows the spectrum to expect from the design (see
[First-order design equations](#first-order-design-equations)). The width of the slit is not needed
anywhere: the lamp scan measures the resolution from the lamp's lines.

API: `POST /api/calibration/optics?objective=6&collimator=12&camera=16&lines=300&tilt=10&arm=9.8`
(what is left out stays; `&relabel=1` for the tick box). Scan headers record `"optics"`, and
`"adjusted": true` on what was converted.

1. **Registration** (slit and grating out). Point at a flat, well lit, detailed scene (a
   poster or newspaper) at your usual scanning distance, since the two cameras sit side by
   side and the match is exact only at the distance it was taken. Press **Take registration
   snapshot**. The HQ camera and the webcam each take one frame, and the scanner finds the
   map from HQ camera pixels to webcam pixels (rotation, scale, mirror and shift by a
   Fourier-Mellin search, or a patch search when the HQ camera sees only a small part of the
   webcam's view, then an affine and a quadratic fit to the image intensities). It
   reports how well the two matched (above 0.5 is good), and the viewfinder then shows the
   estimated field of the hyperspectral camera as a blue outline and the slit as a green line,
   until the registration is cleared or taken again. Can take a few minutes; keep the scanner and the scene still.

   **False matches.** Shelves, blinds or tiles look alike in many places. So a match is judged by
   its fine detail and by the area it covers, not by bright and dark areas, and a map that no pair of
   cameras could have is thrown out. If no match is sure, the shot is refused and the last
   registration stays. Check that the blue outline lies on what the camera really saw.

   **Camera orientation.** The same shot finds which way up the hyperspectral camera is mounted
   compared to the webcam: any quarter turn, clockwise or counterclockwise, mirrored or not.
   The camera is then set to turn its frames upright, a second frame checks that they are, and
   the result is kept as `"orientation"` in `calibration.json` and used from the next start-up.
   Every later step expects this: the slit runs down the columns and the spectrum along the
   rows. With a quarter turn the frames are taller than wide (800x1280 with the OV9281), in
   saved files too. The webcam must be the right way up, with the scanner turning left-right
   across its picture. What is left after the quarter turns is reported as the tilt; over 30
   degrees the shot is refused. Take this shot first whenever the camera has been remounted.
   Slit, smile and wavelength results from another orientation are ignored (the page lists
   them) and have to be taken again, and the scan window keeps its distance from the frame
   centre, or becomes the whole frame if most of it no longer fits: check it and set it again.
   **Clear: camera orientation** goes back to the menuconfig setting.
   Every **Clear** button on the page asks for confirmation first.

   **Angled telescope arm.** In the printed spectrograph the telescope arm is turned 9.8 degrees
   from the camera, the grating's diffraction angle. With the grating out the light goes straight
   on, so the camera looks past the slit, which falls about 2.8 mm off the middle of the sensor
   and outside the frame. The shot works out from the arm angle and the camera lens (both set under
   **Lenses and grating**) where the slit falls on the webcam once the grating is back. Of left,
   right and no angle it takes the one that puts the slit nearest the middle of the webcam
   picture, so the webcam has to point along the telescope, within about 10 degrees. Webcam lens
   distortion is not corrected and can move the line a few pixels. If the lenses light only part
   of the sensor, only that part is matched; too little of it is refused.

   The blue outline is the camera's whole frame as it was in the snapshot, with the grating out,
   so with the angled arm the slit is beside it or near its edge, not in its middle. Where the
   lenses lit only part of the frame, the rest of the outline is carried on from that part. Where the
   frame reaches past the webcam picture, the page leaves dark room beside the picture to show it whole.

   *Check:* the green line should stand upright near the middle of the viewfinder. With slit and
   grating back in, put a small lamp in the scene and turn the scanner until the lamp is on the
   green line: its spectrum should then be at its brightest in the camera check, and vanish when
   the lamp is moved off the line to either side.
2. **Slit position** (only with a straight arm, and optional; the page hides this step with an angled
   one, where the camera cannot see the slit; grating out, slit in, evenly lit). **Find slit** locates the
   slit line on the HQ camera frame. Without it the slit is taken to be at the centre column
   of the frame. If the line runs sideways, it asks for the registration snapshot first. It can
   also be typed in by hand.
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
   the mercury lines most. The 546 nm line must match, alone
   or merged with its neighbour, and with fewer than five lines so must a second mercury line. The likely
   places are each fitted in full, and the best has to lead clearly.
   If the camera sees past them, Eu 709 nm, argon 763.5, 811.5 and 842 nm (the lamp's filling) and the
   435.8 nm line again in the grating's second order (871.7 nm) hold the red end. The search starts from the
   previous fit, or for the printed spectrograph from the spectrum its grating and camera lens should
   give (otherwise from the Pi's wavelength list in `calibration.json`), and finds the lines even
   if that is well over 100 nm or 30% off, as it is when the slit sits a few tenths of a millimetre to one side
   (0.1 mm is about 27 nm with the 12 mm collimator). A match that would fit in another place too is refused. So the grating and the camera lens have to be set about right. With a sweep of 0 the motor stays still and 16 frames are
   added: point the slit straight at the lamp. Automatic exposure starts at 20 ms and halves
   whenever a frame saturates; saturated rows are left out. **Cancel** stops the scan.
   **Where the slit is.** The line worked out by the registration is only as good as the arm angle, the
   way the slit sits in its holder and the webcam's distortion, since it is carried on a long way from the
   part of the picture that was matched. So the sweep also measures it. The lamp lights the slit only while it
   is on it, so the slit is at the webcam column that brightens in step with the light on the
   spectrometer camera. The green line is moved sideways to that column (its tilt and heights stay as calculated) and the
   result is kept as `"slit_at"` in the registration. The lamp should be the brightest thing around and
   the sweep has to go right past it; if the answer is not clear, the line stays and the page says why. A few steps without a webcam picture do no harm. A new registration snapshot
   goes back to the calculated line, so do the lamp scan after it, and again whenever the slit or its holder has been out:
   that moves the wavelengths too. **Place slit line by hand** under the viewfinder does
   the same by eye.
   The result is the wavelength of every raw column for smile-corrected rows. The lines run
   from about 405 to 612 nm, or to 709 nm and beyond if those lines are seen. Past the last one it is extrapolated; expect
   a few tenths of a nm inside the lines and up to about half a nm at the red end.

Exposure is automatic unless one is typed in. The page warns if the shot was saturated or
dim. Each shot keeps its raw frame on the card (`CAL_REG.r12`, `CAL_SLIT.r12`,
`CAL_SMILE.r12`, `CAL_WL.r12` (the frame that saw the lamp best), each with a `.json`, plus
the webcam's `CAL_REG.jpg` and the lamp spectrum `CAL_WL.csv`: column, wavelength, counts). A finished wavelength scan also writes
`CAL_WL_LINES.json`, whether the fit worked or not; the page links to it under the result. It has the
message, every peak found (`column`, `height`, `width_px`, `snr`, and `nm` by the fit or by its best
guess), the lamp lines they were matched to, where the optics put the spectrum (`expected`), and the
spectrum itself. If a scan fails, that file is the one to look at or send on.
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
mercury-only lamp, and a scan without a lamp that must be refused. `test_orientation` takes a
simulated 1280x800 camera mounted in all 8 ways through the registration, the turning of its
packed frames and the check afterwards, and registers on repeating bookshelves. `test_optics` converts simulated calibrations to other lenses and
gratings and compares them with the exact answer.

## First-order design equations

Thin lenses, each centred on its axis, and the grating equation: design targets, without aberrations
or vignetting. The **Lenses and grating** settings use the same equations, apart from the slit width,
which the calibration does not need.

| Symbol | Meaning | Now |
|---|---|---|
| $f_1, f_2, f_3$ | objective, collimator, camera lens | 6, 12, 16 mm |
| $w$ | slit width | 20 µm |
| $G$ | grating lines per mm | 300 |
| $\alpha$ | grating tilt: angle of the light coming in, from the grating's normal | 10° |
| $\delta$ | arm angle between telescope and camera | 9.8° |
| $\beta$ | angle of the light leaving, from the normal; $\beta_0 = \alpha + \delta$ on the camera's axis | $\beta_0$ = 19.8° |
| $p$ | pixel size (OV9281) | 3 µm |
| $n_x, n_y$ | pixels along the spectrum and along the slit (camera on its side) | 800, 1280 |
| $\theta_s$ | motor step (1.8° / 16) | 0.1125° |
| $N$ | f-number of the objective | not measured |

**Wavelength on the sensor** (first order). The grating sends wavelength $\lambda$ to angle $\beta$, and the
camera lens puts it at $x$ from the middle of the frame:

```math
\sin\beta - \sin\alpha = G\,\lambda \qquad x = f_3 \tan(\beta - \beta_0) \qquad \lambda_0 = \frac{\sin(\alpha+\delta) - \sin\alpha}{G}
```

**Dispersion**, in nm per pixel. Only the grating and the camera lens count:

```math
\frac{d\lambda}{dx}\,p = \frac{p\,\cos\beta_0}{G\,f_3}
```

**Spectral resolution** set by the slit, and the width of the slit's image. The resolution depends on the
slit and the collimator, not on the camera lens, which only sets how many pixels the line covers:

```math
\Delta\lambda = \frac{w\,\cos\alpha}{G\,f_2} \qquad w' = w\,\frac{f_3}{f_2}\,\frac{\cos\alpha}{\cos\beta_0}
```

**Along the slit**: the length of slit the sensor sees, the field of view, and the angle of one row:

```math
h = n_y\,p\,\frac{f_2}{f_3} \qquad \mathrm{FOV} = 2\arctan\frac{h}{2 f_1} \qquad \theta_{row} \approx \frac{p\,f_2}{f_1 f_3}
```

**Across the slit** (the scan direction): the width of the slit in the scene, and motor steps per slit width.
About 2 or more samples the scene fully:

```math
\theta_w \approx \frac{w}{f_1} \qquad s = \frac{\theta_w}{\theta_s}
```

**Beam and light.** The beam after the collimator has to fit through the grating and the camera lens:

```math
D = \frac{f_2}{N} \qquad \text{signal per pixel on a broadband scene} \propto w
```

**Second order** of $\lambda$ lands on the first order of $2\lambda$, so a band is clean as long as its red end is
below twice the shortest wavelength that gets through the lenses.

Worked out for the present parts, and with a 25 mm collimator:

| | 6 / 12 / 16 mm, 20 µm slit | 6 / 25 / 16 mm, 20 µm slit |
|---|---|---|
| Wavelength in the middle $\lambda_0$ | 550 nm | 550 nm |
| Dispersion | 0.588 nm per pixel | 0.588 nm per pixel |
| Spectrum across 800 pixels | 313 to 781 nm | 313 to 781 nm |
| Slit-limited resolution $\Delta\lambda$ | 5.5 nm | 2.6 nm |
| Slit image $w'$ | 27.9 µm = 9.3 pixels | 13.4 µm = 4.5 pixels |
| Slit length seen $h$ | 2.9 mm | 6.0 mm |
| Field along the slit | 27° | 53° |
| One row | 0.021° | 0.045° |
| Slit width in the scene $\theta_w$ | 0.19° | 0.19° |
| Motor steps per slit width $s$ | 1.7 | 1.7 |

- The 20 µm slit still covers several pixels, so the pixels do not limit the resolution. Neighbouring
  columns can be added up to win back signal without losing much resolution.
- It passes 40% of the light of a 50 µm slit, so exposures are about 2.5 times longer.
- 1.7 steps per slit width is just under 2. The motor step is fixed at 1/16, so only a wider slit or a
  shorter objective raises it. In practice the loss is small.
- The field is what the sensor could see; the lenses may leave its ends dark, more so at 53°.
- The red end, 781 nm, is clean of second order if nothing below 390 nm gets through.

These follow the printed parts (`stl/src/common.scad`), where the light leaves the grating at 19.8° from its
normal.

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
`GET /api/files`, `GET /files/<name>`, `DELETE /files/<name>` (`SCAN_` files only), `POST /api/time?epoch_ms=...`,
`GET /api/motor/status`, `POST /api/motor/calibrate`, `POST /api/motor/move?angle=-45`,
`POST /api/motor/sleep`, `GET /api/camera/preview?exposure=66666&gain=1.0&pattern=0&zoom=0` (one
frame as a BMP, debayered and shrunk 4x or with `zoom=1` the centre at full resolution;
raw statistics in `X-Raw-*` headers and a focus score in `X-Focus`), `GET /api/webcam/status`, `GET /api/webcam/test`,
`POST /api/scan/start?angle=90&exposure=66666&comment=...`, `GET /api/scan/status`,
`POST /api/scan/cancel`, `GET /api/calibration`, `POST /api/calibration/offset?col=..&row=..`,
`POST /api/calibration/window?ul=466,198&lr=738,786`,
`POST /api/calibrate/start?step=registration|slit|smile|wavelength&exposure=0` (wavelength also
takes `angle=30`, 0 = hold still), `GET /api/calibrate/status`, `POST /api/calibrate/cancel`,
`POST /api/calibrate/slit?x=1014&dxdy=0`, `POST /api/calibrate/slit_line?col=401&row=220` (without them: back to the calculated line), `POST /api/calibrate/clear?what=registration|slit|smile|wavelength|orientation`,
and the viewfinder's frames at `http://<scanner>:81/webcam.jpg` (the newest webcam frame;
`?after=N` waits for one other than number N, which the last answer gave in `X-Frame-Seq`). `scan/start` also takes `line=centre`
and `smile=0` to skip the calibration.

## Reading frames on a computer

```sh
python3 tools/read_raw.py IMG_00001.json            # stats and a PNG preview
python3 tools/read_raw.py IMG_00001.json --npy      # unpacked uint16 array for numpy
python3 tools/read_raw.py IMG_00001.json --window 466 198 738 786   # Pi calibration window
```

## First bring-up checklist

1. Serial log shows `found IMX477, chip id 0x0477` (or `found OV9281 at 0x60, chip id 0x9281`),
   and the page's camera check says the sensor was found. If not: cable orientation, the
   enable GPIO, and the I2C pins (the check lists which I2C addresses answered).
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
| `tools/read_scan.py` | Reads scan files, makes the RGB preview, converts to hypercubes and the Pi pickle format |
| `tools/scan_db.py` | Downloads scans into a database on a disk and makes their hypercubes |
| `main/calib_math.c` | Registration, slit and smile maths (no ESP-IDF calls; tested on a computer by `test/`) |
| `main/cal_steps.c` | The calibration shots: capture, auto exposure, results into `calibration.json` |
| `tools/check_calibration.py` | Checks the registration and smile on a computer |
| `tools/convert_calibration.py` | Converts the Pi calibration pickle to `calibration.json` for the SD card |
| `tools/gen_imx477_regs.py` | Regenerates the register tables from the Raspberry Pi Linux driver |
| `main/c6_update.c` | Installs the built-in ESP-Hosted firmware on the ESP32-C6 Wi-Fi chip (`/api/c6/update`) |
| `c6_firmware/` | That ESP32-C6 firmware image, built by `tools/build_c6_firmware.sh` |

The register tables are values read out of the Raspberry Pi Linux `imx477` driver (GPL-2.0)
by `tools/gen_imx477_regs.py`, and out of the mainline Linux `ov9282` driver for the OV9281.
They are sensor settings, and no driver code is reused.
