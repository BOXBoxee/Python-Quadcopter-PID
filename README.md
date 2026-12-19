# DIY Pen Plotter (scrap)

![Status](https://img.shields.io/badge/Status-Discontinued-B45309?style=for-the-badge)
![Arduino](https://img.shields.io/badge/Arduino-Uno_%2B_CNC_Shield_V3-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![Python](https://img.shields.io/badge/Python-Raspberry_Pi_Host-3776AB?style=for-the-badge&logo=python&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-555555?style=for-the-badge)

I built this 2-axis pen plotter a while back out of scrap wood, sticks, tape, screws, and a rubber belt. After losing the original code, I rewrote it from scratch and kept it readable so anyone working on a similar frame can follow along and modify it.

I used a Raspberry Pi and an Arduino Uno because those were the two boards I had on hand. The Pi takes a text prompt (like `"two airplanes dogfighting"`), gets stroke coordinates from the Gemini API, converts them to G-code, and sends them over USB to the Arduino to drive the motors and lift the pen.

## Project status

Discontinued. I ran out of time and got lazy about finishing it. Pushing it further also feels too advanced for where I am right now and would take more learning to make it work well.

The repo stays public so anyone can look through it, reuse parts of it, or remix it under the MIT License.

## AI usage

I used Claude AI while writing this code, though I did not vibe-code it from one prompt. I planned the layout, hardware, and program flow from the ground up to learn serial communication, G-code, and stepper timing.

When I hit bugs or hardware issues I could not solve on my own, I asked Claude to explain what broke so I could understand the fix. That is separate from the Gemini API inside `pi/prompt_to_paths.py`, which turns drawing prompts into stroke coordinates.

### Problems I fixed with Claude AI

1. **Slow stepper moves misbehaving (`arduino/plotter_firmware/plotter_firmware.ino`):** Passing long pause values straight into Arduino's `delayMicroseconds()` broke slow feed rates. On an Uno, `delayMicroseconds()` is accurate only up to `16383` microseconds, and larger values can wrap into short delays. Claude flagged that limit, so I added `sleepMicros()` to split longer waits into `delay()` plus the remaining microseconds.
2. **Serial memory risk on long plots (`arduino/plotter_firmware/plotter_firmware.ino`):** Reading serial lines into Arduino's `String` type can fragment the Uno's `2 KB` of SRAM during longer drawings. I replaced it with a fixed `char lineBuf[96]` buffer and an overflow check that replies `err:line_too_long` instead of cutting a coordinate in half.
3. **Abort byte sticking in the serial buffer (`pi/send_to_arduino.py`):** If the Uno was sitting idle when `Ctrl+C` sent `!`, that byte could stay in the line buffer and get stuck onto the front of `M112`. Sending `\n` right after `!` flushes the buffer before `M112` runs.
4. **Long diagonal moves timing out (`pi/send_to_arduino.py`):** A corner-to-corner move across a `150 mm x 150 mm` bed is `212.1 mm`. At `900 mm/min`, that takes `14.1 s` before counting the start/stop ramp, so a `10 s` timeout cut the stream short. Each move now gets `30 s` (`max(config.SERIAL_TIMEOUT_SEC, 30.0)`).
5. **Rounded coordinates crossing bed limits (`pi/paths_to_gcode.py`):** Rounding to two decimal places could push an edge coordinate past `BED_MAX_X_MM` or `BED_MAX_Y_MM`, or print `-0.00`, triggering `err:bounds` on the Arduino. `clamp_to_bed()` now floors the bed limits to two decimals and turns `-0.0` into `0.0`.

## Build photos and output

| Scrap frame build | Sample drawing on paper |
| :---: | :---: |
| ![Scrap-built 2-axis pen plotter frame](media/scrap_frame_photo.jpg) | ![Sample plotted output on paper](media/sample_dogfight_result.jpg) |

*Frame orientation:* Sticks, wood, tape, screws, and a rubber belt hold everything together. If your frame stands upright (`X` left-right, `Z` up-down) instead of flat on a table (`X` and `Y`), the code keeps standard `X` and `Y` G-code names and maps `Y` to the vertical axis. Flip `INVERT_X`, `INVERT_Y`, or `SWAP_XY` in the Arduino sketch if your motors move backwards or swapped.

## How it works

```text
[Text Prompt]
     |
     v
[Raspberry Pi]
  1. prompt_to_paths.py  -> asks Gemini API for 2D stroke coordinates (JSON)
  2. paths_to_gcode.py   -> fits to paper, clamps bounds, reorders strokes -> .gcode
  3. prompt_to_paths.py  -> saves a PNG preview straight from the G-code
  4. send_to_arduino.py  -> sends one line at a time over USB (115200 baud)
     |
     v
[Arduino Uno + CNC Shield V3]
  plotter_firmware.ino   -> steps the motors + start/stop ramp + slack take-up
                         -> moves the SG90 pen servo up and down gently
                         -> replies "ok" after each move finishes
```

The Arduino does not connect to the internet or read English prompts. It executes simple G-code lines and replies `ok` after each move so the Pi never overflows the serial buffer.

## Repository layout

```text
DIY-Pen-Plotter-Scrap/
├── README.md
├── LICENSE
├── .gitignore
├── media/
│   ├── scrap_frame_photo.jpg        # Photo of the scrap wood/stick/belt build
│   └── sample_dogfight_result.jpg   # Photo of the drawing on paper
├── docs/
│   └── wiring_and_protocol.md       # Pinout, A4988 Vref guide, and serial protocol
├── arduino/
│   └── plotter_firmware/
│       └── plotter_firmware.ino     # Stepper and servo code for the Uno
└── pi/
    ├── requirements.txt             # Python libraries for the Pi
    ├── config.py                    # Bed size, speeds, servo angles, and serial port
    ├── paths_to_gcode.py            # Turns JSON strokes into G-code (+ square test)
    ├── prompt_to_paths.py           # Prompt to JSON, G-code, and PNG preview
    └── send_to_arduino.py           # Sends G-code to Arduino and handles stops
```

Generated files (`.json`, `.gcode`, `.png`, `.log`) go into `output/`, which `.gitignore` excludes from Git.

## Parts used

- **Raspberry Pi:** connected to the Arduino over USB-A to USB-B
- **Arduino Uno + CNC Shield V3**
- **2x A4988 stepper drivers + 2x NEMA 17 steppers** (1.8 deg / 200 steps per rev)
- **SG90 micro servo** on `Z+` (`D11`, hardware PWM) to lift the pencil
- **12 to 24 V DC power supply** for the CNC Shield V3 (plus a separate 5 V supply for the SG90 if it resets the Uno)
- **Frame:** scrap wood, sticks, tape, screws, and a rubber belt (swap in GT2 belts and pulleys for a stiffer build)

Wiring, jumper settings, and A4988 `Vref` current-limit steps are in [`docs/wiring_and_protocol.md`](docs/wiring_and_protocol.md).

## Software to download

*Versions listed below were current in December 2026.*

| Program / tool | Where to install | Needed? | Version / notes | Link |
| :--- | :--- | :--- | :--- | :--- |
| **Arduino IDE** | Laptop / PC (or Pi) | Yes | `2.3.11` desktop (`1.8.19` legacy also available) | [Arduino Software](https://www.arduino.cc/en/software/) |
| **Raspberry Pi Imager** | Laptop / PC | Fresh Pi only | Windows, macOS, Linux | [Raspberry Pi Software](https://www.raspberrypi.com/software/) |
| **Python 3.11+** | Raspberry Pi (or PC) | Yes | `3.15.3` latest (`3.11` and newer supported) | [Python Downloads](https://www.python.org/downloads/) |
| **Git** | Raspberry Pi / PC | Yes, to clone | `2.56.1` latest | [Git Install](https://git-scm.com/install/) |
| **Google AI Studio (API key)** | Browser account | Live prompts only | Not needed for the built-in demos | [Gemini API Keys](https://aistudio.google.com/docs/api-key) |
| **CH340 / CH341 driver** | Windows / macOS | Clone boards only | Windows `4.0` / macOS `2.1` | [WCH Windows](https://www.wch-ic.com/downloads/CH341SER_EXE.html) · [WCH macOS](https://www.wch-ic.com/downloads/CH341SER_MAC_ZIP.html) |
| **CP210x VCP driver** | Windows / macOS | CP2102 clones only | Windows `11.6.0` / macOS `6.0.3` | [Silicon Labs CP210x](https://www.silabs.com/software-and-tools/usb-to-uart-bridge-vcp-drivers) |
| **Visual Studio Code** | Laptop / PC | Optional | Code editor | [VS Code Download](https://code.visualstudio.com/download) |

### Notes on each tool

- **Arduino IDE (`2.3.11`):** Uploads `arduino/plotter_firmware/plotter_firmware.ino` and runs Serial Monitor checks at `115200` baud. Supports Windows 10 (64-bit) or newer, macOS 10.15 Catalina (64-bit) or newer, and Linux 64-bit AppImage. If the AppImage fails with a `libfuse.so.2` or FUSE error, run `sudo apt-get -y install libfuse2`. Full guide: [Arduino Help Center](https://support.arduino.cc/hc/en-us/articles/360019833020-Download-and-install-Arduino-IDE).
  - *Servo library:* On an Uno, the Arduino `Servo` library disables PWM on `D9` and `D10` no matter which pin drives the servo. Since the SG90 signal wire goes on `D11` (`Z+`), it does not conflict. If the Uno resets when the pen drops, power the servo from its own 5 V supply and tie its ground to Arduino GND.
- **USB-to-serial drivers (clone boards only):** Genuine Arduino Unos enumerate as `/dev/ttyACM0` on Linux and Raspberry Pi without extra drivers. Clone boards with CH340/CH341 or CP210x chips appear as `/dev/ttyUSB0`.
  - **WCH CH340/CH341:** `CH341SER.EXE` v4.0 (2026-06-24) for Windows, `CH341SER_MAC.ZIP` v2.1 (2026-08-31, OS X 10.9 to 10.15 and 11+) for macOS, and `CH341SER_LINUX.ZIP` v1.8 (2024-10-24) on the [WCH Linux driver](https://www.wch-ic.com/downloads/CH341SER_LINUX_ZIP.html) page if a Linux kernel does not recognize the chip.
  - **Silicon Labs CP210x:** Universal Windows Driver v11.6.0 (2026-10-02) and Mac OSX Driver v6.0.3 (2025-05-30); Linux 3.x.x/4.x.x drivers live in the kernel tree.
- **Raspberry Pi Imager and OS:** Download Imager from [raspberrypi.com/software](https://www.raspberrypi.com/software/) to flash the microSD card. On the [Raspberry Pi OS downloads page](https://www.raspberrypi.com/software/operating-systems/), **Raspberry Pi OS (64-bit)** (Debian Trixie, Dec 16, 2026) needs `5,552 MB`, **Lite** needs `2,976 MB`, and **Legacy (64-bit)** (Debian Bookworm, Dec 16, 2026) needs `5,968 MB`.
- **Python 3.11+ and virtual environment (`venv`):** Python 3.10 reached end of life on October 1, 2026 (`3.10.22` was the final release). Use Python 3.11 or newer inside a `venv` folder because Raspberry Pi OS (Bookworm and Trixie) blocks global `pip install` calls with `externally-managed-environment`.
  - **Installed by `pi/requirements.txt`:**
    - [`google-genai`](https://pypi.org/project/google-genai/) (`>=3.11.1`): Calls the Gemini API. Major version 3 defaults the Gemini Developer API to `v1`, uses `httpx2`, and recommends the Interactions API (`client.interactions.create(...)`) for new code.
    - [`pyserial`](https://pypi.org/project/pyserial/) (`>=3.5`, released Nov 22, 2020): Handles USB serial I/O and port discovery.
    - [`matplotlib`](https://pypi.org/project/matplotlib/) (`>=3.11.2`, released Sep 11, 2026): Draws the PNG preview of the G-code (wheels cover CPython 3.11 to 3.15).
    - [`python-dotenv`](https://pypi.org/project/python-dotenv/) (`>=1.2.4`, released Oct 1, 2026): Loads `GEMINI_API_KEY` from `.env` (dropped Python 3.9 in `1.2.2`).
- **Google AI Studio API key (live prompts only):** Create a key using the [Google AI Studio API Key guide](https://aistudio.google.com/docs/api-key). New keys created in AI Studio are auth keys and can take up to a minute to activate, so retry if the first call returns HTTP 401. The default model in `pi/config.py` is [`gemini-4-hydrogen`](https://aistudio.google.com/docs/models/gemini-4-hydrogen), which offers both a free tier and a paid tier.
- **Git and VS Code:** [Git](https://git-scm.com/install/) clones or forks the repo. [VS Code](https://code.visualstudio.com/download) is optional; pair it with the Python extension and pick `.venv` as your interpreter.

## Setup

### 1. Install Arduino IDE and verify the sketch
1. Install [Arduino IDE](https://www.arduino.cc/en/software/) and open `arduino/plotter_firmware/plotter_firmware.ino`.
2. Select **Tools > Board > Arduino AVR Boards > Arduino Uno** and click **Verify**.
3. Confirm it compiles with no missing `Servo.h` errors.

### 2. USB drivers and Linux permissions
1. Plug the Uno in over USB. If no port shows up on Windows or macOS, install the CH340 or CP210x driver above and reconnect the cable.
2. On Linux or Raspberry Pi OS, add your user to the `dialout` group once, then log out and back in:
   ```bash
   sudo usermod -a -G dialout $USER
   ```
3. Run `groups` to verify `dialout` is listed, and `ls -l /dev/ttyACM* /dev/ttyUSB*` to confirm the board appears.

### 3. Upload firmware and test serial
1. Select the Uno under **Tools > Port** and click **Upload**.
2. Open **Tools > Serial Monitor** at `115200` baud with the line ending set to **Newline**.
3. The monitor prints `READY` once after booting. Sending `M114` returns the current position followed by `ok`.

### 4. Clone the repo and set up Python (`venv`)
```bash
git clone [https://github.com/BOXBoxee/DIY-Pen-Plotter-Scrap.git](https://github.com/BOXBoxee/DIY-Pen-Plotter-Scrap.git)
cd DIY-Pen-Plotter-Scrap
python3 --version
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install --upgrade pip
python3 -m pip install -r pi/requirements.txt
```
*(On Windows PowerShell, activate with `.venv\Scripts\activate`.)*

Verify `python3 --version` prints 3.11 or newer, and run `python3 -m pip show google-genai pyserial matplotlib python-dotenv` to confirm all four installed without `externally-managed-environment`.

### 5. Run the built-in tests (no API key needed)
```bash
# Built-in dogfight sample (writes JSON, G-code, and PNG preview)
python3 pi/prompt_to_paths.py --demo-dogfight

# 40 mm x 40 mm calibration square with X diagonals
python3 pi/paths_to_gcode.py --demo-square

# List connected USB serial ports
python3 pi/send_to_arduino.py --list-ports

# Validate G-code lines without opening serial
python3 pi/send_to_arduino.py output/dogfight_sample.gcode --dry-run
```

Open `output/dogfight_sample_preview.png` to confirm both planes fit inside the dashed margin box. `--list-ports` prints the Arduino port, and `--dry-run` checks that each line is ASCII and `95` bytes or less.

### 6. Optional: live prompts with the Gemini API
Create a `.env` file in the root folder (already gitignored) or export the variable in your shell:

```text
GEMINI_API_KEY=your_api_key_here
```

Wait a minute after creating a new key, then run:

```bash
python3 pi/prompt_to_paths.py "two airplanes dogfighting"
```

This writes `output/two_airplanes_dogfighting.json`, `.gcode`, and `_preview.png`. Check the PNG before letting the motors run.

### 7. Stream to the Arduino
Move the pen by hand to bottom-left `(0, 0)`, clear the frame, and start streaming:

```bash
python3 pi/send_to_arduino.py output/dogfight_sample.gcode --port /dev/ttyACM0
```

Press **`Ctrl+C`** anytime to abort. It sends `!` followed by `M112` to lift the pen and turn off the stepper drivers.

## Calibration for scrap frames

Keep these values matched between `arduino/plotter_firmware/plotter_firmware.ino` and `pi/config.py`:

| Setting | Default | How to adjust |
| :--- | :--- | :--- |
| `STEPS_PER_MM_X` / `STEPS_PER_MM_Y` | `80.0` | Baseline for 1/16 microstepping + 20T GT2 pulley (`3200 / 40`). Run `--demo-square`, measure the 40 mm sides with a ruler, then set `new_val = old_val * (commanded_mm / measured_mm)`. |
| `BED_MAX_X_MM` / `BED_MAX_Y_MM` | `150.0` | Max travel in mm before the carriage hits the frame. Both Python and Arduino block moves outside this range. |
| `INVERT_X` / `INVERT_Y` / `SWAP_XY` | `false` | Flip directions or swap axes in software instead of rewiring. |
| `BACKLASH_X_MM` / `BACKLASH_Y_MM` | `0.0` | If closed shapes leave gaps on stretchy rubber belts, try `0.3` to `1.0` mm instead of over-tightening the belt and bowing the frame. |
| `PEN_UP_ANGLE` / `PEN_DOWN_ANGLE` | `95` / `55` | Test with `M5` and `M3 S<angle>` so the pencil clears the paper when up and touches lightly when down (default settle time is `0.5 s`). |

## Serial commands (`115200` baud, `\n` ending)

| Command | Action |
| :--- | :--- |
| `G0 X<mm> Y<mm>` | Rapid move (usually pen up) |
| `G1 X<mm> Y<mm> [F<mm/min>]` | Drawing move with Bresenham stepping |
| `G92 [X<mm>] [Y<mm>]` | Sets current position as `(0, 0)` (or given coordinates) |
| `M3 [S<angle>]` | Lowers the pen gently to the draw angle |
| `M5` | Lifts the pen gently to the travel angle |
| `M18` | Disables stepper drivers so you can move the belts by hand |
| `M114` | Prints current X/Y position and pen state |
| `M112` | Emergency stop (lifts pen and disables drivers) |
| `!` | Single-byte abort checked inside the stepping loop |

Lines stay at `95` characters or under (`LINE_BUF_SIZE = 96` including the null byte). Blank lines and `;` comments return `ok`. See [`docs/wiring_and_protocol.md`](docs/wiring_and_protocol.md) for the full protocol.

## Upgrade ideas

- Add limit switches on `X` and `Y` to home automatically instead of parking at `(0, 0)` by hand.
- Replace rubber belts and tape with GT2 belts, pulleys, and a 3D-printed pen carriage.
- Add a single-stroke font mode for plotting captions or dates next to drawings.
- Add a small local web page on the Raspberry Pi for typing prompts from a phone.

## License

[MIT](LICENSE)
