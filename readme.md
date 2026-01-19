# CircleMadness SP1 — Arduino Firmware

Firmware and configuration files for the **CircleMadness SP1** DIY sim racing pedals:
- **Brake**: 3D-printed pedal with **load cell** (via amplifier board)
- **Throttle / Clutch**: 3D-printed pedals with **Hall-effect sensors**
- Target MCU: **Arduino Pro Micro (ATmega32U4)**

---
This repo contains:
- An **`.ino`** sketch to flash to the Pro Micro
- A **`boards.txt`** entry to give the device a custom **USB name** and **VID/PID**


## Contents

- `CircleMadness_SP1.ino`  
    Main firmware to compile and upload to the Pro Micro.

- `boards.txt`  
    Custom board definition for Arduino IDE (sets product name + VID/PID).


## Requirements

- **Arduino IDE** (or another AVR-compatible workflow)
- **Arduino AVR Boards** installed
- **Arduino Pro Micro (ATmega32U4)** compatible board
- Appropriate pedal electronics:
    - Load cell + amplifier (commonly HX711-style boards)
    - Hall sensors + magnets
- USB cable capable of data

## Custom USB Name + VID/PID (`boards.txt`)

The included `boards.txt` is intended to add a custom board entry so the pedals show up with a recognizable name and (optionally) a custom VID/PID.

### Install / Apply

1. Locate your Arduino AVR platform folder (path varies by OS/IDE install).
2. Backup the existing `boards.txt`.
3. Merge the provided entry into the existing `boards.txt` (do not overwrite unless you know what you’re doing).
4. Restart Arduino IDE.
5. Select the new custom board entry from **Tools → Board**.

## Flashing the Firmware (`.ino`)

1. Open Arduino IDE.
2. Open the `.ino` sketch.
3. Select the board:
     - **Tools → Board → Arduino Leonardo** or **SparkFun Pro Micro** (depending on your setup)
4. Select the correct port:
     - **Tools → Port**
5. Click **Upload**.

> Note: Some Pro Micro clones require selecting the correct **CPU speed** (e.g., 5V/16MHz vs 3.3V/8MHz) if you use a Pro Micro board package.


## Calibration / Tuning

Typical things you may need to adjust in the sketch:
- Load cell scale factor / gain

Search inside the `.ino` for constants or configuration sections and adjust to match your mechanical setup.

things you can adjust via the software:
- Deadzones and min/max ranges for Hall sensors
- Axis direction (invert)


## Troubleshooting

- **Upload fails / not found**: Pro Micro may need a reset into bootloader mode (double-tap reset).
- **Wrong readings / inverted axes**: Check wiring, sensor orientation, and inversion settings in code.
- **Noisy brake signal**: Improve filtering, wiring, and load cell amplifier stability.

## License

This project is licensed under the **Creative Commons Attribution 4.0 International (CC BY 4.0)** license.

- License text: https://creativecommons.org/licenses/by/4.0/
- You are free to **share** and **adapt** the material for any purpose, even commercially, **as long as proper attribution is given**.

## Credits

- **Aron Kahrs** — maker of the pedals; author of the software and firmware.