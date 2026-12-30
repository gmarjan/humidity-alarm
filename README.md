# Humidity Alarm (STM32F103C8T6 + HR202L)

A compact, standalone humidity alarm built around an **STM32F103C8T6** microcontroller, an AC-excited **HR202L** resistive humidity sensor, a dual-digit 7-segment LED display, and a piezo buzzer.

## Overview & Key Features
- **MCU:** STM32F103C8T6 (bare-metal C / CMSIS firmware)
- **Sensor:** HR202L resistive humidity sensor driven with **AC excitation** to prevent DC polarization and electrolysis
- **User Interface:** Dual-digit 7-segment LED display (`E20301-G-UR3-8-W`) and audible piezo buzzer alarm
- **Custom Hardware:** Custom PCB designed in Altium Designer with project-local component libraries

## Repository Structure
| Folder / File | Description |
| :--- | :--- |
| `Altium PCB/` | Altium Designer project (`.PrjPcb`), schematic, PCB layout, and local `.PcbLib` libraries (`2_Digit_Segment`, `BK-880`, `HR202L`) |
| `Keil Project2/` | Keil uVision firmware project |
| `LT Spice/` | Analog front-end / excitation circuit simulations (`.asc`) |
| `Description.docx` | Detailed design notes and documentation |
| `Humidity Sensor Waveforms/` | Captured scope waveforms verifying AC excitation and sensor response |

## Getting Started

### Hardware (Altium Designer)
1. Open `Altium PCB/Humidity_Alarm.PrjPcb`.
2. Project-specific footprint libraries are stored locally in the project folder using relative paths.
3. Run **Project → Compile PCB Project** to verify library and netlist integrity.

### Simulation (LTspice)
1. Open the `.asc` schematic inside `LT Spice/`.
2. Run the transient simulation to inspect excitation and signal conditioning behavior.

### Firmware (STM32)
1. Open the project in **STM32CubeIDE** (`Cube IDE/`) or **Keil uVision** (`Keil Project2/`).
2. Build the target and flash via **SWD**.

## Verification & Results
- **AC Excitation:** Verified via oscilloscope captures in `Humidity Sensor Waveforms/`.
- **Calibration / Bring-up:** *(For higher accuracy, measure the actual values of resistors R1, R21, R22, R23, and R24 and enter them into their respective constants in main.c file.)*

## License
MIT License