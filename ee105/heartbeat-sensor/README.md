# Heartbeat Sensor (EE 105)

A Call of Duty style "heartbeat sensor": an HLK-LD2450 mmWave radar finds people,
Bluetooth beacons mark teammates as friendly and broadcast their live heart rate,
and a laptop shows it all on a radar screen.

## What's in here

| File | Runs on | What it does |
|---|---|---|
| `radar_scanner_ld2450/` | Scanner Nano (plugged into the laptop) | Reads the LD2450 radar + listens for beacons |
| `squad_heart_beacon/` | Each teammate's Nano, on a demo board (selector on Module 3) | Measures pulse, broadcasts `SQUAD-x:bpm` over Bluetooth |
| `heart_monitor/` | Any demo-board Nano (selector on Module 3) | Standalone heart-rate test, plugged into the laptop |
| `heartbeat_display.py` | Laptop | The radar screen |

## Setup

1. Arduino IDE > Library Manager > install **ArduinoBLE** and **SparkFun MAX3010x Pulse and Proximity Sensor Library**.
   Board: **Arduino Nano 33 BLE** (Mbed OS Nano Boards).
2. Laptop: `pip3 install pygame pyserial`

## Wiring: LD2450 -> scanner Nano

| LD2450 | Nano |
|---|---|
| 5V | VIN |
| GND | GND |
| TX | RX (D0) |
| RX | TX (D1) |

Go by the labels on the radar, not wire colors. **Check 5V and GND with a multimeter before powering.**
If it gets warm within seconds, unplug immediately.

## Run it

1. Upload `radar_scanner_ld2450` to the scanner Nano. In the Serial Monitor, `# radar frames:` should climb.
   - Stuck at 0: swap TX/RX. Still 0: set the radar to 115200 in the HLKRadarTool app and change `RADAR_BAUD`.
   - Dots move the wrong way: `FLIP_X = true`.
2. Beacons: heart rate comes from the **MAX30102** on Module 3 (I2C, schematic U5), so set the rotary
   selector to Module 3. Set `BEACON_NAME` in `squad_heart_beacon`, upload, and run it from a power bank.
   The wearer rests a fingertip lightly on the MAX30102 (it glows red); the orange LED flashes with each beat.
   Test a board first with `heart_monitor` + the Serial Monitor.
3. Close the Serial Monitor, then on the laptop:
   ```
   python3 heartbeat_display.py --list              # find the port
   python3 heartbeat_display.py --radar /dev/cu.usbmodemXXXX
   python3 heartbeat_display.py --demo              # fake data, no hardware
   ```
   Keys: Esc/Q quit. Add `--log data.csv` to record readings for the results section.

## Calibrate (in the demo room)

- `RSSI_AT_1M`: a beacon's dBm at exactly 1 m (read it in the FRIENDLIES list).
- `PATH_LOSS_N` = (dBm at 1 m - dBm at 3 m) / 4.77
- `MATCH_TOL_M`: raise if friends show red, lower if strangers show blue.

All three are at the top of `heartbeat_display.py`.

## Screen key

- **Red dot**: unknown person
- **Blue dot + name (+ bpm)**: teammate with a beacon
- **Dashed blue ring**: teammate heard over Bluetooth but not seen by the radar
