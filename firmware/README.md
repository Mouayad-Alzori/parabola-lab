# Firmware

Arduino code for the ESP32: [parabola_lab_esp32.ino](parabola_lab_esp32/parabola_lab_esp32.ino)

## Upload

1. Install the **esp32** boards by Espressif in the Arduino IDE.
2. Install the library **ESP32Servo** (Kevin Harrington). The Bluetooth and Preferences libraries come with the ESP32 boards.
3. Choose the board **ESP32 Dev Module** and the port, then upload.

The calibration tables in the code belong to our launcher. Another build needs its own values.

## Pins

| Part | GPIO | Note |
|---|---|---|
| Barrel servo, MG996R | 18 | Signal through 1 kΩ |
| Laser servo, SG90 | 19 | Signal through 1 kΩ |
| Pointing laser | 25 | 2N2222 switch |
| Buzzer | 16 | 2N2222 switch |
| Green ready light | 2 | |
| Infrared gates 1 and 2 | 34, 35 | Power from 3.3 V. Not used in the final version |
| Timing laser | 26 | 2N2222 switch. Not used in the final version |
| Laser receiver | 33 | Power from 3.3 V. Not used in the final version |

The servos run from 5 V. All parts share one ground.

![Block diagram of the control, measurement and power connections](../images/block-diagram.png)

## Commands

The board appears in Bluetooth as **ParabolaLab** (Nordic UART service). The same JSON lines work over USB at 115200 baud, one command per line.

| Command | What it does |
|---|---|
| `{"angle":30}` | Moves the barrel, 0 to 50 degrees |
| `{"laser_cm":43.9}` | Points the laser at this distance |
| `{"laser":0}` | Switches the pointing laser off (1 = on) |
| `{"test":1}` | Reports the state of the sensors |
| `{"beep":1}` | Sounds the buzzer |
| `{"off":1}` | Ends the shot and switches the pointing laser off |

The control page sends only `angle`, `laser_cm`, `test` and `off`.
