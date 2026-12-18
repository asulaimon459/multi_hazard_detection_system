# Sensor-Based Multi-Hazard Detection System

Final-year project (TEL 599), Department of Electrical and Electronic Engineering, University of Ibadan.
Author: Sulaimon Abdulroqeeb Babatunde Matric number 231459
## What it does

This system watches a room for smoke and gas leaks. When it detects any of them, it sounds a local buzzer, sends an SMS to a saved phone number, and, if the hazard is still there a minute later, calls the number and plays a spoken warning that says what was detected. Detection status is shown on a 20x4 LCD.

## How it works

1. Warm-up: The MQ sensors need heating time, so smoke and gas monitoring starts after 10 minutes. 
2. Detection. The MQ-2 (smoke) and MQ-5 (gas) are read on the Uno's analog pins. A hazard is confirmed only if the reading stays above its threshold for 5 seconds, which avoids false alarms from brief spikes.
3. Local alarm: The buzzer sounds for 10 seconds, alternating between two tones. Key D silences it.
4. SMS: An alert is sent to the saved number, listing which hazards are active. It retries up to 3 times.
5. Voice call: One minute after the SMS, if the hazard is still present, the system calls the saved number. If the call is not answered, it retries and alternates between the two saved numbers. When someone answers, the DFPlayer Mini plays the matching spoken warning (smoke, gas, or burnt smell) through the speaker over the call.
6. Reset: When all hazards clear, the system returns to normal monitoring.

## Hardware

| Part | Purpose |
|---|---|
| Arduino Uno | Main controller |
| Arduino Nano | Reads the ZP101 and signals the Uno |
| MQ-2 | Smoke sensor |
| MQ-5 | Gas (LPG) sensor |
| ZP101 | Burnt-smell sensor |
| SIM800L | SMS and voice calls |
| DFPlayer Mini + SD card | Stores and plays warning recordings |
| TDA2822M amplifier + speakers | Audio output |
| 20x4 I2C LCD | Status display |
| 4x4 matrix keypad | Entering phone numbers, calibration |
| KY-006 passive buzzer | Local alarm |
| 18650 cells with buck converters | Power supply |

## Pin connections (Arduino Uno)

| Pin | Connected to |
|---|---|
| A0 | MQ-2 analog output |
| A1 | MQ-5 analog output |
| A4 / A5 | LCD SDA / SCL |
| D0 / D1 | DFPlayer TX / RX |
| D2 / D3 | SIM800L TX / RX |
| D4 to D7 | Keypad rows |
| D8 to D11 | Keypad columns |
| D12 | Burnt-smell signal from the Nano |
| D13 | Buzzer |

## Using the system

Keypad controls:

| Key | Action |
|---|---|
| 0-9 | Enter a phone number |
| * | Save the number |
| # | Cancel entry |
| A | Enter or change phone number 1 (when idle) |
| D | Silence the buzzer during an alarm; edit phone number 2 when idle |
| B | Calibrate the MQ-2 in clean air (when idle) |
| C | Calibrate the MQ-5 in clean air (when idle) |

Numbers are entered in Nigerian format (for example 080... ) and stored in the Uno's EEPROM, so they survive power loss.

After the warm-up, calibrate each MQ sensor in clean air with keys B and C.

## Uploading the code

1. Install the Arduino IDE and these libraries: LiquidCrystal_I2C, Keypad, DFRobotDFPlayerMini.
2. Disconnect the DFPlayer from pins D0 and D1. It shares the Uno's hardware serial with the USB upload.
3. Open the .ino file in the firmware folder and upload it to the Uno.
4. Reconnect the DFPlayer.

The SD card needs a folder named MP3 containing 0001.mp3 (smoke warning), 0002.mp3 (gas warning) and 0003.mp3 (burnt smell warning).

