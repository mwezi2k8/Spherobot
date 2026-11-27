<h1 align="center">
<br>
<img width="700" alt="ThetaRoll controller" src="https://github.com/user-attachments/assets/f6828355-667f-449c-8f4e-5a76f494d64a" />
<br>
Spherical Bot (ThetaRoll)
<br>
</h1>

<h3 align="center">

A wireless self-rolling spherical robot with a custom joystick controller!

</h3>

Our project is a wireless spherical robot. The robot is built to tackle challenging terrain while maintaining stability, agility, and precise manual control. The sphere shape lets it move through rocks, sand, rough terrain, hills, speed bumps, narrow pathways and sharp turns, and the outer shell protects the parts inside. It is driven with a wireless joystick controller. The build log is in [JOURNAL.md](JOURNAL.md).

## How it works

```
controller (XIAO ESP32-C3)                         bot (XIAO ESP32-C3)
2 joysticks -> filter + curve  ==WiFi / UDP 4210==>  mix -> ramp -> 2 motors
ARM / KILL / PRECISION / CAL      ControlPacket        encoders, battery sense, failsafe
```

- The bot makes its own WiFi hotspot `ThetaRoll` at `192.168.4.1`, so no router is needed
- The controller sends throttle and steering about 50 times a second, with a checksum on every packet
- The bot mixes them into left / right motor speeds and ramps the PWM so the sphere doesn't jerk
- If no valid packet arrives for 300 ms the motors stop

## The controller

<div align="center">

| Controller case | Tyre |
| --- | --- |
| <img width="420" alt="controller" src="https://github.com/user-attachments/assets/f6828355-667f-449c-8f4e-5a76f494d64a" /> | <img width="420" alt="tyre" src="https://github.com/user-attachments/assets/22c96890-dc52-4f81-9a6e-97c56716dab2" /> |

</div>

The 3D-printed case has two parts: a base with smooth edges and the name engraved, and a top with holes for the two joysticks, the buttons and an indicator. The tyre is made to fit the inside of the sphere with no gap.

| Button | Pin | Action |
| --- | --- | --- |
| ARM | D2 | arm / disarm the bot |
| KILL | D3 | instant stop |
| PRECISION | D4 | slow mode (half speed) |
| CAL | D5 | re-centre the joysticks |

Throttle joystick on A0, steering joystick on A1. All buttons go to GND (internal pull-ups).

## The bot

| Function | Pin |
| --- | --- |
| Left motor IN1 / IN2 | D1 / D2 |
| Right motor IN1 / IN2 | D3 / D10 |
| Left encoder A / B | D4 / D5 |
| Right encoder A / B | D6 / D7 |
| Battery sense (100k / 33k divider) | A0 |

## Firmware

| File | Runs on |
| --- | --- |
| `firmware/controller/controller.ino` | controller XIAO ESP32-C3 |
| `firmware/receiver/receiver.ino` | bot XIAO ESP32-C3 |

Both files were fixed and completed with help from AI from my first version: the typos are fixed, the two sides now use the same WiFi name and the same packet layout, and the receiver has its missing setup and loop. They have not been run on the hardware yet, so test with the wheels off the ground first.

1. Arduino IDE: install the "esp32" boards package by Espressif, board "XIAO_ESP32C3"
2. Flash `receiver.ino` to the bot and `controller.ino` to the controller
3. Power the bot first, then the controller. Keep the joysticks still while it calibrates
4. Press ARM to drive, KILL to stop

Set `ENCODER_COUNTS_PER_REV` in `receiver.ino` to your encoder's counts per revolution, and flip `LEFT_MOTOR_REVERSED` / `RIGHT_MOTOR_REVERSED` if a wheel turns the wrong way.

## Files

| Folder | What's inside |
| --- | --- |
| `cad` | controller (`controller.f3z`), tyre (`tyre.f3d`), PS2 joystick model (`ps2Joystick.STEP`) |
| `firmware` | controller and bot code |
| `images` | artwork |
| `JOURNAL.md` | build journal |
| `BOM.csv` | parts list |

## BOM

### Controller

| No. | Component | Qty. | Use |
|---:|---|---:|---|
| 1 | XIAO ESP32-C3 | 1 | Processes joystick inputs and sends control commands wirelessly |
| 2 | Joystick Module | 2 | Controls forward/reverse and left/right movement |
| 3 | Push Button | 4 | ARM, KILL, Precision Mode and Calibration |
| 4 | Li-Po Battery | 1 | Powers the controller |
| 5 | Power Switch | 1 | Turns the controller ON/OFF |
| 6 | TP4056 Charging Module | 1 | Charges the Li-Po battery |
| 7 | LED Indicator | 2 | Shows power/status or charging state |
| 8 | Resistors | 4 | Current limiting and signal conditioning |
| 9 | JST Connector | 1 pair | Connects the battery safely |
| 10 | Connecting Wires | 1 set | Electrical connections between components |
| 11 | M3 Screws | 8 | Secures the controller enclosure |
| 12 | 3D-Printed Controller Enclosure | 1 set | Houses and protects all controller components |

### Bot

| No. | Component | Qty. | Use |
|---:|---|---:|---|
| 1 | XIAO ESP32-C3 | 1 | Receives commands and drives the motors |
| 2 | Gear motor with encoder | 2 | Drive, with speed feedback |
| 3 | Dual H-bridge motor driver | 1 | Runs both motors from PWM |
| 4 | 2S battery pack | 1 | Powers the bot |
| 5 | 100k + 33k resistors | 1 each | Battery voltage divider |
| 6 | Tyres (43 mm) | 2 | Traction inside the sphere |
| 7 | Spherical shell | 1 | Outer body that rolls |

Same lists in [BOM.csv](BOM.csv).
