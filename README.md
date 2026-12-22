# IoT-Based Remote Voltage Regulator

A closed-loop voltage regulator you control from Telegram. An ESP32 turns a fixed 5 V supply into an adjustable **0 to 2.4 V** output, measures the result, and corrects it every 250 ms. The actual voltage is shown on a 7-segment display, and the bot sends an alert if the output drifts from the set value.

Term project, College of Engineering, Qassim University, December 2026.
**Khalid AlTowayan** and **Saleh AlHarkan**

![Block diagram](docs/images/block-diagram.png)

## How it works

1. The ESP32 generates a 5 kHz, 12-bit PWM signal on GPIO25.
2. An RC low-pass filter (1 kΩ, 470 µF, τ = 0.47 s) smooths it into a DC voltage.
3. An NPN emitter follower buffers that voltage so it can drive a load of about 15 to 20 mA.
4. A divide-by-2 network returns the output to the ADC on GPIO34.
5. The firmware starts from a feed-forward duty cycle, then trims it with a slow integral term. A hold-off, a measurement filter and a lock band keep the output from hunting.

## Hardware

![Schematic](docs/images/schematic.png)

| Part | Value | Role |
|---|---|---|
| ESP32 DevKit | 30-pin | Controller, Wi-Fi |
| Q1 | 2N2222 or BC547 | Emitter-follower pass transistor |
| R1, C1 | 1 kΩ, 470 µF 25 V | PWM low-pass filter |
| R2 | 10 kΩ | Bleeder |
| R3, R4 | 10 kΩ each | ADC divider (÷2) |
| R5 | 1 kΩ | ADC pin protection |
| R6, LED | 220 Ω | Output indicator |
| R7 | 1 kΩ | Optional test load |
| Display | 3641BS, common anode | Shows the measured voltage |
| R8 to R10 | 220 Ω each | Digit current limiting |

### Pins

| Function | GPIO |
|---|---|
| PWM output | 25 |
| ADC input | 34 |
| Segments a, b, c, d, e, f, g, dp | 13, 14, 27, 33, 32, 23, 19, 18 |
| Digits 1, 2, 3 | 16, 17, 21 |
| Relay (optional, off by default) | 26 |

## Setup

1. In the Arduino IDE, install the **esp32** core by Espressif and select **ESP32 Dev Module**.
2. From the Library Manager, install **UniversalTelegramBot** (Brian Lough) and **ArduinoJson 6.x**.
3. Create a bot with [@BotFather](https://t.me/BotFather) and copy its token.
4. In `firmware/voltage_regulator/`, copy `secrets.example.h` to `secrets.h` and enter your Wi-Fi details and bot token. The network must be 2.4 GHz.
5. Upload the sketch and send the bot any message. It replies with your chat ID.
6. Put that ID in `SECRET_CHAT_ID` and upload again. From then on the bot obeys only that chat.

`secrets.h` is ignored by Git. Keep your token out of commits.

## Bot commands

The bot replies in Arabic.

| Command | Action |
|---|---|
| `/start`, `/help` | List the commands |
| `/on`, `/off` | Enable or disable the output |
| `/set 2.0` | Set the target voltage, 0 to 2.4 V |
| `/read` | Report the measured voltage |
| `/status` | State, target, measured voltage, error % and PWM duty |
| `/cal 1.02` | Set the ADC correction factor, 0.8 to 1.2 (multimeter reading ÷ bot reading) |
| `/load on`, `/load off` | Switch the load relay (only when `USE_RELAY` is 1) |

The bot sends an alert when the error stays above 0.05 V or 5 % of the target (whichever is larger) for 5 seconds, and a second message when the output recovers.

<img src="docs/images/telegram-session.png" alt="Telegram session showing set-points, an alert and a recovery message" width="380">

## Simulation

These plots come from a behavioral model in Python that uses the same control constants as the firmware. They are computed, not measured on the hardware.

| Step to 2.0 V | 30 mV load disturbance |
|---|---|
| ![Step response](docs/images/sim-step-response.png) | ![Load disturbance](docs/images/sim-load-disturbance.png) |

In the model, the final error stays below 20 mV for every set-point tested.

## Limitations

- It is a linear, low-current design. Efficiency is about V_out / 5 V, so it is not a power supply.
- The Telegram connection skips TLS certificate checks (`setInsecure()`), which is acceptable for a class demo but not for real use.
- The calibration factor resets on reboot unless you set `g_cal` in the code.

## Documents

- [Project report (Word)](docs/IoT-Based_Remote_Voltage_Regulator_Report.docx)
- [Presentation (PowerPoint)](docs/IoT-Based_Remote_Voltage_Regulator_Slides.pptx)
