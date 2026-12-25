# DC Motor Speed Control Using a PID Controller

Closed-loop speed control of a DC gear-motor with an encoder, built with an Arduino Uno. Switch between Open-loop, P, PI and PID control and compare the response live.

![Prototype](images/prototype.jpg)

## Features
- Four control modes selected by push buttons (with software debouncing)
- Speed measurement from the encoder using an interrupt, sampled every 100 ms
- Anti-windup by integral clamping, integrator reset on mode change
- 16×2 I2C LCD for mode, target and actual speed; LEDs for the active mode
- Live Target / Actual / PWM output to the Arduino Serial Plotter

## Hardware
Arduino Uno, L298N motor driver, JGB37-520 12 V gear-motor with encoder, 16×2 I2C LCD (0x27), potentiometer, 3 push buttons, 3 LEDs, 12 V DC supply.

| Signal | Arduino pin |
|---|---|
| Encoder A / B | D2 / D3 |
| L298N ENA / IN1 / IN2 | D11 / D10 / D9 |
| Buttons P / PI / PID | D6 / D5 / D4 |
| LEDs red / green / yellow | D12 / D8 / D7 |
| Potentiometer | A0 |
| LCD SDA / SCL | A4 / A5 |

Keep the Arduino and motor-driver grounds common. Do not connect the 12 V motor supply to the breadboard 5 V rail.

## Getting started
1. Install the `LiquidCrystal I2C` library in the Arduino IDE.
2. Open `src/dc_motor_pid/dc_motor_pid.ino` and upload it to the Uno.
3. Open the Serial Plotter at 115200 baud.
4. Set the speed with the potentiometer and pick a mode. Press the active button again to return to open loop.

## Results (Kp = 1.5, Ki = 2.0, Kd = 0.05, target 140 RPM)

| Mode | Actual speed | Steady-state error |
|---|---|---|
| Open loop | ≈ 158 RPM | ≈ +13 % |
| P | ≈ 85.5 RPM | ≈ −39 % |
| PI | ≈ 140 RPM | < 1 % |
| PID | ≈ 140 RPM | < 1 % |

![Comparison](images/comparison.png)
![PI response](images/pi_response.png)

Values were read from Serial Plotter screenshots. PI was enough for this setup: PID gave no steady-state improvement and added some PWM ripple.

## Future work
- Low-pass filtered derivative on the measured speed
- Quadrature decoding for better resolution
- Logging data to measure rise time and overshoot for all modes

## Links
- [Full report](docs/DC_Motor_PID_Report.docx)
- [Demo video](https://drive.google.com/file/d/1KMo1auh4_lXf-PARfpp0hi2B_z8kVkEZ/view?usp=sharing)

## Team
Team project by 8 members. Repository maintained by **Nada Nael Elsayed Elsetiha**.
