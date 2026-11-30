# BLDC Hub Motor Speed Control using PID

Closed-loop speed control of a BLDC hub motor on an Arduino-compatible microcontroller. Speed is measured from the motor's hall sensors and regulated with a PID controller. The output drives a PWM + direction + brake motor driver.

<!-- Add your result graph / demo GIF here -->
<!-- ![Step response](docs/step_response.png) -->

## How it works

```
 Setpoint (m/s) ──►(+)──► PID ──► PWM / DIR / BRAKE ──► Motor driver ──► BLDC hub motor
                   ▲ −                                                         │
                   │                                                           │
                   └──── Low-pass filter ◄──── Speed (m/s) ◄──── Hall sensors ─┘
```

1. **Feedback:** hall-sensor edges are counted in interrupts (quadrature decoding on two channels).
2. **Speed:** ticks counted every 50 ms are converted to m/s using the wheel diameter and ticks per revolution.
3. **Filtering:** a first-order low-pass filter smooths the coarse speed signal.
4. **Control:** a PID controller (`PID_v1`) computes a speed command, which is mapped to PWM with direction and brake control.
5. **Deadband:** when the target is ~0 and the wheel has stopped, the brake is applied instead of letting the motor jitter.

## Hardware

| Item | Value |
|---|---|
| Motor | BLDC hub motor, 0.3302 m (13") wheel |
| Feedback | Hall sensors, 60 ticks / revolution |
| Driver | PWM + DIR + BRAKE input BLDC driver |
| Controller | Arduino-compatible board (pins configurable at top of sketch) |

## Getting started

1. Install the **PID** library by Brett Beauregard from the Arduino Library Manager.
2. Open `BLDC_Hub_Motor_PID/BLDC_Hub_Motor_PID.ino`.
3. Set the wheel parameters and pin numbers at the top of the sketch for your hardware.
4. Upload and open the **Serial Plotter** (115200 baud) to watch the setpoint and measured speed.

With `ENABLE_STEP_TEST = true`, the setpoint runs this sequence: 0 → 1 m/s → 2 m/s → 0 → −1 m/s → 0.

> ⚠️ Lift the wheel off the ground for the first test.

## Plotting the response

Copy the Serial Monitor output into `log.csv`, then run:

```bash
pip install pandas matplotlib
python tools/plot_step_response.py log.csv
```

This saves `step_response.png` and prints the rise time, overshoot and steady-state error for each step.

## Tuning

| Parameter | Default | Notes |
|---|---|---|
| `left_kp` | 0.5 | Increase for a faster response |
| `left_ki` | 0.7 | Removes steady-state error; too high causes overshoot |
| `left_kd` | 0.0001 | Effectively off, so the controller works as PI |
| `LOOPTIME` | 50 ms | Control loop period |
| `FILT_A`, `FILT_B` | 0.854, 0.0728 | Heavier filtering is smoother but adds lag |

## Next steps

- Dual-wheel differential drive using the same controller
- ROS2 integration (`cmd_vel` → wheel speeds, odometry feedback)

## License

MIT, see [LICENSE](LICENSE).
