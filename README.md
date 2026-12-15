# CubeSat
Work on building a 2-axis flywheel 1U CubeSat Demonstrator

## Layout

| Folder | Contents |
|---|---|
| `controls/current` | Controls work for the current design (Structures V5.1): MATLAB model, tuning code, results and the controller header. Start here. |
| `controls/outdated` | Earlier controls files, kept for reference. Do not use their numbers. |
| `controls_learning` | Notes on PID, transfer functions, Laplace transforms, state space and the inverted pendulum |
| `docs` | Communication protocol spec between the ESP32-S3 and the STM32 |
| `CubeSat` | CubeSat spec and controls meeting notes |

See `controls/README.md` for the controls results and how to reproduce them.
