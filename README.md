# Ball on Beam

Closed-loop ball-on-beam balancer: fan-driven beam, Arduino Mega, MPU6050 IMU, VL53L4CD distance sensor,
potentiometers for live PID tuning and an I2C LCD. March 2024.

Moved out of the [thermistor](https://github.com/pedrigalchristian/thermistor) repo, where it started.

## Layout
- `src/main-<env>.cpp`: one sketch per PlatformIO environment (`test`, `finalproj`, `finalprojdrone`, `outerloop`)
- `arduino/finalproj.ino`: Arduino IDE version of the final project sketch
- `matlab/`: plant model, Simulink diagrams, Control System Designer sessions and PID gains

## Build
```sh
pio run -e outerloop            # build
pio run -e outerloop -t upload  # flash the Mega
```
