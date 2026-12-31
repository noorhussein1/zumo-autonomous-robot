# Autonomous Zumo 32U4 Robot: PD Control, Odometry and Sensor-Based Navigation

Embedded C++ program that drives a Zumo 32U4 robot through a full course without human input: line following, obstacle bypass, stop-line detection, crosswalk counting, and finding and touching a target at an unknown position.

Course project (Advanced Autonomous Systems Laboratory), Electrical Engineering, Tel Aviv University. Done in a team of three.

## Goal

Combine sensing, feedback control and navigation in one embedded program that completes a multi-stage course and logs its own motion data in real time.

## Languages and tools

- C++ (Arduino), Zumo32U4 library
- Hardware: 5 reflectance sensors, wheel encoders, front proximity sensors, 2 motors, OLED display, buzzer
- Serial logging of position, velocity, error and heading

## How it works

| Stage | Task | Method |
|---|---|---|
| 1 | Follow the line | PD control with speed ramping, for a tuned time of 2.65 s |
| 2 | Bypass the obstacle | Timed turns, then a curve until a sensor finds the line |
| 3 | Follow the line to the wide stop line | Gentler PD control; stops when 4 of 5 sensors read black 3 times in a row |
| 4 | Reposition | Timed turns and a straight segment |
| 5 | Cross 5 black strips | Line detection with 3 of 5 sensors, with a stop and a beep on each strip |
| 6 | Find and touch the target | Compares left and right proximity readings to turn toward the target |

**Control law:** `e = position - 2000`

- Stage 1: `dv = e/4 + 2*(e - e_prev)`
- Stage 3: `dv = e/8 + (e - e_prev)/2`

**Logging while moving:** a custom delay function keeps updating the odometry and serial log during timed movements, where a standard `delay()` would block them.

## Results (one recorded run)

- Moved through all six stages in about 36 s
- 707 logged samples, typically about 50 ms apart
- Peak speed of about 428 mm/s, during stage 1
- About 4.7 m travelled, estimated from the encoders

## Limitations

- Position comes from the encoders only, so odometry drift builds up during the run.
- Several maneuvers use tuned times and depend on battery level and floor friction.
- The log has a gap of about 1.8 s during stage 1.

Possible improvements: closed-loop turns using encoder feedback, and odometry correction at known landmarks.

## Use of AI tools

AI tools assisted in writing the code. The robot itself does not use AI: it runs PD control and rule-based logic.

## My role

The three of us worked together on all parts: the control code, parameter tuning on the robot, test runs, and analysis of the logged data.
