# Native policy runtime

The hardware policy path runs in a single C++ process. It reads the Nicla IMU over
serial and the Damiao and ODrive buses over SocketCAN. The policy thread takes the
latest sensor samples at each tick, assembles the observation, runs ONNX Runtime,
and sends a target to the CAN thread. The CAN thread sends new targets as soon as
they arrive and refreshes the last target between policy ticks. It also checks
feedback, joint limits, and the command watchdog independently of inference.
A separate C++ supervisor sends disable frames if the controller exits without
confirming disable.

The Python motor service handles drive calibration and homing. On `native_start`
it sends the live joint zeros, stops, gains, and IMU mount calibration to the C++
process through an inherited memory file. The native process checks for continuity
of ODrive encoder feedback across that handoff and arms from measured positions.
The Python services and ZeroMQ are outside the live policy path.

## Build and check

Use Linux with a C++20 compiler, CMake, Boost.JSON development headers and library,
and the CPU ONNX Runtime C++ SDK. On this x86-64 checkout the adjacent
`unitree_rl_mjlab` repo has the SDK.

```bash
cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release \
  -DONNXRUNTIME_ROOT="$PWD/../unitree_rl_mjlab/deploy/thirdparty/onnxruntime-linux-x64-1.22.0"
cmake --build native/build -j

MODEL=policies/dodo_velocity/2026-12-09_17-45-34/exported/policy.onnx
native/build/dodo_policy --policy "$MODEL" --check
python3 tools/native_replay.py run_1210_step.npz --policy "$MODEL"
```

The check and replay open no hardware. The replay compares observations, actions,
and joint targets against the Python recording. It feeds each frame the previous
recorded action so differences can be localized to that frame. Keep using
`tools/sim2sim.py` for closed-loop MuJoCo rehearsals.

## Gantry bring-up

Follow the repository's [bring-up procedure](../README.md#bring-up) and the existing
left-knee restriction in [hardware status](../README.md#status-2026-12-08). The native
runtime has passed offline replay and simulated I/O, and powered validation is pending.

Stop any running `motor_service.py` and `imu_service.py` before using this path.
Start the preparation service in the terminal where you will run the policy.

```bash
python3 motor_service.py --native-policy "$MODEL" --pose stand \
  --hold-until-enter --command 0 0 0 --steps 1500 --record native_stand.csv
```

In a second terminal, carry out the existing ODrive calibration and homing procedure
with the fleet disabled. After checking the homing results, issue
`python3 tools/dodo_ctl.py native_start` in place of `enable`. This replaces the
preparation process with C++, opens the IMU and CAN devices, and arms the fleet.
The native runner ramps to `stand` and holds it until Enter in the first terminal.
The default takeover with a named pose is 0.5 s. A completed run or Ctrl+C disables
the fleet. During a feedback or velocity e-stop, healthy joints enter damping
before disable. Use the first terminal or the physical e-stop after handoff, since
the Python ctl endpoint closes when C++ takes over. The host supervisor depends
on a working CAN connection. The saved ODrive configurations have their firmware
watchdogs disabled.

The runner also accepts `--schedule`, `--step-in-place`, `--startup-ramp`, `--hold`,
`--takeover`, and `--control-hz`. The timing defaults are the ONNX policy's step
period, 200 Hz CAN target refresh, and a 100 Hz IMU polling cap. `--imu-port`,
`--imu-baud`, `--imu-hz`, and `--drive-hz` override device settings.

## Timing

The terminal reports p50, p95, and max for the IMU request-to-receipt time, sensor
age at observation assembly, inference, policy wake-up lateness, and time from
target submission until all eight frames are enqueued to SocketCAN. CSV recordings
include per-joint encoder age, raw observations and actions, the command, and the
blended and clamped targets actually submitted. An absent enqueue timestamp means
the run did not confirm delivery of that batch to the kernel.

CAN age is measured from the kernel receive timestamp. The Nicla protocol provides
no sensor acquisition timestamp, and CAN enqueue time does not include physical
bus or actuator response. The recorded times measure the host path. Compare physical
delay against the existing measurements with the same motion and firmware.
