# Rover motor driver and VYOMI dashboard

Two parts that work together:

- **Firmware for the Teensy 4.1** that drives the rover's four wheel motors. C++, built with PlatformIO.
- **`rover_control`**, a ROS 2 package for the computer side, in Python: the VYOMI telemetry dashboard for
  driving the rover, a small driving window, the USB serial bridge to the Teensy and a webcam publisher.

![Telemetry dashboard](docs/dashboard.png)

The picture was taken with the simulated Teensy (hence the port `/dev/pts/2`) and a synthetic test picture
in place of the webcam.

> **State on 5 December 2026: built and tested on a PC only.** The firmware compiles for the Teensy 4.1 and
> its logic passes its tests on the PC. It has never been loaded onto a Teensy and has never turned a
> motor. Read [Before you load the firmware](#before-you-load-the-firmware) and do
> [First run on the rover](#first-run-on-the-rover) step by step.

## What is in here

| Folder | Content |
| --- | --- |
| [firmware/teensy41/src](firmware/teensy41/src) | `drive_logic.h`: protocol, arming rules, drive maths, no Arduino code. `main.cpp`: pins, PWM, serial port |
| [firmware/teensy41/host_test](firmware/teensy41/host_test) | Tests of `drive_logic.h` on the PC, and a simulated Teensy to practise with |
| [ros2_ws/src/rover_control](ros2_ws/src/rover_control) | The ROS 2 package: dashboard, driving window, bridge, webcam publisher, launch file, tests |
| [ros2_ws/src/rover_control/config/drive.yaml](ros2_ws/src/rover_control/config/drive.yaml) | Top speed, track and acceleration limits of the rover. The firmware carries the same numbers |
| [docs](docs) | The pictures of this page |

How the parts talk to each other:

```
operator's computer                 computer with the Teensy plugged in          rover
dashboard  -- /cmd_vel, /teensy/arm -->  teensy_bridge  -- USB serial -->  Teensy 4.1 --> 4 x BTS7960 --> motors
dashboard  <------- /teensy/status ----  teensy_bridge  <- status, 10 per second -- Teensy 4.1
dashboard  <-- /webcam/image_raw/compressed --  webcam_stream  <-- webcam
```

## Requirements

- Ubuntu 22.04 with ROS 2 Humble, on both computers.
- `sudo apt install python3-pyqt5 python3-opencv python3-numpy python3-yaml`
- For the firmware: PlatformIO (the VS Code extension or PlatformIO Core). For its tests on the PC: `g++`.
- The user that runs the bridge must be in the `dialout` group to open the serial port.

## Build the computer side

```bash
git clone https://github.com/adityabisht26/Rover_Motor_Driver.git ~/Rover_Motor_Driver
cd ~/Rover_Motor_Driver/ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
```

Every command below is one complete line, so it works in a new terminal as it is.

## Try it without the rover

This needs no Teensy and no rover. Run the firmware's tests; that also builds a simulated Teensy:

```bash
~/Rover_Motor_Driver/firmware/teensy41/host_test/run_tests.sh
```

Expected last lines: `83 checks, 0 failed` and `built host_test/sim_teensy`. Then, in three terminals:

```bash
~/Rover_Motor_Driver/firmware/teensy41/host_test/sim_teensy -v
source /opt/ros/humble/setup.bash && source ~/Rover_Motor_Driver/ros2_ws/install/setup.bash && ros2 run rover_control teensy_bridge --ros-args -p port:=/dev/pts/7
source /opt/ros/humble/setup.bash && source ~/Rover_Motor_Driver/ros2_ws/install/setup.bash && ros2 run rover_control dashboard
```

The first command prints the port to use in the second (`/dev/pts/7` is an example). With `-v` the
simulated Teensy prints what it would put on the driver boards. Click the dashboard, press `R` to arm and
hold `W`.

## Firmware

It receives drive commands over USB serial, mixes them into left and right motor speeds and drives four
BTS7960 (IBT-2) H-bridge boards with 20 kHz PWM. The motors have no encoders, so control is open loop:
PWM duty = share of full speed.

### Before you load the firmware

Loading this firmware **replaces the program that is on the Teensy**. If the Teensy runs another motor
program today, for example one that takes its commands over Ethernet, everything that talks to that
program stops working until it is loaded again. This firmware speaks over USB serial only, with the
protocol below; it has no Ethernet. Keep the `.hex` file or the sketch of the old program at hand before
you start.

### Wiring

One BTS7960 board per motor. `RPWM` turns the motor one way, `LPWM` the other; the board drives the motor
only while `R_EN` and `L_EN` are both high.

| Motor | RPWM | LPWM | R_EN | L_EN |
| --- | --- | --- | --- | --- |
| Front left (L1) | 3 | 1 | 2 | 0 |
| Rear left (L2) | 25 | 29 | 24 | 28 |
| Front right (R1) | 19 | 23 | 18 | 22 |
| Rear right (R2) | 37 | 14 | 13 | 15 |

- Teensy pins are 3.3 V and **not 5 V tolerant**. Check that the boards respond to 3.3 V logic.
- Connect the ground of every board to a Teensy GND pin.
- The firmware holds the enable pins low from its first line until it is armed and commanded. Before it
  runs (power-up, loading new firmware) the pins float. If a board does not pull its enable inputs down by
  itself, fit 10 kΩ pull-downs so that the motors stay off during that time.
- Pin 13 is also the on-board LED. It lights while the boards are enabled.
- Put an emergency-stop switch in the motor supply. The firmware's safety functions do not replace it.

### Build and load

```bash
cd ~/Rover_Motor_Driver/firmware/teensy41 && pio run
cd ~/Rover_Motor_Driver/firmware/teensy41 && pio run -t upload
cd ~/Rover_Motor_Driver/firmware/teensy41 && pio device monitor
```

The first line only builds (`.pio/build/teensy41/firmware.hex`), the second builds and loads, the third
lets you talk to the Teensy by hand: type `?` and Enter. If `pio` is not found, it is at
`~/.platformio/penv/bin/pio`. For loading, Linux needs the udev rules from
<https://www.pjrc.com/teensy/00-teensy.rules> in `/etc/udev/rules.d/` (re-plug the board afterwards). If
the loader waits, press the button on the Teensy. **Do the first load with the motor supply switched off.**

### Serial protocol

ASCII lines ending in a newline, 115200 baud. This is firmware version 2.1.

| Direction | Line | Meaning |
| --- | --- | --- |
| PC to Teensy | `A 1` / `A 0` | arm / disarm. Disarmed is the state after power-up. Disarming cuts the motors at once |
| PC to Teensy | `V <m/s> <rad/s>` | drive: linear and angular velocity. Obeyed only while armed |
| PC to Teensy | `M <left> <right>` | motor command per side, -1 to 1 of full speed. Obeyed only while armed |
| PC to Teensy | `S` | stop: ramps down, stays armed |
| PC to Teensy | `H <number>` | heartbeat of the PC. Answered at once with `P <number>` |
| PC to Teensy | `?` | report settings |
| Teensy to PC | `T <state> <v> <w> <left %> <right %> <uptime ms> <last H number> <target left %> <target right %> <command age ms>` | status and heartbeat, 10 per second, always |
| Teensy to PC | `P <number>` | the answer to `H <number>`. The bridge times the round trip with it |
| Teensy to PC | `I key=value ...` | settings, starting with `fw=2.1` |
| Teensy to PC | `E <text>` | line not understood, or a refused request |

The fields of the `T` line:

| Field | Meaning |
| --- | --- |
| state | `DISARMED`, `ARMED` (ready, no drive command arriving) or `RUN` (armed and commanded) |
| v, w | what is being driven now, after the ramps (m/s, rad/s). Commanded, not measured |
| left %, right % | PWM on each side now |
| uptime ms | time since the Teensy started |
| last H number | number of the PC's last heartbeat |
| target left %, target right % | the PWM the last command asks of each side. The output reaches it when the ramps have caught up |
| command age ms | time since the last valid `V` or `M` line arrived; -1 before the first one, at most 99999 |

### Safety behaviour

- **Disarmed after power-up or a reset.** No line except `A 1` can make a motor turn.
- **Arming is refused while a drive command other than zero is arriving**, so a held key or a stuck
  joystick cannot start the rover the moment it is armed. The answer is `E arm refused: ...`.
- **Disarming (`A 0`) is immediate:** PWM off and boards off without a ramp. The motors turn freely then.
- **No valid drive command for 0.5 s** while armed: the motors ramp to zero, then the boards are switched
  off. The rover stays armed.
- **Nothing at all from the PC for 2 s:** disarmed. After a pulled cable or a crashed PC it takes a new
  `A 1` to drive again.
- The boards are enabled only while commands arrive or the rover is still slowing down. A PC that keeps
  sending `V 0 0` while armed holds the boards on with zero PWM, which brakes the motors. The dashboard
  does that while it is armed, so the state then reads `RUN` even when no key is held.
- Every speed change is ramped (1 m/s² up, 2 m/s² down). The two PWM inputs of a board are never driven
  together: a reversal passes through zero.
- A timer interrupt watches the control loop. If the loop stops coming round for 250 ms, the interrupt
  switches PWM and boards off, and the firmware comes back disarmed with `E control loop stalled`. This is
  not a hardware watchdog: a crash of the whole processor is not covered. That is one more reason for the
  emergency-stop switch.

### Tuning constants

At the top of `src/drive_logic.h`: `TRACK_EFFECTIVE`, the acceleration limits, `MIN_DUTY` (dead band),
`MAX_DUTY` (speed cap for first tests), `LEFT_TRIM` / `RIGHT_TRIM` (straight-line correction) and the
time-outs. In `src/main.cpp`: the pin numbers and the `reversed` flag of each motor. All four `reversed`
flags start as `false`, because which way each motor is wired is not known; step 2 of
[First run on the rover](#first-run-on-the-rover) settles it.

Top speed and track are also in `drive.yaml` for the computer side. Change both places together; the
bridge warns at start-up when they differ.

## Running on the rover

On the computer the Teensy is plugged into:

```bash
source /opt/ros/humble/setup.bash && source ~/Rover_Motor_Driver/ros2_ws/install/setup.bash && ros2 launch rover_control hardware.launch.py port:=/dev/ttyACM0 webcam:=true
```

That starts the bridge and the webcam publisher (`webcam:=false` leaves the camera out;
`webcam_device:=/dev/video2` names a camera instead of taking the first one that is not a RealSense). On
the operator's computer, on the same network and with the same `ROS_DOMAIN_ID`:

```bash
source /opt/ros/humble/setup.bash && source ~/Rover_Motor_Driver/ros2_ws/install/setup.bash && ros2 run rover_control dashboard
```

For the first drives add `--ros-args -p speed:=0.3` to that line: the dashboard then starts at 30 % of the
top speed. `Q` and `E` change the level afterwards and Shift gives full speed, so the cap that cannot be
overridden from the keyboard is `MAX_DUTY` in the firmware.

What the bridge does: it sends the latest `/cmd_vel` to the Teensy 20 times a second and stops sending
when `/cmd_vel` goes quiet, which makes the Teensy stop the motors. It passes arm and disarm requests from
`/teensy/arm` on, sends a heartbeat five times a second and times the answer, and disarms the Teensy when
it is closed. The Teensy's lines appear on `/teensy/status`, together with the bridge's own line about the
link: `B <OK | DEAF | SILENT | CLOSED> <heartbeats per second> <round trip ms> <port>`.

## The dashboard

| On the screen | What it is | Where it comes from |
| --- | --- | --- |
| Port, `CONNECTED` | serial port of the Teensy and the state of the link: `CONNECTED`, `ONE-WAY LINK` (the Teensy talks but does not hear the PC), `NO HEARTBEAT`, `NOT CONNECTED` (port closed), `LINK LOST` (it was there and is gone), `NO BRIDGE` | bridge |
| `UPDATED ... AGO` | age of the Teensy's last status line; amber after one second | Teensy |
| `HEARTBEAT 1.2 ms · 10/s` | round trip PC to Teensy and back, and status lines per second. The lamp flashes with each one; the trace shows the round trip over the last 20 s | bridge, Teensy |
| L1, L2, R1, R2 | PWM on each wheel motor now, its direction, and the target the last command asks for. The two motors of a side get the same output | Teensy |
| `DRIVE OUTPUT` | the speed and yaw rate the Teensy is driving at, after its ramps, and its state. Commanded, not measured: the motors have no encoders | Teensy |
| `COMMAND` | the keys that are down and what they ask for | dashboard |
| `MOTOR SAFETY` | `ARMED` or `DISARMED`, as the Teensy reports it | Teensy |
| `SPEED LEVEL` | top speed in five levels of 20 % | dashboard |
| `UPTIME` | time since the Teensy started. It jumps back to zero if the Teensy resets | Teensy |
| `LAST MOTOR CMD` | time since a drive command last reached the Teensy; amber above 0.5 s while armed | Teensy |
| `KEYBOARD ACTIVE` | time since a key was last pressed or released | dashboard |
| Camera | the topic `video_topic`, with size and frame rate. A picture older than one second is covered and marked `SIGNAL LOST` | webcam publisher |

Without telemetry the read-outs show `---` and `NO DATA`. Nothing is filled in from the last value.

| Key | Action |
| --- | --- |
| `W` `A` `S` `D` or arrows | **hold** to drive and steer; let go to roll to a stop |
| `R` | arm; when armed, disarm. Refused while a drive key is held |
| Space | disarm: the Teensy cuts the motors at once |
| `Q` / `E`, `1` to `5` | speed level down / up, or directly |
| Shift | full speed while held, whatever the level |
| `F` | camera picture on / off. Off, the dashboard stops receiving pictures, which frees the radio link, and shows the telemetry across the whole window |
| `F11` | full screen |
| `X` or Esc | stop, disarm and quit |

When another window takes the keyboard, every key counts as released. If the bridge or the link fails
while driving, the dashboard disarms by itself; the Teensy stops the motors on its own after 0.5 s without
commands and disarms after 2 s of silence.

Parameters (`--ros-args -p name:=value`): `title` (the name top left, default `VYOMI`), `camera` (`false`
starts without the picture), `video_topic` (default `/webcam/image_raw/compressed`), `speed` (share of the
top speed, default 1.0), and the driving feel: `curve`, `accel`, `coast`, `brake`.

### Its files

In [ros2_ws/src/rover_control/rover_control/dashboard](ros2_ws/src/rover_control/rover_control/dashboard):

| File | Content |
| --- | --- |
| `model.py` | everything that is shown, as plain words and numbers read from the teleop node. No Qt, no ROS |
| `smooth.py` | numbers that glide to their target, so that ten status lines a second become 60 smooth pictures |
| `theme.py` | all colours and type sizes |
| `canvas.py` | the drawing strokes the panels share: text, badge, bar, rule |
| `panels/` | one file per panel: `header`, `motors`, `command`, `footer`, `camera` |
| `window.py` | the window, the keys, and `LAYOUT`: which panel goes where, with and without the camera |

To add a panel, write a class with `paint(canvas, rect, telemetry)` in `panels/` and give it a line in
`LAYOUT`. Driving, arming and the link belong to the teleop node (`teleop_key.py`), so the dashboard and
the small window behave the same.

### The small driving window

![Small driving window](docs/teleop_window.png)

```bash
source /opt/ros/humble/setup.bash && source ~/Rover_Motor_Driver/ros2_ws/install/setup.bash && ros2 run rover_control teleop_key
```

Arrow keys drive, `R` arms, Space disarms. It uses the same arming and the same link as the dashboard.
Without a display or without `python3-pyqt5` it reads the keys in the terminal instead
(`--ros-args -p ui:=terminal` asks for that).

## First run on the rover

Do steps 1 to 3 with the wheels off the ground, `MAX_DUTY = 0.3` in `src/drive_logic.h` and
`hardware.launch.py` running. For the steps that publish `/cmd_vel` by hand, close the dashboard (it
publishes on the same topic) and arm first, because arming is refused while a drive command arrives:

```bash
source /opt/ros/humble/setup.bash && ros2 topic pub --once /teensy/arm std_msgs/msg/Bool "{data: true}"
source /opt/ros/humble/setup.bash && ros2 topic pub --once /teensy/arm std_msgs/msg/Bool "{data: false}"
```

1. **Outputs, motor supply off.** Check with a multimeter or oscilloscope that all eight PWM pins are low
   at rest, that the eight enable pins are low while disarmed and high only while armed and a command is
   sent, and that a forward command raises only the four `RPWM` pins. Pins 14 and 19 are driven by another
   kind of timer than the other six PWM pins, so look at those two in particular.
2. **Directions.** Arm, then run
   `source /opt/ros/humble/setup.bash && ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"`.
   All four wheels must roll forward. Flip the `reversed` flag in `MOTORS` (`src/main.cpp`) for any that
   does not, then build and load again.
3. **Sides.** Publish `"{angular: {z: 0.3}}"` the same way: the left wheels must roll backward and the
   right ones forward.
4. **Dead band.** On the ground, find the smallest speed at which the rover starts to roll and set
   `MIN_DUTY` to that PWM share (the dashboard shows the percentage).
5. **Straight line.** Drive 5 m at full speed. If the rover curves, lower the trim of the faster side.
   Time the run to check the 0.82 m/s top speed.
6. **Spin test.** From standstill, hold `A` at 100 % for several full turns and time them. Then
   `track_effective = 2 x 0.817 / measured yaw rate`. Put it in `drive.yaml` (with
   `max_angular = 2 x max_linear / track_effective`) and in `TRACK_EFFECTIVE` in `src/drive_logic.h`,
   then build and load the firmware again. Repeat on each kind of ground you care about.

Turning on the spot is the hardest thing a skid-steer rover does: on ground with good grip the wheels may
slow down and draw high current. Prefer curves to pivots there and check the current limit of the drivers.

## What has been tested

On a laptop, 5 December 2026, with the files of this repository built by themselves.

- The firmware builds for the Teensy 4.1 with PlatformIO Core 6.2.0 (`pio run`): about 52 kB of code.
- `run_tests.sh`: 83 checks pass, compiled with the address and undefined-behaviour sanitisers. They cover
  mixing, turn priority, ramps, the dead band, arming and its refusal, both time-outs, immediate disarm,
  bad lines, the heartbeat and its answer, target and command age, a wrapping clock and buffer limits.
- `rover_control`: 71 unit tests pass:
  `source /opt/ros/humble/setup.bash && source ~/Rover_Motor_Driver/ros2_ws/install/setup.bash && cd ~/Rover_Motor_Driver/ros2_ws/src/rover_control && python3 -m pytest test`
- The dashboard, drawn off-screen and driven by a test program through its own key handlers, with
  `hardware.launch.py` connected to the simulated Teensy and a synthetic camera picture: 18 of 18 checks.
  Link `CONNECTED`, 10 status lines per second, round trip 0.3 ms (a pseudo terminal; real USB will be
  slower). `W` held while disarmed drives nothing. `R` with `W` held does not arm. Armed, output and
  target rise together to 100 % and 0.817 m/s. Space with a key held disarms at once. `F` stops and
  restarts the pictures. With the bridge killed while driving, the dashboard shows `LINK LOST` and is
  disarmed. 62 pictures per second were drawn.

**Not tested:** anything on a real Teensy, motor driver or rover. The pins, the PWM and the loop guard
have not run on hardware; only the logic has, on the PC. The round trip of the heartbeat has been measured
only over a pseudo terminal. The dashboard has not been used by hand on a real screen, and the video has
not been tried over a radio link.

## Troubleshooting

- **"cannot open /dev/ttyACM0".** Your user is not in the `dialout` group (`sudo usermod -aG dialout $USER`,
  then log in again), or another program has the port open, for example `pio device monitor`. The bridge
  takes the port for itself.
- **The dashboard shows `NO HEARTBEAT` although the cable is in.** The board is running another program,
  or another version of this firmware; the bridge's log says which version it found. Build and load
  `firmware/teensy41`.
- **`ONE-WAY LINK`.** The Teensy's status lines arrive, its answers to the PC's heartbeat do not. Check
  the cable and whether another program writes to the port.
- **`R` does not arm.** The dashboard says why beside `MOTOR SAFETY`: a drive key is still held, or the
  Teensy does not answer. Let go of every drive key and press `R` again.
- **`SIGNAL LOST` or no picture in the camera panel.** Nothing is publishing the topic. Start
  `hardware.launch.py` with `webcam:=true` and check
  `source /opt/ros/humble/setup.bash && ros2 topic hz /webcam/image_raw/compressed`. Both computers need
  the same `ROS_DOMAIN_ID`.
- **The webcam gives half the frame rate asked for.** Many webcams lengthen the exposure in dim light.
  More light helps.
- **The dashboard does not open.** It needs a display and `python3-pyqt5`.
