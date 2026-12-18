# AgenticYam

Apple silicon bring-up for a YAM V1 follower, linear DM4310 gripper, CANable 2.5 Candlelight (160 MHz), and a wrist ELP (32e4:9230). Run from this directory. Requires Xcode command line tools, Homebrew libusb, uv, and ffmpeg for replays.

[Wrist camera and assembly guide](hardware/README.md) · [Printable camera mount (OBJ, mm)](hardware/elp-mount.obj)

```sh
uv sync --locked
make
uv run python -m agentic_yam sim
uv run python -m agentic_yam check
uv run python -m agentic_yam exposure
uv run python -m agentic_yam photo
uv run python -m agentic_yam bench --camera --seconds 10
uv run python -m pytest
```

- `check` and `bench` expect disabled drives. Their CAN send filter accepts only status requests and register reads. Angles are raw motor angles in rad. The I2RT configuration survey runs with repairs off. An ambiguous adapter selection fails unless a unique `--serial` is given before the command.
- The USB driver uses the device's clock for classic 1 Mbit/s CAN, a dedicated RX thread and a bounded echo queue. Keep the camera on a separate USB controller if possible. macOS scheduling has jitter. A seven-motor read benchmark does not demonstrate closed-loop performance.
- `exposure` reads the setting. `exposure 15` requests 1.5 ms. The firmware accepts `exposure auto` but did not correct dark frames in the bench test. `photo` captures a 180°-corrected wrist image with no audio. Camera timestamps are host-clock presentation timestamps, not exact shutter times.
- `sim` uses I2RT's MuJoCo robot, without connecting hardware. Do not run the upstream real robot constructor as a diagnostic. It can repair registers, energize the arm and cycle the jaws.

## Automatic wrist exposure

With the panel running, start this camera-only command in a separate terminal before the timing check. Keep it running across trials.

```sh
uv run python -m agentic_yam exposure track > .local/exposure.csv
```

The meter samples the fingertip region and a wider area about four times per second, without changing the full-resolution operator image. It waits for two consistent measurements before adjusting the hardware. The requested values span 0.2–6.2 ms and skip settings with inconsistent brightness on this ELP. The CSV records the camera timestamp, the two brightness percentiles and the previous and next UVC settings in 100 µs units. Exposure can still reach its limit in low light.

When started with a live panel the meter exits if its heartbeat disappears for three seconds. Otherwise it runs until interrupted. Ctrl-C in the meter terminal stops tracking and leaves the last exposure set. Only one process can change exposure through this CLI at a time.

## Supervised empty-gripper test (moves hardware)

The supported arm must be at rest, base secure, tips and cables clear. Keep everyone clear of the full pinch area and supervise at the power switch. The software cannot guarantee a disable command reaches a disconnected motor. Cut power if motion is unexpected or disable cannot be confirmed.

```sh
uv run python -m agentic_yam gripper-test
uv run python -m agentic_yam replay captures/YYYYMMDD-HHMMSS
```

The test requires a terminal confirmation. It enables only motor 7, ramps a damped opening command, disables and observes relaxation, then repeats for closing. The feedforward term is limited to 0.30 Nm. This is not a calibrated force limit. The test stops on a plateau, which can also mean obstruction. A 12 s stroke timeout, timing, feedback, camera freshness and travel checks abort on anomalies. No automatic retries of motion. `captures/` contains private, ignored frames, timestamps, motor samples and replays.

On 2026-12-17, two supervised empty strokes reached –3.990 rad open, +0.927 and +0.943 rad closed. These are measurements for this session only. Never reuse as absolute control targets after power cycling or servicing. The tips appeared together with a gap farther back. No object retention test is implied.

## References

- [I2RT YAM SDK](https://github.com/i2rt-robotics/i2rt/tree/efd1e43186abfc5a9659d8d50823dbc900198447) for the model, register checks and MIT codecs.
- [DaMiao status requests](https://damiao-motor.jia-xie.com/api/motor/).
- [MuJoCo Playground](https://github.com/google-deepmind/mujoco_playground/blob/ed49b250021e827ef1bb296e66df6b1e80b2794f/mujoco_playground/robots/yam/real/gs_usb_darwin.py) and [iPhUMI](https://github.com/nathaniellaurent/iphumi-depth-robot/blob/4a495c7ed41be288469b1ecc3a235c674bb4bd41/robot/bridge/mac_can.py) for prior macOS driver approaches.

## Supervised Cartesian operator

Real hardware, specific to the secured follower, rest support, wrist camera and bench. Inspect the complete workspace and return path before arming. Stay clear and supervise at the power switch. The floating STOP is a software hold that needs working feedback, power and communications. The arm can fall without power. Keep this setup supervised.

MuJoCo contains the robot and gripper. The controller checks sampled paths for selected nonadjacent body clearances, speed, joint limits, workspace and a conservative hand/camera clearance above the table. It cannot detect collisions with objects, people or the payload. The fixed initial observation pose is shared by all trials. The operator chooses every task action from wrist images and feedback, including the measured tip, roll, pitch, yaw, joints and jaw opening.

- `move X Y Z [ROLL PITCH YAW]` sets an absolute pose. `delta DX DY DZ [DROLL DPITCH DYAW]` adds to the measured position and Euler angles component by component. Supply either all three angles or none. Three-value translations preserve the commanded orientation.
- Positions use base millimetres and angles use degrees. Neutral is forward (−X) with jaws closing across Y. Positive yaw turns toward +Y, positive pitch points up, positive roll turns the jaw axis from +Y toward −Z at neutral. The rotation matrix is `Rz(-yaw) @ Ry(pitch) @ Rx(-roll) @ DOWN`. Within 0.1° of vertical, feedback and planning treat the hand as vertical. Roll carries the combined twist up to ±90° and yaw carries the rest. Yaw follows the short arc across ±180°. Feedback includes `roll_deg`, `pitch_deg`, `yaw_deg` and the legacy `tilt_deg` alias for pitch.
- `roll DEGREES` sets roll alone at the current nominal tip. Pose changes work with the hand open or closed. The wrist camera follows the tool. Check the entire sweep, including any payload, fingers, camera and USB lead. There is no scene collision model.
- The planner interpolates XYZ and angles, solves each pose from the preceding joint configuration, and subdivides turns with excessive midpoint error. The controller checks both closed and fully open fingertip geometry. Tilted moves also get an offline return-path check before motion. These checks do not predict contact with external objects.
- `park` plans the return before releasing anything. It opens the jaws in place, verifies opening, levels the hand while retracting to the initial observation position, resets roll there and returns to the support. Any load can drop at the starting location. STOP by itself does not request opening.

The base sits directly on the flat tabletop at Z = 0. Commands accept Y from −150 to 115 mm and Z from 7 to 476 mm, subject to pose and path checks. The planner requires 6 mm below the full finger envelope and 25 mm below the palm and camera. The corresponding live hold thresholds are 3 and 20 mm. These distances come from the arm model and joint feedback. They do not account for surface irregularities, mounting error, the USB cable or objects in the jaws. Segments with either endpoint below 60 mm use a slower approach. Recheck the table height if the mount changes.

Forward reach varies with height and lateral position. The bench boundary is X > −600 mm. Before motion, each sampled pose must fit the gravity compensation limits. For the shoulder, the planner reserves 4 N·m of the 13 N·m feedback limit for other control effort, leaving 9 N·m for modeled compensation. This margin comes from prior motion logs and does not predict contact forces. The live 10 N·m compensation and 13 N·m feedback limits remain in effect.

Start the panel with `.local/stop .local/panel` using an existing private panel directory. Run `uv run python -m agentic_yam.supervised agent` in a dedicated terminal. Never clear a stop flag to start motion. Terminal confirmation starts travel to the observation pose. Wait for AGENT INTERFACE READY. Use its fresh working directory for the ephemeral operator.

Set `WORKSPACE` to that directory and `TASK` to the user's task description for this run. From the repository root, assemble the prompt and pass it to the operator on standard input.

```sh
cat plans/operator.txt && printf '%s\n' "${TASK:?Set TASK for this run}" && cat "${WORKSPACE:?Set WORKSPACE}/initial.json"
```

Each `python3 act.py` invocation takes the current observation ID. Only one command can be pending or in progress. Commands from an older observation, before the last resume, or at least three seconds old are rejected. Inspect the returned image before choosing another action. Images supplied to the model are private.

Manual STOP and a 100 second idle timeout both require operator action. After two healthy seconds, the panel can offer Resume and, during the operating phase with settled jaws, Open & Park. Confirm only after inspecting the scene. Console recovery is limited to a timing hold. Park returns via the observation pose with the jaws open. It has no object avoidance. Wait for the terminal to confirm all drives disabled.

If a setpoint reply misses its deadline, the controller uses the remaining time in the 50 ms cycle to wait for that same reply. A late reply triggers a timing hold or restarts the hold recheck. Missing feedback still ends the run and triggers an attempt to disable the drives. A failed CAN reader cannot verify shutdown.

Render an existing run offline with `uv run python tools/replay_arm.py captures/agent-YYYYMMDD-HHMMSS`. The recording preserves the time between samples, including frozen frames during a hold. It buffers up to 1,450 frames. Action snapshots and measurements are stored separately.

### Floating panel

The live ELP preview remains on while the panel runs. The last three commands are ordered left to right. A pending tile shows dots until the client receives its result. Hold a thumbnail to see the wrist frame. The controller atomically replaces `current.jpg` with the original 1920×1080 JPEG before each reply. The operator uses one `view_image` call with `detail="original"` initially and after each action except park. A thumbnail shows the frame made available to the model. The live preview runs independently of the controller's timestamp checks. The stop is software only.
