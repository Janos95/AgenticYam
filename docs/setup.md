# AgenticYam setup and operation

Apple silicon bring-up for a YAM V1 follower, linear DM4310 gripper, CANable 2.5 Candlelight (160 MHz), and a wrist ELP (32e4:9230). Run all commands from the repository root. Requires Xcode command line tools, Homebrew libusb, uv, and ffmpeg for replays.

[Wrist camera and assembly guide](../hardware/README.md) · [Printable camera mount (OBJ, mm)](../hardware/elp-mount.obj)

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
- Positions use base millimetres and angles use degrees. Neutral is forward (−X) with jaws closing across Y. Positive yaw turns toward +Y, positive pitch points up, positive roll turns the jaw axis from +Y toward −Z at neutral. The rotation matrix is `Rz(-yaw) @ Ry(pitch) @ Rx(-roll) @ DOWN`. Within 0.1° of vertical, feedback and planning treat the hand as vertical. Roll carries the combined twist up to ±90° and yaw carries the rest. Yaw follows the short arc across ±180°. Operator feedback uses `roll_deg`, `pitch_deg`, `yaw_deg` and `q_deg` for J1 through J6. The initial observation includes `joint_limits_deg` from the loaded model. Raw encoder logs remain in radians.
- `roll DEGREES` sets roll alone at the current nominal tip. Pose changes work with the hand open or closed. The wrist camera follows the tool. Check the entire sweep, including any payload, fingers, camera and USB lead. There is no scene collision model.
- The planner interpolates XYZ and angles, solves each pose from the preceding joint configuration, and subdivides turns with excessive midpoint error. A cubic spline passes through the solved joint positions with a smooth speed ramp at each end of the command. The servo and path checker use the same curve. The checker samples at least 100 times per second of planned motion with both closed and fully open fingertip geometry. The controller holds for 0.5 seconds after the command before reporting the wrist view. The gripper timing is unchanged. Tilted moves also get an offline return-path check before motion. These checks do not predict contact with external objects.
- `park` plans the return before releasing anything. It opens the jaws in place, verifies opening, levels the hand while retracting to the initial observation position, resets roll there and returns to the support. Any load can drop at the starting location. STOP by itself does not request opening.

The base sits directly on the flat tabletop at Z = 0. Commands accept Y from −150 to 115 mm and Z from 7 to 476 mm, subject to pose and path checks. The planner requires 6 mm below the full finger envelope and 25 mm below the palm and camera. The corresponding live hold thresholds are 3 and 20 mm. These distances come from the arm model and joint feedback. They do not account for surface irregularities, mounting error, the USB cable or objects in the jaws. Below 60 mm the Cartesian limits are 9 mm/s and 0.12 rad/s. Above that height they are 32 mm/s and 0.235 rad/s. The planner checks both endpoints of each sample interval and its neighbors and chooses one duration that meets all local limits. The speed ramp stays smooth across the threshold. Recheck the table height if the mount changes.

Forward reach varies with height and lateral position. The bench boundary is X > −600 mm. Before motion, each sampled pose must fit the gravity compensation limits. For the shoulder, the planner reserves 4 N·m of the 13 N·m feedback limit for other control effort, leaving 9 N·m for modeled compensation. This margin comes from prior motion logs and does not predict contact forces. The live 10 N·m compensation and 13 N·m feedback limits remain in effect.

Start the panel with `.local/stop .local/panel` using an existing private panel directory. Never clear a stop flag to start motion. To launch the operator automatically after the first observation, set `TASK` to the goal and run the following from the repository root in a dedicated terminal.

```sh
uv run python -m agentic_yam.supervised agent --task "${TASK:?Set TASK for this run}"
```

Check the displayed task before confirming at the terminal. Confirmation starts arm motion. The supervisor publishes the first wrist frame and measurements before signaling a background thread to start the operator once. The operator log and answer are in the run's capture directory as `astra.log` and `astra.txt`.

For manual launch, omit `--task`, wait for AGENT INTERFACE READY, and set `WORKSPACE` to the printed directory. In a second terminal run `tools/operator.sh "$WORKSPACE" "$TASK"`. Use only one operator per session.

The launcher uses an ephemeral Codex CLI session with read-only shell access and a session-local MCP server. Only its `yam.step` tool gets automatic permission from the launcher. No global MCP settings are changed. The default is Astra 6.3 at medium effort on the priority tier. Set `YAM_MODEL` to override the model.

The first `step(action="view", n=0)` reads the latest observation without requesting motion. Subsequent calls pass one action string and the last returned number `n`. The tool returns measurements and the original wrist JPEG together. Only one command may be pending or in progress. The supervisor rejects requests from an older observation, before the last resume, or at least three seconds old. A park reply acknowledges the request before retraction. Confirm the final drive status in the supervisor.

Each run saves `mcp.jsonl` with monotonic timestamps in seconds. Subtract an observation’s `t` from the next command’s `t` with the same `n` to measure the gap between steps. This includes transport, image processing and model time. Commands that fail before returning an observation have only a command entry.

A rejected plan returns the failed check, including whether the return path failed. An IK error can include an estimated out-of-range joint angle at an intermediate point. This estimate is diagnostic only. A rejected command never uses the estimate as a target.

Manual STOP and a 100 second idle timeout both require operator action. After two healthy seconds, the panel can offer Resume and, during the operating phase with settled jaws, Open & Park. Confirm only after inspecting the scene. Console recovery is limited to a timing hold. Park returns via the observation pose with the jaws open. It has no object avoidance. Wait for the terminal to confirm all drives disabled.

If a setpoint reply misses its deadline, the controller uses the remaining time in the 50 ms cycle to wait for that same reply. A late reply triggers a timing hold or restarts the hold recheck. Missing feedback still ends the run and triggers an attempt to disable the drives. A failed CAN reader cannot verify shutdown.

Render an existing run offline with `uv run python tools/replay_arm.py captures/agent-YYYYMMDD-HHMMSS`. The recording preserves the time between samples, including frozen frames during a hold. It buffers up to 1,450 frames. Action snapshots and measurements are stored separately.

### Floating panel

The live ELP preview remains on while the panel runs. The last three commands are ordered left to right. A pending tile shows dots until the client receives its result. Hold a thumbnail to see the wrist frame. Each reply has its own 1920×1080 JPEG. The panel and the model receive the same frame. The live preview runs independently of the controller's timestamp checks. The stop is software only.
