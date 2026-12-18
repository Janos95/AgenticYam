# AgenticYam

Apple silicon bring-up for a YAM V1 follower, linear DM4310 gripper, CANable 2.5 Candlelight (160 MHz), and a wrist ELP (32e4:9230). Run from this directory. Requires Xcode command line tools, Homebrew libusb, uv, and ffmpeg for replays.

```sh
uv sync --locked
make
uv run python -m agentic_yam sim
uv run python -m agentic_yam check
uv run python -m agentic_yam exposure 35
uv run python -m agentic_yam photo
uv run python -m agentic_yam bench --camera --seconds 10
uv run python -m pytest
```

- `check` and `bench` expect disabled drives. Their CAN send filter accepts only status requests and register reads. Angles are raw motor angles in rad. The I2RT configuration survey runs with repairs off. An ambiguous adapter selection fails unless a unique `--serial` is given before the command.
- The USB driver uses the device's clock for classic 1 Mbit/s CAN, a dedicated RX thread and a bounded echo queue. Keep the camera on a separate USB controller if possible. macOS scheduling has jitter. A seven-motor read benchmark does not demonstrate closed-loop performance.
- `exposure` reads the setting. `exposure 35` means 3.5 ms, tuned for a sunlit bench. `exposure auto` restores aperture priority. `photo` captures a 180°-corrected wrist image with no audio. Camera timestamps are host-clock presentation timestamps, not exact shutter times.
- `sim` uses I2RT's MuJoCo robot, without connecting hardware. Do not run the upstream real robot constructor as a diagnostic. It can repair registers, energize the arm and cycle the jaws.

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

MuJoCo contains the robot and gripper. The controller checks sampled paths for selected nonadjacent body clearances, speed, joint limits, workspace and a conservative hand/camera clearance above the table. It cannot detect collisions with objects, people or the payload. The fixed initial observation pose is shared by all trials. The measured tip, joints, tilt, roll and jaw position accompany each wrist observation. The operator chooses every task action.

`python3 act.py roll DEGREES` sets an absolute roll from −90° to +90° with the jaws open. The approach axis stays horizontal along base −X. The planner rotates the neutral tool frame about its local Z axis and solves IK at the same nominal fingertip midpoint. A positive quarter-turn takes the jaw axis from +Y to −Z. A turn spanning more than 90° goes through zero. The planner rejects modeled midpoint drift over 0.25 mm per roll segment and checks both open and closed fingertip geometry. This tolerance is for the planned path only.

The camera rolls with the wrist. At +90°, base +Y appears up and +Z appears left near the fingertips. At −90° those directions reverse. Both translation commands keep the roll and use base coordinates. Park retracts to the observation position at the current roll, unwinds there, then returns to the rest support. Check the entire sweep for obstacles, including the camera mount and USB lead, which have no scene collision model. The controller checks jaw opening but cannot tell if something is draped over the fingers.

Forward reach varies with height and lateral position. The bench boundary is X > −600 mm. Before motion, each sampled pose must fit the gravity compensation limits. For the shoulder, the planner reserves 4 N·m of the 13 N·m feedback limit for other control effort, leaving 9 N·m for modeled compensation. This margin comes from prior motion logs and does not predict contact forces. The live 10 N·m compensation and 13 N·m feedback limits remain in effect.

Start the panel with `.local/stop .local/panel` using an existing private panel directory. Run `uv run python -m agentic_yam.supervised agent` in a dedicated terminal. Never clear a stop flag to start motion. Terminal confirmation starts travel to the observation pose. Wait for AGENT INTERFACE READY. Use its fresh working directory for the ephemeral operator. Pass the contents of `plans/operator.txt` followed by `plans/goal.txt`. The first file documents the interface and the second states the objective. Each client action runs via `python3 act.py`. Images supplied to the model are private.

Manual STOP and a 100 second idle timeout both require operator action. After two healthy seconds, the panel can offer Resume and, with open jaws during the operating phase, Park. Confirm only after inspecting the scene. Console recovery is limited to a timing hold. Park returns via the observation pose with the jaws open. It has no object avoidance. Wait for the terminal to confirm all drives disabled.

Render an existing run offline with `uv run python tools/replay_arm.py captures/agent-YYYYMMDD-HHMMSS`. The recording preserves the time between samples, including frozen frames during a hold. It buffers up to 1,450 frames. Action snapshots and measurements are stored separately.

### Floating panel

The live ELP preview remains on while the panel runs. The last three commands are ordered left to right. A pending tile shows dots until the client receives its result. Hold a thumbnail for the wrist image, or hold with Option for the corresponding jaw crop. Thumbnails show the observations made available to the model. The panel cannot tell which image the model inspected. Its video preview is independent of the controller's timestamp checks. The stop is software only.
