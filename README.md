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

## Supervised cable pickup

This setup moves hardware. It assumes the specific secured follower, support, gripper, camera, loose cable, clear table and measured glass position on this bench. Inspect the scene and rest pose before arming. Stay clear at the power switch. The floating STOP is a software hold that needs working feedback, power and communications. The arm can fall without power. Never use it as an unattended or safety-rated system.

The Mac owns the motors. The operator gets a wrist image, measured tip position and jaw angle after each request. It sends one absolute position or relative displacement in millimetres at a time, with fixed orientation. The operator prompt in `plans/operator.txt` includes previous observations, suggested approach and transfer points. The legacy `pickup` mode uses the separate fixed plan in `plans/cable.json`. The agent mode checks its own paths in MuJoCo and enforces a small trial lift and vertical extraction before transfer. Cable retention and glass clearance still require visual review. A jaw angle alone can misclassify a grasp.

The supervised setup uses `.local/stop .local/panel` with an existing private panel directory, a copy of `tools/act.py` in `.local/live`, and `uv run python -m agentic_yam.supervised agent` in a dedicated terminal. Never clear a stop flag to start motion. After the operator confirms the scene, the controller moves to the initial viewing position. Only after it prints AGENT INTERFACE READY can a separate operator use the client. The December runs used an ephemeral Codex CLI worker in `.local/live`, with workspace-write sandbox, web search disabled, model gpt-6.3-astra, service tier fast and medium or low effort. The live frame and camera crop are private and are supplied to the model.

A manual STOP requires deliberate operator action. The panel exposes Resume and, when available, Park after a continuous two-second health check. Both take two clicks. Review the held image and the path before acting. Console recovery is limited to a timing hold. Park can move the arm and release a load. With no commands for 100 seconds during normal operation, the controller attempts to park. A park response acknowledges the request. Wait for the terminal to confirm all drives disabled.

Render an existing run offline with `uv run python tools/replay_arm.py captures/agent-YYYYMMDD-HHMMSS`. The recording preserves the time between samples, including frozen frames during a hold. It buffers up to 1,450 frames. Action snapshots and measurements are stored separately.
