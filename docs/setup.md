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
uv run python -m pytest
```

- `check` expects disabled drives. Its CAN send filter accepts only status requests and register reads. Angles are raw motor angles in rad. The I2RT configuration survey runs with repairs off. An ambiguous adapter selection fails unless a unique `--serial` is given before the command.
- The USB driver uses the device's clock for classic 1 Mbit/s CAN, a dedicated RX thread and a bounded echo queue. Keep the camera on a separate USB controller if possible. macOS scheduling has jitter.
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
```

The test requires a terminal confirmation. It enables only motor 7, ramps a damped opening command, disables and observes relaxation, then repeats for closing. The feedforward term is limited to 0.30 Nm. This is not a calibrated force limit. The test stops on a plateau, which can also mean obstruction. A 12 s stroke timeout, timing, feedback, camera freshness and travel checks abort on anomalies. No automatic retries of motion. `captures/` contains private, ignored frames, timestamps, motor samples and arm replays.

On 2026-12-17, two supervised empty strokes reached –3.990 rad open, +0.927 and +0.943 rad closed. These are measurements for this session only. Never reuse as absolute control targets after power cycling or servicing. The tips appeared together with a gap farther back. No object retention test is implied.

## References

- [I2RT YAM SDK](https://github.com/i2rt-robotics/i2rt/tree/efd1e43186abfc5a9659d8d50823dbc900198447) for the model, register checks and MIT codecs.
- [DaMiao status requests](https://damiao-motor.jia-xie.com/api/motor/).
- [MuJoCo Playground](https://github.com/google-deepmind/mujoco_playground/blob/ed49b250021e827ef1bb296e66df6b1e80b2794f/mujoco_playground/robots/yam/real/gs_usb_darwin.py) and [iPhUMI](https://github.com/nathaniellaurent/iphumi-depth-robot/blob/4a495c7ed41be288469b1ecc3a235c674bb4bd41/robot/bridge/mac_can.py) for prior macOS driver approaches.

## Running a model

A session has three parts: **rest**, **start pose**, then the model. Rest is the folded pose the arm is in when the session begins, whatever its base and wrist angles, as long as it sits on its own stops. The arm lifts, turns to face forward (+X), extends to the start pose at (345, 0, 247) mm, opens the jaws and hands over to the model. It returns to the same rest pose at the end.

```sh
.local/stop .local/panel     # once, keep it running
uv run python -m agentic_yam agent --model claude-opus-5-6 --task "your goal"
```

`claude-*` models run in Claude Code, all others in the Codex CLI. The default is `gpt-6.3-astra`, or `YAM_MODEL` if set.

| Panel button | Effect |
|---|---|
| **STOP** | Holds the arm where it is. |
| **Resume** | Continues after a stop, once the arm has been still for two seconds. The model's pending call waits. Without a session it reads **Clear stop**. Not offered after an error. |
| **Back to home** | Stops, opens the jaws in place, returns to rest and ends the session. Anything held drops where it is. Offered after every stop while the motors respond. |

### Teleoperation

This runs I2RT's own arm driver, gravity compensation and gains over the Mac's CANables. Open the panel first, except for the leader alone.

```sh
uv run python -m agentic_yam teleop LEADER_SERIAL --leader-only
uv run python -m agentic_yam --serial ARM_SERIAL teleop LEADER_SERIAL
```

The first command only makes the leader float. Both arms start folded.

| Handle | Effect |
|---|---|
| White | Switch the motors on. Again: the arm goes to rest and switches off, then the leader's support fades out |
| Yellow | Copy: the arm moves to the leader's pose at 0.4 rad/s, then follows at up to 1 rad/s. Again: stop where it is |
| Yellow for 1 s | Back to rest. The leader keeps floating |
| Trigger | Close the jaws |

Hold the leader when tapping white. The program then waits for the next tap. Ctrl-C quits, after going to rest if the motors are on.

There are no table, reach or self-collision checks here: the arm goes where the leader goes, and home in a straight joint-space line. Against an obstacle it pushes with limited force and keeps following. It holds still on **STOP** or if the leader's signal is lost. Clear the stop, then tap yellow to follow or white to go to rest. The panel's Back to home is not used. Joints, commands and torques are saved to `captures/teleop-*/teleop.csv`. The camera is not used.

With two adapters connected, every other command needs `--serial`.

## Limits and conventions

Real hardware, specific to the secured follower, rest support, wrist camera and bench. Inspect the complete workspace and return path before arming. Stay clear and supervise at the power switch. The floating STOP is a software hold that needs working feedback, power and communications. The arm can fall without power. Keep this setup supervised.

The limits are those of I2RT's own driver: joint ranges, gripper range, its 25 N·m check on the computed arm weight, and the motors' own faults. Nothing checks for collisions with the table, objects, people or the arm itself. A target may lead the arm by a fixed angle per joint (`LEASH` in `cell.py`), which caps the push at about 12 N·m on joints 1 to 3 and 5 N·m on the wrist. A blocked arm keeps leaning on the obstacle at that force. The operator chooses every task action from wrist images and feedback, including the measured tip, roll, pitch, yaw, joints and jaw opening.

- `move X Y Z [ROLL PITCH YAW]` sets an absolute pose. `delta DX DY DZ [DROLL DPITCH DYAW]` adds to the measured position and Euler angles component by component. Supply either all three angles or none. Three-value translations preserve the commanded orientation.
- Positions use base millimetres and angles use degrees. Neutral is forward (+X) with jaws closing across Y. Positive yaw turns toward +Y, positive pitch points up, positive roll turns clockwise looking along the approach. The rotation matrix is `Rz(yaw) @ Ry(-pitch) @ Rx(roll) @ LEVEL`. Within 0.1° of vertical, feedback and planning treat the hand as vertical. Roll carries the combined twist up to ±90° and yaw carries the rest. Yaw follows the short arc across ±180°. Operator feedback uses `roll_deg`, `pitch_deg`, `yaw_deg` and `q_deg` for J1 through J6. The initial observation includes `joint_limits_deg` from the loaded model. Raw encoder logs remain in radians.
- `roll DEGREES` sets roll alone at the current nominal tip. Pose changes work with the hand open or closed. The wrist camera follows the tool. Check the entire sweep, including any payload, fingers, camera and USB lead. There is no scene collision model.
- The planner interpolates XYZ and angles, solves each pose from the preceding joint configuration, and subdivides turns with excessive midpoint error. A cubic spline passes through the solved joint positions with a smooth speed ramp at each end of the command. The controller holds for 0.5 seconds after the command before reporting the wrist view. The gripper timing is unchanged.
- `home` opens the jaws in place, levels the hand while retracting to the initial observation position, resets roll there and returns to rest. If that has no solution it goes straight to the lifted pose in joint space. Any load can drop at the starting location. STOP by itself does not open the jaws.

The base sits directly on the flat tabletop at Z = 0. Moves run at up to 32 mm/s and 0.235 rad/s. This is a pace (`TIP_PACE`, `JOINT_PACE` in `path.py`), not a limit of the arm.

Motor temperatures are shown on the panel and saved in `feedback.csv`, with nothing acting on them. The motors have their own overheating fault. A motor that trips goes limp and the arm can fall, so send it home if the temperature keeps climbing.

Never clear a stop flag to start motion.

Check the displayed task before confirming at the terminal. Confirmation starts arm motion. The supervisor publishes the first wrist frame and measurements before signaling a background thread to start the operator once. The operator log and answer are in the run's capture directory as `model.log` and `model.txt`.

For manual launch, omit `--task`, wait for AGENT INTERFACE READY, and set `WORKSPACE` to the printed directory. In a second terminal run `tools/operator.sh "$WORKSPACE" "$TASK" [MODEL]`. Use only one operator per session.

The launcher starts one ephemeral session at medium effort with a session-local MCP server. Only its `yam.step` tool is approved. Claude gets no other tools, Codex a read-only shell. No global MCP settings are changed.

A model has 15 minutes from its first image, not counting pauses (`--minutes` changes this). Then the arm goes home. `ended.txt` in the recording says why each run ended.

Add `--phone iPhone16,1` (the phone's model ID, listed by `system_profiler SPCameraDataType`) to give the model a second view from an iPhone. Lock it and place it still, to the right of the arm. Each reply then also carries an image taken after the arm settled, saved as `scene-NNN.jpg`. If the phone drops out, the run continues with the wrist camera and the reply says so.

The first `step(action="view", n=0)` reads the latest observation without requesting motion. Subsequent calls pass one action string and the last returned number `n`. The tool returns measurements and the original wrist JPEG together. Only one command may be pending or in progress. The supervisor rejects requests from an older observation, before the last resume, or at least three seconds old. A home reply acknowledges the request before retraction. Confirm the final drive status in the supervisor.

Each run saves `mcp.jsonl` with monotonic timestamps in seconds. Subtract an observation’s `t` from the next command’s `t` with the same `n` to measure the gap between steps. This includes transport, image processing and model time. Commands that fail before returning an observation have only a command entry.

A rejected plan returns the reason. An IK error can include an estimated out-of-range joint angle at an intermediate point. This estimate is diagnostic only and never becomes a target.

If the operator exits without going home, the arm goes home by itself. A manual session holds its pose until the next command. The return has no object avoidance. Wait for the terminal to confirm all drives disabled.

If a motor misses a reply, the command is sent again up to 15 times, as in I2RT's driver, and the terminal says so. After that, missing feedback ends the run and triggers an attempt to disable the drives. A failed CAN reader cannot verify shutdown.

Render an existing run offline with `uv run python tools/replay_arm.py captures/agent-YYYYMMDD-HHMMSS`. The recording preserves the time between samples, including frozen frames during a hold. It buffers up to 1,450 frames. Action snapshots and measurements are stored separately.

### Floating panel

The live ELP preview remains on while the panel runs. During a run with `--phone` the panel widens and shows the live iPhone view beside it, black if its image is older than two seconds. The last three commands are ordered left to right. With two cameras, each is a card with both images the model received. A pending tile shows dots until the client receives its result. Hold a thumbnail to see the wrist frame. Each reply has its own 1920×1080 JPEG. The panel and the model receive the same frame. The live preview runs independently of the controller's timestamp checks. The stop is software only.
