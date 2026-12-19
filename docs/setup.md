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
```

- `check` and `bench` expect disabled drives. Their CAN send filter accepts only status requests and register reads. Angles are raw motor angles in rad. The I2RT configuration survey runs with repairs off. An ambiguous adapter selection fails unless a unique `--serial` is given before the command.
- The USB driver uses the device's clock for classic 1 Mbit/s CAN, a dedicated RX thread and a bounded echo queue. Keep the camera on a separate USB controller if possible. macOS scheduling has jitter. A seven-motor read benchmark does not demonstrate closed-loop performance.
- `exposure` reads the setting. `exposure 15` requests 1.5 ms. The firmware accepts `exposure auto` but did not correct dark frames in the bench test. `photo` captures a 180°-corrected wrist image with no audio. Camera timestamps are host-clock presentation timestamps, not exact shutter times.
- `sim` uses I2RT's MuJoCo robot, without connecting hardware. Do not run the upstream real robot constructor as a diagnostic. It can repair registers, energize the arm and cycle the jaws.

## Automatic wrist exposure

Start the panel once before the timing check and keep it open across trials.

```sh
uv run python -m agentic_yam panel > .local/exposure.csv
```

One capture process supplies timestamped 1920×1080 JPEGs to the STOP preview, exposure meter and controller. The controller reads a private local socket. A standalone photo or bench check can also run without the panel. The camera process restarts automatically if the stream stalls or disconnects. The preview blanks after 300 ms without a fresh frame. During supervised motion the controller holds, keeps STOP latched and requires explicit confirmation after two seconds of healthy feedback and fresh frames. Resume may continue the interrupted move. Inspect the entire scene first. The gripper-only test still aborts on camera loss.

About four times per second the meter reduces the upright image to 192×108 grayscale. It uses the 80th percentile in a 36×27 patch between the tips and the 90th percentile in a 56×36 patch around them. It increases exposure when these readings are below 165 and 232 respectively. It decreases exposure if the first exceeds 222 or the second reaches 248. Two consecutive readings must agree. This tolerates a small area of clipped daylight. It can still underexpose if a bright window fills the metering area.

The CSV records the timestamp, both readings and previous and requested exposures in 100 µs units. The meter uses discrete steps from 0.2 to 6.2 ms, skipping unreliable settings. It checks the camera mode again after an interruption. For a standalone meter without the panel, use `uv run python -m agentic_yam exposure track`. Only one writer can adjust the camera at a time.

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

MuJoCo contains the robot and gripper. The controller checks sampled paths for predicted self-intersection, speed and joint limits. There is no minimum separation margin. The sampled model can miss contact due to tracking error, unmodeled parts or motion between samples. **Agent mode has no fixed XYZ workspace bounds or table collision check during planning, motion or recovery.** The controller cannot detect collisions with objects, people or the payload. The fixed initial observation pose is shared by all trials. The operator chooses every task action from wrist images and feedback, including the measured tip, roll, pitch, yaw, joints and jaw opening.

- `move X Y Z [ROLL PITCH YAW]` sets an absolute pose. `delta DX DY DZ [DROLL DPITCH DYAW]` adds to the measured position and Euler angles component by component. Supply either all three angles or none. Three-value translations preserve the commanded orientation.
- `path X Y Z ROLL PITCH YAW X Y Z ROLL PITCH YAW ...` takes two to four absolute poses, six numbers each. Each leg can span up to 100 mm, starting at the measured tip. The planner validates the whole curve before execution. It uses one speed ramp at each end and one final 0.5 s hold. The arm passes through intermediate poses without a requested stop. Allow room for curvature on either side of a bend. The jaws keep their current command throughout. Use separate actions for contact or when an intermediate image is needed. STOP still interrupts motion.
- Positions use base millimetres and angles use degrees. Neutral is forward (−X) with jaws closing across Y. Positive yaw turns toward +Y, positive pitch points up, positive roll turns the jaw axis from +Y toward −Z at neutral. The rotation matrix is `Rz(-yaw) @ Ry(pitch) @ Rx(-roll) @ DOWN`. Within 0.1° of vertical, feedback and planning treat the hand as vertical. Roll carries the combined twist up to ±90° and yaw carries the rest. Yaw follows the short arc across ±180°. Operator feedback uses `roll_deg`, `pitch_deg`, `yaw_deg` and `q_deg` for J1 through J6. The initial observation includes `joint_limits_deg` from the loaded model. If a servo target is clipped during an action, `clamped_deg` reports the affected joints and their commanded bounds. This does not imply physical contact with an end stop. Raw encoder logs remain in radians.
- `roll DEGREES` sets roll alone at the current nominal tip. Pose changes work with the hand open or closed. The wrist camera follows the tool. Check the entire sweep, including any payload, fingers, camera and USB lead. There is no scene collision model.
- The planner interpolates XYZ and angles, solves each pose from the preceding joint configuration, and subdivides turns with excessive midpoint error. A cubic spline passes through the solved joint positions with a smooth speed ramp at each end of the command. The servo and path checker use the same curve. The checker samples at least 100 times per second of planned motion with both closed and fully open fingertip geometry. The controller holds for 0.5 seconds after the command before reporting the wrist view. The gripper timing is unchanged. These checks do not predict contact with external objects.
- `park` plans the return before releasing anything. It opens the jaws in place, verifies opening, levels the hand while retracting to the initial observation position, resets roll there and returns to the support. Any load can drop at the starting location. STOP by itself does not request opening.

The tabletop is at Z = 0 in this setup. A command can pass validation even if it takes the tool below the tabletop. Check the entire sweep before moving or parking. Each Cartesian leg is limited to 100 mm of displacement. The planner uses the same speed limits at every height, 32 mm/s at the fingertip midpoint and 0.235 rad/s per joint. There is no automatic slowdown near the table.

Before motion, each sampled pose must fit the gravity compensation limits. For the shoulder, the planner reserves 4 N·m of the 13 N·m feedback limit for other control effort, leaving 9 N·m for modeled compensation. This margin comes from prior motion logs and does not predict contact forces. The live 10 N·m compensation and 13 N·m feedback limits remain in effect.

The base is mounted 180° from the model's J1 zero, so the folded J1 reads near −4°. The model reference is rotated to match. Encoder values and motor limits stay raw. Verify the whole sweep before enabling.

For agent startup, place the folded arm on its usual support. The tip must match the rest radius and height within 5 mm combined. J1, J2 and J6 allow 5° from the supported pose, J5 allows 5° from straight and J3 and J4 allow 0.015 rad from support. The raw base reading must be within its modeled limits. The controller never adds a turn to an encoder reading. At the folded stops, J2 and J3 may read up to 0.1° and 0.2° below zero respectively. Only the starting command is clipped to zero. Feedback stays raw.

The controller checks the full 1.5 s alignment to rest before enabling the drives, including the lateral sweep and a 32 mm/s tip speed limit. The support must permit this motion. Verify support, clearance and cable slack in person. Hand Guide still requires the original fixed rest check for disabling.

Start the [panel and camera](#automatic-wrist-exposure) first. Never clear a stop flag to start motion. To launch the operator automatically after the first observation, set `TASK` to the goal and run the following from the repository root in a dedicated terminal.

```sh
uv run python -m agentic_yam.supervised agent --task "${TASK:?Set TASK for this run}"
```

Check the displayed task before confirming at the terminal. Confirmation starts arm motion. The supervisor publishes the first wrist frame and measurements before signaling a background thread to start the operator once. The operator log and answer are in the run's capture directory as `astra.log` and `astra.txt`.

For manual launch, omit `--task`, wait for AGENT INTERFACE READY, and set `WORKSPACE` to the printed directory. In a second terminal run `tools/operator.sh "$WORKSPACE" "$TASK"`. Use only one operator per session.

The launcher uses an ephemeral Codex CLI session with read-only shell access and a session-local MCP server. Only its `yam.step` tool gets automatic permission from the launcher. No global MCP settings are changed. The default is Astra 6.3 at medium effort on the priority tier. Set `YAM_MODEL` to override the model.

The first `step(action="view", n=0)` reads the latest observation without requesting motion. Subsequent calls pass one action string and the last returned number `n`. The tool returns measurements and the original wrist JPEG together. Only one command may be pending or in progress. The supervisor rejects requests from an older observation, before the last resume, or at least three seconds old. A park reply acknowledges the request before retraction. Confirm the final drive status in the supervisor.

Each run saves `mcp.jsonl` with monotonic timestamps in seconds. Subtract an observation’s `t` from the next command’s `t` with the same `n` to measure the gap between steps. This includes transport, image processing and model time. Commands that fail before returning an observation have only a command entry.

A rejected plan reports the failed check. Ordinary moves only validate the requested motion. If the agent requests `park` and the return fails validation, the arm holds its position and jaw command. The agent can then move to another pose and request `park` again. An IK error can include an estimated out-of-range joint angle at an intermediate point. This estimate is diagnostic only. A rejected command never uses the estimate as a target.

If friction correction takes a servo target beyond 0.105 rad (about 6°) of measured position while the planned path is still within that bound, the first such operator move ends immediately. The controller discards the remaining path, clears the correction and holds the measured pose for 0.5 seconds with the jaw command unchanged. With healthy feedback, a settled arm and a fresh frame, the operator gets a new observation. Its `tracking` field identifies the joint and gives signed planned and corrected errors in degrees at interruption (target minus measurement). The next move starts from the settled pose. No command is retried automatically.

Manual STOP and a 100 second idle timeout both require operator action. After two healthy seconds, the panel can offer Resume and, during the operating phase with settled jaws, Open & Park. Confirm only after inspecting the scene. Console recovery is limited to a timing hold. Park returns via the observation pose with the jaws open. It has no object avoidance. Wait for the terminal to confirm all drives disabled.

If a setpoint reply misses its deadline, the controller uses the remaining time in the 50 ms cycle to wait for that same reply. A late reply triggers a timing hold or restarts the hold recheck. Missing feedback still ends the run and triggers an attempt to disable the drives. A failed CAN reader cannot verify shutdown.

Render an existing run offline with `uv run python tools/replay_arm.py captures/agent-YYYYMMDD-HHMMSS`. The recording preserves the time between samples, including frozen frames during a hold. It buffers up to 1,450 frames. Action snapshots and measurements are stored separately.

### Hand Guide

Only the person at the panel can request this mode during a controlled hold. It requires two seconds of healthy motor feedback and panel heartbeat. The camera can be offline. A tracking fault outside an operator move, excessive path error, failure to settle, or another tracking fault before a successful arm move ends the task and triggers a hold at the measured pose. Only **Hand Guide** can become available after the recheck. **Resume** and **Open & Park** stay locked. A late reply or unhealthy reading resets the two-second timer. Missing motor feedback, a motor fault or a failed controller cannot be recovered this way. Hand Guide never enables disabled drives.

If a joint fell behind, inspect the arm and camera lead from outside the sweep first. Do not engage Hand Guide against a snag or obstruction. A successful recheck cannot verify that the mechanism is free.

Keep the power switch accessible, support the arm, empty the gripper and keep fingers clear of joints. Click **Hand Guide** twice to confirm. Gravity compensation and damping remain active, position stiffness goes to zero, and the gripper retains its hold. The arm can drift. Move slowly. **STOP GUIDE** returns to a powered hold at the measured pose. A missed heartbeat, excess speed or unhealthy cycle also ends guiding. Feedback loss can still cause the arm to fall.

Guiding cancels the interrupted task. Resume and automatic park stay unavailable. After placing the arm on the support, press **STOP GUIDE**. Near rest, with stable feedback, confirm **Disable at Rest** twice. The pose check cannot detect actual support. Wait for confirmation that all drives are disabled. STOP remains latched.

### Floating panel

The live ELP preview remains on while the panel runs. The last three commands are ordered left to right. A pending tile shows dots until the client receives its result. Hold a thumbnail to see the wrist frame. Each reply has its own 1920×1080 JPEG. The panel and the model receive the same frame. The preview and controller independently check the source timestamps. The stop is software only.

### Sphere tracking in simulation

With Codex CLI signed in, run `.venv/bin/python -m agentic_yam.sphere --seconds 60`.
Pass the printed folder to `.venv/bin/python -m agentic_yam.replay_sphere FOLDER`
to render a real-time video with FFmpeg. These commands use no physical devices.

The [scene](../agentic_yam/sphere.py) supplies the goal “Follow the red sphere.”
and renders one wrist image per observation. Sol 6.2 Ultrafast chooses every
waypoint using the [simulation instructions](../plans/sim.txt). It gets the
image, timestamps, measured fingertip position, remaining motion and future
fingertip positions on its own plan. It gets no sphere measurements or motion
schedule. The replay computes tracking error after the run.

The [operator](../agentic_yam/sim.py) accepts `move`, `delta`, `path` and `view`.
The [motion controller](../agentic_yam/tracking.py) converts XYZ waypoints to
joint motion. It preserves position, velocity and acceleration at a handoff
85 ms after each accepted motion request. Only explicit waypoints change the
destination. A view request leaves the plan alone. Without another command
the arm holds the final waypoint.

Use `--target-speed 1` for the original orbit (default 2×), `--reverse-at 32`
to reverse the sphere at 32 s, or `--baseline` for the original speed, timing
and medium effort. The default effort is low.

The simulated [ELP fisheye](https://www.elpcctv.com/180-degree-fisheye-lens-full-hd-1080p-usb-camera-module-usb20-ov2710-color-sensor-mjpeg-p-206.html)
uses an approximate fit to recorded images and the printed mount, about
194° horizontal by 121° vertical. Each request samples the latest available
frame on a 30 Hz clock with a 64 ms camera delay. The bench and lighting are
synthetic. Exposure changes and dropped frames are unmodeled.

MuJoCo steps at 500 Hz with a 200 Hz position loop, SDK gains and load
and friction estimates from recorded runs. The faster simulation plans up to
64 mm/s and 0.25 rad/s. These are reference speeds. Actual simulated joint
motion can lag or overshoot. The experiment covers free-space tracking only.
It omits contact, cable drag and drive faults. It leaves the hardware controller
unchanged.


## Supervised streaming trial

With the panel running, use
`uv run python -m agentic_yam.supervised agent --stream "Follow the red ball."`.
Keep everyone and the target outside full reach, and supervise at the physical power switch. Confirming `AGENT` moves the arm to the observation pose and opens the jaws. Wait for the holding message. Enter `GO` to start Sol 6.2 Ultrafast, or `PARK` to return without launching it.

Without a terminal, add `--confirmed` once the person at the switch has confirmed, and write `GO` or `PARK` to `.local/panel/console`, for example `echo GO > .local/panel/console`. Each GO rereads `plans/stream.txt`. Each attempt logs its prompt, answer and log to `operator-N.txt`, `sol-N.txt` and `sol-N.log` in the capture folder.

Sol can replace the remaining motion anywhere in the vertical plane at fixed depth X = −345 mm, with the fingertips at or above 150 mm. GO starts `YAM_OPERATORS` parallel operators (default 16), 0.1 s apart, and relaunches any that quit before the trial ends. They use `YAM_MODEL` (default `gpt-6.3-astra`) on the `YAM_TIER` service tier (default `default`, the normal tier). Astra on the normal tier takes about 1.7 s per step, so 16 give about 10 Hz. Fast and ultrafast are quicker per step but use about 2.5× and 8× the plan usage. Each step replies at once with the newest frame, downscaled to 640 × 360. A `move` or `delta` only adds a target, timed by its frame, and frames up to 4 s old are accepted. Every 0.1 s the controller replans toward the mean of the targets from frames in the last `YAM_WINDOW` s (default 0.6), over a path of at least `YAM_SMOOTH` s (default 1.0), so the arm moves smoothly while the operators disagree slightly. `YAM_LEAD` extrapolates that mean along the targets' trend; it is off by default because it added jerk without reducing error in simulation. Streaming paths run at up to 0.8 rad/s per joint and 150 mm/s at the tips, with the planned joint velocity sent to the motors as feedforward. The 1.25 rad/s speed guard, torque and tracking trips stay in force. Each attempt's per-command timing, operator and target are in `timing.jsonl`, and each replan's aim is in `plans.jsonl`. `tools/stream_sim/` runs the same session in MuJoCo: the servo model drives the arm, the wrist view is rendered through the calibrated ELP fisheye at about 30 fps, and a hand moves a red ball 25 cm in front of the camera. It runs with real or stand-in (`SIM_FAKE=1`) operators and renders a real-time video. The operators get 30 seconds from the first command. The final accepted motion can finish after that. Then the arm holds for another `GO` or `PARK`. Enter `PARK` to finish the current motion and return to the support. PARK is not an emergency stop. Wait for confirmation that all drives are disabled.

If the camera drops while waiting for GO, the controller holds. Once the feed recovers and the panel recheck passes, inspect the workspace before confirming Resume. This returns to waiting for a fresh GO. A stop after GO ends that attempt and its Sol process. After Resume, enter `GO` for a new attempt. No pending trajectory carries over.
