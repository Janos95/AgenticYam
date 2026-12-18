# AgenticYam

Codex controls a real YAM robot arm with a single wrist camera.

> Pick up the small ball to the left of the cup and drop it into the cup. Leave the cup upright and in place.

[![Wrist view of the gripper picking up a red ball and dropping it into a clear cup](docs/ball-in-cup.webp)](docs/ball-in-cup.mp4)

*Wrist view at 8× speed · [MP4](docs/ball-in-cup.mp4)*

Codex chooses each move from the latest image and the arm’s measured pose. A Mac checks and executes the move, then sends back a new observation.

**Supervise at the power switch.** The controller can’t detect people or objects in the arm’s path.

[Setup and operation](docs/setup.md) · [Wrist camera and printable mount](hardware/README.md) · [Agent prompt](plans/operator.txt)
