# ELP wrist camera

[Download the printable mount](elp-mount.obj) · [Camera software](../docs/setup.md#automatic-wrist-exposure)

The bracket fits the YAM linear 4310 gripper and aims the camera toward the fingertips at a 35° tilt. The design uses the **ELP USBFHD01M-L180** fisheye board, 38 × 38 mm with a 27.6 mm square mounting pattern. Check the hole spacing and USB socket position on your board before printing.

![Assembled camera on the left. Exploded view on the right with two silver wrist screws and four brass camera screws.](elp-assembly.jpg)

## Print one bracket

Import the [OBJ](elp-mount.obj) in **millimetres**. Check for a 63.74 × 57.80 × 25.84 mm bounding box. The part is already flat at Z = 0 with both large screw recesses facing the bed. Only the orange part in the illustration is printed.

The Bambu P1P profile used PLA, a 0.4 mm nozzle, a 0.20 mm first layer, 0.28 mm subsequent layers, two walls, three top and bottom layers, and 14% cubic infill. Supports and brim were off. The slicer estimated 28 minutes and 10 g. The OBJ contains geometry only.

## Install

Support the arm and disconnect motor power. Check that the fixed plate on the motor side has two free M3 holes **40 mm apart**. Leave the rail screws in place.

1. **Camera · 4 × M2 × 8 mm pan heads.** Connect the USB harness first. Seat the board on the four angled pads with the socket toward the slotted tab. Insert the screws from the lens side. The nominal 1.7 mm board leaves 6.3 mm of screw in each 7.8 mm pilot. Check the actual depth and tighten gently by hand. The board should stay flat with the screw heads clear of electrical contacts.
2. **Cable · 1 narrow zip tie.** Pass the tie through both slots around the cable jacket. Leave slack at the connector and a loose loop at the wrist for rotation. Keep the lead clear of the jaws.
3. **Wrist · 2 × M3 × 8 mm socket heads.** Check that the heads sit flat in the stepped recesses. About 3.5 mm of thread should project beyond the ears. Check usable thread depth in the fixed plate before fastening. Verify clearance through the jaw travel and wrist sweep under supervision.

## Check the camera without powering the arm

Connect the camera directly to the Mac or a USB hub using its own lead. The capture tool looks for exactly one **HD USB Camera** with USB ID `32e4:9230`. It requests 1920 × 1080 at 30 fps and rotates the wrist image 180°. Other ELP variants can have different identifiers.

After [setup](../docs/setup.md), run these commands from the repository root. Allow camera access if macOS prompts you.

```sh
uv run python -m agentic_yam exposure
uv run python -m agentic_yam photo
open captures/wrist.jpg
```

Check that both fingertips and a small object between them are in focus. If lighting changes, use the [exposure tracker](../docs/setup.md#automatic-wrist-exposure). The mounting angle is a CAD dimension. Calibrate lens distortion and camera pose on the assembled wrist before using pixels for metric positioning.
