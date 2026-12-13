# Adeept robotic arm (ADA031) from Python

Move the Adeept 5-DOF arm from a PC over USB: a launcher with a menu, mouse control,
keyboard control, and a small Python library for your own scripts.

## Quick start (Windows)

1. Get this folder onto the PC the arm is plugged into (Code > Download ZIP, then
   right-click the zip > Extract All).
2. Get the arm ready: batteries in, power switch ON, USB cable plugged in. If the board
   has a small switch marked **Upload**, put it at **0**. USB alone cannot run the servos.
3. Double-click **START.bat**.

That is all. START finds the arm, puts the control firmware on its board the first time
(it asks before it does), and shows a menu. If the PC has no Python, START offers to
install it. Nothing else needs installing: the serial library is in `_vendor`.

If Windows has no driver for the board's USB chip (Device Manager shows **USB2.0-Serial**
and no COM port, which happens on a metered or offline connection), START notices and
offers to install it: it downloads the CH340 driver from the chip maker (wch-ic.com,
signed by Microsoft) and Windows asks for permission once. Choose Yes.

If Windows shows a blue "Windows protected your PC" box, choose More info > Run anyway.

The first move switches the servos on and the arm **snaps to its start pose** (the first
time that is every servo at 90, the pose it was built in). Keep hands and cables clear.

## Mouse control

Choose **2** in the START menu (or run `py arm.py mouse`). A window opens with two pads:

| Do this | The arm does this |
|---|---|
| Hold the left button on the left pad and move the mouse | left-right turns the **base**, up-down moves the **shoulder** |
| The same on the right pad | left-right turns the **wrist**, up-down moves the **elbow** |
| Click the big GRIPPER button, or right-click anywhere | grips, click again to let go |
| Turn the wheel | opens or closes the gripper a little at a time |
| Hold Shift while dragging | small, slow moves |

Let go of the button and the arm stops where it is and holds. The blue dot is where you
are sending the arm, the grey ring is where it is now. Under the pads: **Home**,
**Remember pose** and **Play** to replay the remembered poses, a **Speed** slider, and a
**Flip** box for any joint that moves the opposite way to the mouse.

## Commands

START.bat runs `py arm.py start`. Everything in its menu is also a command:

| Command | What it does |
|---|---|
| `py arm.py start` | the menu |
| `py arm.py check` | connects and reports, nothing moves |
| `py arm.py wiggle` | each joint moves a little, one at a time |
| `py arm.py mouse` | the mouse window |
| `py arm.py jog` | keys move joints, space remembers a pose, saved to `waypoints.json` |
| `py arm.py play` | replay the remembered poses |
| `py arm.py knobs` | the five knobs on the board drive the arm |
| `py arm.py move base=120 elbow=60` | absolute angles, 0-180 |
| `py arm.py move shoulder=+10 -t 2` | 10 degrees further, taking 2 seconds |
| `py arm.py move 90 90 90 90 35` | all five: base shoulder elbow wrist gripper (`-` skips one) |
| `py arm.py grip open` / `close` | gripper |
| `py arm.py home` | back to all 90s |
| `py arm.py where` | print the current pose |
| `py arm.py relax` | servos off, arm goes limp |
| `py arm.py flash` | put the firmware on the board without the menu |
| `py arm.py driver` | Windows: install the USB driver for the board if it is missing |
| `py arm.py --sim start` | try any command with no arm connected |

Ctrl+C freezes the arm. When a command ends the arm holds its pose until `relax`.
On Mac or Linux type `python3` in place of `py`.

## In your own script

```python
from arm import Arm

with Arm() as arm:                      # finds the port and board by itself
    arm.home()
    arm.move(base=120, shoulder=70, seconds=1.5)
    arm.grip("close")
    arm.move(base=60)
    arm.grip("open")
    print(arm.pose())                   # [base, shoulder, elbow, wrist, gripper]
```

`example.py` is a longer one. `Arm(sim=True)` runs the same code with no hardware.

## Which board

Adeept has shipped two boards with this arm. `arm.py` tells them apart by the USB chip:

| Board | USB socket | Servo pins (base to gripper) | Gripper range |
|---|---|---|---|
| Arm Drive Board V3.0 | micro-USB | 9, 6, 5, 3, 11 | 35 closed, 90 open |
| Control Board V4.0 | USB-C | 10, 9, 8, 7, 6 | 80 closed, 170 open |

If the test in the menu moves a different joint than the one it names, force the board:
`py arm.py --board micro start` or `py arm.py --board usbc start`.

## If something goes wrong

| What you see | Fix |
|---|---|
| "Could not find the arm's USB port" | Use a data cable, not a charge-only one, and check the board's switch is ON. |
| Windows shows "USB2.0-Serial", "connect to the internet", or "has no driver for it" | The USB driver is missing. START offers to install it, or run `py arm.py driver`. By hand: download CH341SER.EXE from https://www.wch-ic.com/downloads/CH341SER_EXE.html, run it, click INSTALL. With no internet on that PC: unzip CH341SER.ZIP from the same site into a folder called `driver` next to `arm.py` and run `py arm.py driver`. |
| "bootloader did not answer" | Upload switch to 0, try again, press the board's RESET button when it asks. Or open `firmware/arm_firmware/arm_firmware.ino` in the Arduino IDE, Board = Arduino Uno, and click Upload. |
| "The arm's board restarted by itself", or it twitches | Power: charge the batteries, switch ON. |
| "Could not open COM..." | Something else has the port: close the Arduino IDE Serial Monitor or another START window. |
| Need to see the traffic | Add `--trace`, e.g. `py arm.py --trace check`. |

The firmware replaces the sketch that was on the board, so the knobs stop working on their
own (`py arm.py knobs` brings them back through the PC). Adeept's sketches can be
re-uploaded from the Arduino IDE at any time.

## What is in here

| File | What it is |
|---|---|
| `START.bat` | double-click launcher for Windows |
| `arm.py` | the library and every command; the compiled firmware is packed inside it |
| `example.py` | a pick-and-place starter script |
| `firmware/` | the Arduino sketch `arm.py` talks to, and its compiled `.hex` |
| `_vendor/` | pyserial 3.5, unmodified (BSD-3-Clause, licence included) |

Status: written and tested against a simulated arm and an emulated board. Not yet run on
real hardware, so treat the first run as the real test and keep clear of the arm.

This is an independent project and is not affiliated with Adeept. The firmware `.hex` is the
sketch in `firmware/` built with the Arduino AVR core and its Servo library (both LGPL).
