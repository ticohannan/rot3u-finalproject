# Stage 0: Bench and safety set-up

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Next: [Stage 1](01-describe-the-robot.md)

## What this stage is for

Before any joint moves, three things must be true: the electronics are wired so that a servo cannot
brown out the Arduino or burn a wire, the software is installed, and you have a way to cut the power
with one hand. At the end of this stage the laptop talks to the servo board and **no servo has moved
yet**.

## You start with

- A built arm (the kit's own instructions cover the mechanical assembly).
- The parts in the table below.

| Part | Notes |
| --- | --- |
| ROT3U-type arm, 6 servos | Base, shoulder, elbow, wrist pitch, wrist roll, gripper |
| Arduino Mega 2560 and its USB cable | The programs here are written for the Mega |
| PCA9685 16-channel servo board | A small board that makes the timing pulses for up to 16 servos. Its address must be the default, 0x40 (no solder jumpers closed) |
| Servo power supply, 5 to 6 V, 5 A or more | Separate from the Arduino. Six servos can draw several amps when they push |
| A switch in the servo power wire | Within reach |
| Thick wire from the supply to the servo board | 18 AWG or thicker. Thin wire warms up and drops voltage when several servos move |
| A capacitor across the servo board's power terminals | 1000 µF or more, rated 10 V or more, the stripe (minus) to GND. It carries the short surges when a servo starts |
| Windows 10 or 11 laptop | The steps are written for Windows |
| Ruler (30 cm), tape, 1 cm grid paper, a pencil, a paint pen or marker | Used from stage 1 on |

## You finish with

- The software installed and this repository on the laptop.
- The servo board wired and answering.
- A robot record started (`configs/<your_robot>/RECORD.md`).

## Flow chart

```mermaid
flowchart TD
    A["Install Git, Arduino IDE, WinPython"] --> B["Download this repository"]
    B --> C["Wire the servo board to the Mega<br/>(servo power OFF)"]
    C --> D["Wire the servo supply, switch and capacitor<br/>(still OFF)"]
    D --> E["Plug the servos into channels 0 to 5"]
    E --> F["Upload servo_tester, open the Serial Monitor"]
    F --> G{"SCAN lists 0x40?"}
    G -- "no" --> H["Check SDA, SCL, VCC, GND<br/>and the address jumpers"] --> F
    G -- "yes" --> I["Measure the supply voltage,<br/>start the robot record"]
    I --> J(["Stage 1"])
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| `servo_tester` | `firmware/servo_tester/servo_tester.ino` in this repository | 3.0 | Compiled for the Mega and tested on a PC. v3.0 itself is NOT YET RUN ON HARDWARE; the `SCAN` command is unchanged from v2.3, which was run on the arm |

## Step by step

### 0.1 Install the software (about 30 minutes, once)

1. **Git** (downloads and updates the code): get Git for Windows from <https://git-scm.com/download/win>,
   run the installer and keep every default.
2. **Arduino IDE 2** (sends programs to the Mega): from <https://www.arduino.cc/en/software>.
3. **WinPython 3.12** (Python and Jupyter notebooks, used from stage 5 on): from
   <https://winpython.github.io/>. It unpacks into a folder, for example
   `C:\Users\<you>\Desktop\WPy64-312101`, and installs nothing system-wide.
4. In the WinPython folder start **WinPython Command Prompt.exe**. Commands in this guide that start
   with `git`, `pip` or `python` are typed there.

### 0.2 Download this repository

1. In the WinPython Command Prompt, go to WinPython's `notebooks` folder and download ("clone"):
   ```
   cd /d C:\Users\<you>\Desktop\WPy64-312101\notebooks
   git clone https://github.com/ticohannan/rot3u-robots.git
   ```
   Replace the path with your own WinPython folder. While the repository is private, GitHub asks you
   to sign in, and your account needs access to it.
2. Check: `dir rot3u-robots` lists `bringup`, `configs`, `docs`, `firmware`, `tools` and more.
3. To get later updates: `cd rot3u-robots`, then `git pull`.

The same steps with more explanation: [docs/guides/git-on-windows.md](../../docs/guides/git-on-windows.md).

### 0.3 Wire the servo board (servo power OFF for all of 0.3 and 0.4)

1. Servo board to the Mega, four wires:

   | PCA9685 pin | Mega pin |
   | --- | --- |
   | GND | GND |
   | VCC (the board's own logic power) | 5V |
   | SDA | 20 (SDA) |
   | SCL | 21 (SCL) |

2. Servo supply to the board's screw terminal: plus to **V+**, minus to **GND**. Put the switch in
   the plus wire. Check the polarity twice: reversed power destroys servos.
3. The capacitor across the same screw terminal, stripe side to GND.
4. Servos to the channels in this order. Every program in this repository assumes it:

   | Channel | Joint |
   | --- | --- |
   | 0 | base (turns the whole arm) |
   | 1 | shoulder |
   | 2 | elbow |
   | 3 | wrist pitch (tips the gripper up and down) |
   | 4 | wrist roll (turns the gripper about its own axis) |
   | 5 | gripper (opens and closes the jaws) |

   Each servo plug goes on with its brown or black wire toward the board's GND row.
5. Leave slack in every servo cable: bend each joint by hand to both ends and watch that no cable
   pulls tight.

### 0.4 Upload servo_tester and check the board

1. Plug the Mega into the laptop. In the Arduino IDE: **Tools > Board > Arduino AVR Boards > Arduino
   Mega or Mega 2560**, and **Tools > Port >** the COM port that appeared (often `COM3`). Write the
   port down.
2. **File > Open** → `rot3u-robots\firmware\servo_tester\servo_tester.ino`. Press **Upload** (the
   arrow button).
3. **Tools > Serial Monitor**. At its bottom right set **115200 baud** and **Newline**.
4. You should see a line that starts `# READY servo_tester v3.0`.
5. Type `SCAN` and press Enter. You should see a line `SCAN,<time>,0x40`: the servo board answered.
6. Type `HELP` to see the list of commands. Nothing moves: no channel sends a pulse until you start
   it (stage 3).

### 0.5 Check the supply and start the record

1. With the servos unplugged from the board or the arm supported, switch the servo supply on and
   measure its voltage at the board's screw terminal with a multimeter. Set it between 5 and 6 V if
   it is adjustable. Write the value down. **Keep this voltage from now on**: the arm's speed and
   holding strength depend on it, so the measurements of later stages belong to this voltage.
2. Switch the supply off again.
3. Copy the record template:
   ```
   cd /d C:\Users\<you>\Desktop\WPy64-312101\notebooks\rot3u-robots
   mkdir configs\my_robot
   copy bringup\worksheets\robot-record-template.md configs\my_robot\RECORD.md
   ```
   Use your arm's name instead of `my_robot` (letters, digits and underscores).
4. Fill in section 0 of the record.

## Record

Section 0 of `RECORD.md`: arm name, date, servo model on every joint, supply voltage, wire gauge,
capacitor, COM port, the `# READY` line.

## Check before moving on

- [ ] `SCAN` lists `0x40`.
- [ ] The servo supply is separate from the Arduino, has a reachable switch, and its voltage is written down.
- [ ] No cable pulls tight anywhere in any joint's travel (checked by hand, power off).
- [ ] The robot record exists and section 0 is filled in.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| No COM port appears | Try another USB cable (some carry power only) and another USB socket |
| Upload fails with "access denied" or "port busy" | Another program holds the port: close every Serial Monitor and notebook that uses it |
| `ERR,...,NO_DRV,servo driver does not answer` after `SCAN` | The board did not answer at 0x40. Check the four wires of 0.3, and that no address jumper on the board is bridged |
| Garbage characters in the Serial Monitor | The baud setting is not 115200 |
| The Arduino resets or the USB port disconnects when the servo supply is switched on | The servo supply and the Arduino do not share GND, or the servos are drawing through the Arduino. Recheck 0.3 |

## Example: Sir Pinch-a-lot

Elegoo Mega 2560 R3, PCA9685 at 0x40, MG996R servos on all six channels, supply set to 5.6 V,
18 AWG silicone wire to V+, 2200 µF 16 V capacitor at the board, Arduino on COM3.
