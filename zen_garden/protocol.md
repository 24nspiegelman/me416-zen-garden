# Zen garden arm serial protocol (v1)

This file is the contract between the PC GUI and the arm firmware. Write the firmware
from this. `transport.py`'s `FakeArm` follows it exactly, so the simulator is a reference
implementation you can read alongside this file.

## Link

* USB serial, **115200 baud**, 8N1 (set in `config.json` → `serial_baud`).
* ASCII text, one message per line, terminated by `\n`. The firmware must also accept `\r\n`.
* Fields are separated by single spaces. Numbers use `.` as the decimal point.
* Angles are **degrees** on the wire. Speeds are **degrees per second**.
* Lines are at most 80 characters. The firmware ignores empty lines.
* Command names are uppercase, and the firmware should accept them case-insensitively.

## Angles

* `θ1`: link 1 angle, counterclockwise from the table's +x axis, seen from above.
* `θ2`: link 2 angle relative to link 1, counterclockwise. 0 means the arm is straight.
* If your motors' zero is somewhere else, apply the offset in the firmware so the
  numbers on the wire always use this convention.

### θ1 is cumulative (continuous rotation)

θ1 turns freely, so it is a **running total**, not an angle wrapped to ±180°.

* After a spiral, θ1 can be 2900° or more, and the next pattern starts from there. The PC
  always sends the nearest equivalent angle, so a move from 719° to 361° never happens when
  1° (= 361°) would do. The firmware must **not** wrap θ1 or take the "short way round" on
  its own. It just moves to the number it was given.
* Keep θ1 as a step count, or as a float in degrees, that can grow without bound. A 32-bit
  signed step counter is plenty: at 16 000 steps/rev it lasts about 134 000 revolutions,
  which is months of drawing.
* Report the same cumulative value in `T` and `STATUS`. Don't wrap it there either. If
  telemetry wrapped, the GUI would plan the next pattern from the wrong turn and unwind it.
* Don't apply a θ1 limit check in firmware. θ2 limits still apply.
* After `HOME`, θ1 restarts from the home angle (for example 0°). The PC re-reads it.

## Messages, PC → arm

| Command | Meaning | Replies |
|---|---|---|
| `MOVEJ <seq> <θ1> <θ2> <speed>` | Add a joint-space segment to the motion queue. | `OK <seq>` as soon as it's queued, or `ERR <seq> <reason>`. Later, `DONE <seq>` when the arm arrives. |
| `STOP` | **Emergency stop.** Halt now, empty the queue, and *latch*. | `STOPPED` |
| `CLEAR` | Release a latched stop. | `OK CLEAR` |
| `HOME` | Run the homing routine (see below). Empties the queue first. | `OK HOME`, later `HOMED` (or `ERR HOME <reason>`) |
| `JOG <dθ1> <dθ2>` | Relative joint move (degrees, each at most 90) at homing speed. Only when idle. Allowed before calibration; θ2 limits are checked only once calibrated. | `OK JOG`, later `JOGGED` (or `ERR JOG busy|stopped|too_far|limit|parse`) |
| `CAL` | The arm is at the calibration pose (both links in one straight line at θ1 = 0°): set θ1, θ2 to it without moving, and mark the arm homed. Only when idle. | `CALIBRATED` (or `ERR CAL busy|stopped`) |
| `STATUS?` | Report state. | `STATUS <θ1> <θ2> <homed> <queue_free> <state>` |

### MOVEJ semantics

* `seq` is an unsigned integer that the PC increases by 1 for each move. The firmware just echoes it back.
* The firmware runs queued segments in order. Each segment moves **both joints in a straight
  line in joint space, so they arrive together**. The joint with the larger change moves at
  `speed`, and the other joint moves proportionally slower.
* Each segment's start point is the end of the previous segment, or the current pose if the queue is empty.
* The PC handles ramping: it splits motions into short segments and gives each one a speed
  that follows a trapezoid profile. The firmware may hold `speed` constant within a segment.
  If it has room, it should also smooth the speed change between segments using its own
  acceleration limit (optional).
* The firmware must **reject** a MOVEJ, with `ERR <seq> <reason>`, if:
  * θ2 is outside its compiled-in limits (`ERR 12 limit`). θ1 has no limit (see above),
  * the queue is full (`ERR 12 full`). This shouldn't happen if the PC respects `queue_free`,
  * a stop is latched (`ERR 12 stopped`),
  * the arm needs homing and isn't homed yet (`ERR 12 not_homed`),
  * the line is malformed (`ERR 12 parse`).

  A rejected move is not queued, and it never gets a `DONE`.
* Use a queue of **at least 8** segments. Report the actual size in `READY`.

### STOP semantics

* Stop moving immediately. For steppers that means stopping step pulses. For servos it
  means holding the current commanded angle.
* Empty the queue. Moves dropped this way never get a `DONE`.
* Latch: reject further `MOVEJ` with `ERR <seq> stopped` until `CLEAR`.
* Reply `STOPPED`, even if the arm was already stopped. The firmware must process `STOP`
  as soon as the line arrives, even if the motion queue is full.

### HOME semantics

* **With limit switches:** drive each joint slowly to its switch, set the known angle, move
  to the home pose, then reply `HOMED`.
* **Without switches** (`has_homing = false` in config): move to the home pose, then reply
  `HOMED`. With `REQUIRE_CALIBRATION 1` (the default in config.h), the position is unknown at
  power-up: the firmware reports `homed=0`, refuses `MOVEJ` and `HOME`
  (`ERR HOME not_calibrated`) until the arm has been jogged to the calibration pose and `CAL`
  sent. With `REQUIRE_CALIBRATION 0`, it assumes the arm starts at the home pose and reports
  `homed=1` from boot.
* The GUI won't run patterns until `homed=1`, if `has_homing` is true.

## Messages, arm → PC

| Message | When |
|---|---|
| `READY <protocol_version> <queue_size>` | Once at boot (the ESP32 resets when the port opens). For example `READY 1 16`. |
| `OK <seq>` / `OK <CMD>` | Command accepted. |
| `ERR <seq-or-CMD> <reason>` | Command rejected. `<reason>` is one word or snake_case. Use `ERR ? unknown` for an unrecognized command. |
| `DONE <seq>` | Segment `seq` finished. |
| `HOMED` | Homing finished. |
| `JOGGED` | A `JOG` finished. |
| `CALIBRATED` | Reply to `CAL`. |
| `STOPPED` | Reply to `STOP`. |
| `STATUS <θ1> <θ2> <homed 0/1> <queue_free> <IDLE|MOVING|HOMING|STOPPED>` | Reply to `STATUS?`. |
| `T <θ1> <θ2>` | **Telemetry**: current measured or commanded angles, sent unprompted at **50 Hz** (about 1 kB/s, under 10% of a 115200-baud link), always, even when idle. |
| `# <anything>` | Debug text. The PC logs it and otherwise ignores it. |
| `# MOTORS A <steps> SERVO <deg>` or `# MOTORS A <steps> B <steps>` | Optional reply to `MOTORS?` (bring-up diagnostic): motor A's step count, and the servo command or motor B's step count. Not used by the GUI. |

Telemetry doubles as the heartbeat. The PC treats more than `ack_timeout_s` (default 2 s)
with no line from the arm as a lost link.

## What the PC does (for reference)

1. Opens the port and waits up to 4 s for `READY`. If none arrives, it sends `STATUS?` and accepts that reply instead.
2. Keeps at most `queue_size` MOVEJ in flight, counting from sent until `DONE`.
3. Every MOVEJ must get `OK` or `ERR` within `ack_timeout_s`.
4. On any of the following, the PC stops sending, sends `STOP`, shows the error, and
   **does not resume on its own**. The user has to reset in the GUI.
   * an ack timeout,
   * a silent link,
   * an `ERR` reply to a MOVEJ,
   * a serial exception.
5. Before sending anything, the PC checks every target against the workspace and joint
   limits from its config. The firmware checks its own limits as a second line of defense.

## Example session

```
< READY 1 8
> STATUS?
< STATUS 0.000 90.000 1 8 IDLE
> MOVEJ 1 10.000 85.000 30.00
< OK 1
> MOVEJ 2 12.000 80.000 60.00
< OK 2
< T 3.120 88.440
< DONE 1
< T 11.000 83.000
< DONE 2
> STOP
< STOPPED
> MOVEJ 3 0.000 90.000 30.00
< ERR 3 stopped
> CLEAR
< OK CLEAR
```
