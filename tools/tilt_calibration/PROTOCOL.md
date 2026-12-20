# Tilt calibration protocol

On one Loomo (2026-10-24) the base's roll read +0.89 degree on a spot a digital level read as level
(see "TF, odometry and joint states" in the README). `tilt.roll_offset_deg` removes a constant
offset, but it only helps if the offset *is* constant. This protocol finds out which of three
cases you have:

| Case | What it looks like | What to do |
|---|---|---|
| **stable** | the same offset every boot and all through a boot | set `tilt.roll_offset_deg` / `tilt.pitch_offset_deg` once |
| **per boot** | constant within a boot, different after each power-up | the zero is likely captured at power-up; calibrate per boot, or find what sets it (Test C) |
| **within boot** | drifts or jumps during a boot | a state dependence: spot, heading, head position, tyres, temperature (Test D) |

The app does the averaging on the robot, so no ROS recording is needed (though `/loomo/tilt/raw`
can be recorded on the Jetson next to a reference IMU).

## Safety

- Work on a large, clear, flat floor with a spotter. The robot balances throughout; nothing here
  commands it, but you will push and turn it by hand.
- Keep everything else as it normally is. Do **not** factory reset the Loomo to "clear" a
  calibration: Segway's activation servers are gone (2025-01-10) and a reset robot may not
  activate again.

## Equipment

- A digital level or inclinometer with 0.1 degree resolution (or better), or a reference IMU on the
  Jetson side that you have checked on a level surface.
- Masking tape and a marker, to mark where both tyres touch the floor and the robot's heading.
- A 10 mm shim (a stack of flat washers or a wooden strip) for Test C.
- A tyre gauge if your tyres are pneumatic; a thermometer for the room.

## Setup

1. Push a `bridge.properties` with logging on and the offsets at zero:

   ```
   tilt.log=true
   tilt.log_settle_s=10
   tilt.log_window_s=60
   tilt.roll_offset_deg=0.0
   tilt.pitch_offset_deg=0.0
   ```

   ```
   adb push bridge.properties /sdcard/Android/data/com.autom8ed.lr2/files/bridge.properties
   ```

   The offsets do not change what is logged (the sessions are always taken before the offset is
   subtracted; each record carries the configured values for reference), so you can leave yours
   in place if you prefer.

2. Choose the spot. Tape the two tyre contact patches and a heading mark. With the level, read the
   floor across the axle (roll) and along the direction of travel (pitch), at heading 0 and turned
   180 degrees, and note them. Convert to the ROS signs the app uses: **roll positive right side
   down, pitch positive nose down** (the robot's right, facing the way it drives).

3. Watch the log while you work:

   ```
   adb logcat -s TiltCal:*
   ```

   At start-up the app prints the `boot_id` and the file path. Each finished session prints a
   `tilt_session index=... roll_deg mean=...` line. `StreamStats` shows
   `tilt_log phase=SETTLING|COLLECTING sessions=... interruptions=...`.

### How a session works

Once balancing, the robot must stay within 3 cm and about 3 degrees of heading of where it came to
rest. After `tilt.log_settle_s` (10 s) of that, the app averages the tilt for `tilt.log_window_s`
(60 s), logs the session, and starts the next one at once. Pushing or turning the robot restarts
settling (and counts an `interruption`), so just move it, let go, and wait about 70 s per session.
Stand clear while it collects; leaning on it or brushing it adds to the sway.

## Test A: boot repeatability (the main question)

Ten boots. For each:

1. Power the robot fully off, wait 30 s, power it on, start the app, let it balance.
2. Place it on the marks, heading 0. Let **two** sessions complete.
3. Turn it 180 degrees on the spot (tyres back on the marks). Let **two** sessions complete.
4. Note the session numbers, headings and level readings in `labels.csv` (below).

About 6 minutes per boot. The 180-degree turn separates the robot's own offset `o` from the
floor's tilt `f`: at heading 0 the app reads `m0 = o + f`, at 180 it reads `m180 = o - f`, so

```
o = (m0 + m180) / 2        f = (m0 - m180) / 2
```

and `f` should agree with the level's reading of the floor. That cross-check catches a wrong sign
in your labels.

## Test B: within a boot

One boot, robot left on the marks at heading 0 for 30 minutes (about 25 sessions). Note the room
temperature at the start and end. `analyze_sessions.py` fits a drift in degrees per hour against
uptime.

## Test C: power-on lean

Tests the hypothesis that the zero is taken from the robot's attitude at power-up. Two boots:

1. Power up with the robot standing flat on the floor (as in Test A).
2. Power up with the 10 mm shim under the **right** tyre. On a wheel track of about 0.26 m (measure
   yours) that is about atan(10/260) = 2.2 degrees, right side up (ROS roll -2.2).

In both, once it balances, move it onto the marks (off the shim) at heading 0 and take two
sessions. If the offset of boot 2 differs from boot 1 by roughly the shim angle, the zero is
captured at power-up and the cure is to power up level (or to calibrate after each boot).

## Test D: state factors (optional)

One boot, on the marks, two sessions for each, returning to the baseline between them:

- head yaw 0 versus 90 degrees left (the column's mass moves);
- a known payload (for example a 2 kg weight) on the base, centred;
- tyre pressure at the low and high end of the range (pneumatic tyres only);
- a different spot on the same floor.

## labels.csv

One row per session you want to describe. `boot_id` may be shortened to a unique prefix (the first
8 characters are usually enough); `session` is the `index` printed in the log (it restarts at 1 in
every boot). Leave a field empty if you have no value. Rows starting with `#` are ignored.

```
boot_id,session,orientation_deg,ref_roll_deg,ref_pitch_deg,note
0f3c9a1e,1,0,0.5,-0.1,Test A boot 1 heading 0
0f3c9a1e,2,0,,,
0f3c9a1e,3,180,-0.5,0.1,turned
0f3c9a1e,4,180,,,
# 7b2d...: Test C, shim under right tyre at power-up
7b2d44c0,1,0,0.5,-0.1,shim boot
```

`ref_roll_deg` / `ref_pitch_deg` are the floor's tilt under the robot at that heading (from the
level) or the reference IMU's mean over the same minute, in the ROS signs. With them, the offset is
simply measured minus reference.

## Analysis

```
adb pull /sdcard/Android/data/com.autom8ed.lr2/files/tilt_sessions.jsonl
python tools/tilt_calibration/analyze_sessions.py tilt_sessions.jsonl --labels labels.csv
```

The report gives, per axis:

- per-boot means and spreads;
- the **between-boot** and **within-boot** standard deviations of the session means (a one-way
  random-effects split) and their mean-square ratio F;
- the 0/180 decomposition per boot and the drift with uptime;
- a verdict (`stable`, `per_boot`, `within_boot` or `insufficient`) against `--threshold-deg`
  (default 0.2 degree: the balance sway is about +-0.5 degree, so a 60 s mean is good to a few
  hundredths, and 0.2 degree is worth acting on);
- a suggested `tilt.*_offset_deg`, from the references if given, else the 0/180 pairs, else the
  plain mean (which assumes a level floor and says so).

`--json` prints the same as JSON. The file keeps growing across boots; rename it to start afresh
(the app creates a new one).

## Sharing results

Please attach `tilt_sessions.jsonl`, `labels.csv` and the report to an issue, with the robot's
approximate age, tyre type and the room temperature. Results from several robots are what tells a
per-unit quirk from a Segway-wide behaviour.

The tests run without the analysis script too: `tilt_sessions.jsonl` is plain JSON Lines, one
object per session with `boot_id`, `index`, `samples`, `duration_s`, `interruptions`,
`roll_deg_{mean,std,min,max}`, `pitch_deg_{mean,std,min,max}`, `sdk_roll_mean`, `sdk_pitch_mean`
(the uncorrected BASE_IMU values), the rest pose, `uptime_s`, `app_uptime_s`, `loomo_wall_ms` and the
configured offsets.
