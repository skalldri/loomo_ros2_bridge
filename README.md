# loomo_ros2_bridge
This repository contains my latest attempt at a ROS2 <-> Segway Loomo bridge Android application.

## Why?
The Loomo is a pretty nice piece of hardware, but the onboard processing capabilities leave a lot to be desired. Offloading sensor processing tasks to another computer makes Loomo a lot more capable.

ROS2 is a logical choice to put on Loomo. It has a robust ecosystem of robotics algorithms available, and is still being updated.

## How?
Getting ROS2 on Loomo is a bit of a challenge. Loomo runs x86_64 Android 5.1, which is long past EOL. However, Android Studio can still produce binaries that run on this target.

ROS2 packages are another story. The [ROS2 Java / Android](https://github.com/ros2-java/ros2_java) project targets Java 1.8, while Android 5.1 only supports Java 1.6. I have a [fork](https://github.com/skalldri/ros2_java) that runs on Android 5.1.

## ROS 2 version and branches

The app is built for **ROS 2 Jazzy**. Development happens on the `jazzy` branch, named like the
matching branches of [ros2_java](https://github.com/skalldri/ros2_java/tree/jazzy) and
[ament_java](https://github.com/skalldri/ament_java/tree/jazzy). Open pull requests against `jazzy`.

The ROS 2 libraries come in one file, the `rclandroid` AAR, cross-built from source for the Loomo
(x86_64, Android API 22). Its RMW is `rmw_fastrtps`. Nothing from a ROS installation on the build
machine goes into the app, so building it needs no ROS.

## Build Process

### The app

You need Git LFS (`deps/` holds the Segway SDK and a prebuilt AAR), JDK 17, and the Android SDK with
`platforms;android-34` and `build-tools;34.0.0`.

```bash
git lfs install
git clone -b jazzy https://github.com/skalldri/loomo_ros2_bridge.git
cd loomo_ros2_bridge
export ANDROID_HOME=/path/to/android-sdk
./gradlew assembleDebug        # app/build/outputs/apk/debug/app-debug.apk
./gradlew testDebugUnitTest    # the unit tests, on the JVM
```

Android Studio builds the same project. CI (`.github/workflows/apk.yml`) builds with the AAR from the
latest [ros2_java release](https://github.com/skalldri/ros2_java/releases) rather than the one in
`deps/`.

### The ROS 2 libraries (optional)

You only need this to change the bindings or add message packages. In
[ros2_java](https://github.com/skalldri/ros2_java/tree/jazzy), `ros2_java_android.repos` lists the
sources, `build.sh` builds them (its header lists the tools it needs), and
`.github/workflows/android.yml` shows the whole setup on Ubuntu 24.04. With those tools installed:

```bash
mkdir -p ros2_android_ws/src && cd ros2_android_ws
curl -fsSLO https://raw.githubusercontent.com/skalldri/ros2_java/jazzy/ros2_java_android.repos
vcs import --input ros2_java_android.repos src
src/ros2-java/ros2_java/build.sh
```

Copy the resulting `install/rclandroid/share/rclandroid/android/rclandroid-release.aar` to
`deps/rclandroid/rclandroid-release.aar`, then build the app.

The app also builds a native library, `libloomo_aec.so` (the echo canceller, see Audio), with the
NDK (`27.1.12297006`, `ndkVersion` in `app/build.gradle.kts`) and the SDK's CMake 3.22.1. Its
CMake build downloads webrtc-audio-processing 2.1 (checked by SHA-256) and builds it with meson,
so it needs network access the first time and `meson` and `ninja` on `PATH`
(`pip install meson ninja`). Only x86_64 is built.

## Loomo
The [Segway Ninebot Loomo](https://www.segway.com/loomo/) is a personal robot / personal transporter produced by Segway Ninebot.

Here are some relevant specs:
- Intel RealSense Color + Depth camera
- Fisheye camera (Seems to be black and white)
- 2x Infrared Depth sensors
- 1x Ultrasonic Depth sensor
- Robotic "head" with integrated Android tablet
- Speaker

## Driving: push to start and the stop path

The Loomo's screen shows one large red button, styled as an emergency stop, and the driving state
in large letters. `DriveGate.kt` holds the logic; `DriveGateTest.kt` covers it.

- **The app starts NOT DRIVING.** `/cmd_vel` reaches the wheels only while DRIVING. A tap on the
  button starts driving; pressing it again stops at once (on the press, not the release). No topic
  can switch the app to driving.
- **A tap cannot start driving without the Jetson's heartbeat** (`/loomo/jetson_watchdog`, sent
  every 0.5 s). The screen then reads "No Jetson heartbeat: cannot start".
- **NOT DRIVING keeps the base balancing at zero speed.** The base stays in raw mode; the app only
  ever sets its velocities to zero. It never changes the control mode or turns balancing off.
- **No `/cmd_vel` for 0.5 s: the wheels are set to zero.** Driving stays on, and the next
  `/cmd_vel` moves them again. A released teleop stick or a stopped planner ends like this.
- **No heartbeat for 1.5 s: the app stops driving and stays stopped** (latched). It does not
  resume when the heartbeat returns; only a tap re-arms it. The head light still turns red as before.
- **The screen leaves the front: the app stops driving at once, latched the same way.** Another app
  or a system dialog in front, or the screen turned off (the activity pauses), means the button
  can't be reached. Coming back in front does not re-arm; a tap does.
- The timeouts are checked every 20 ms and before every `/cmd_vel`, so they act within 20 ms of
  their limit. A zero the base does not take is retried every 20 ms until it does.
- When the base service binds, and when the app stops or restarts, the app sends a zero.
- The screen stays on while driving, so the first touch always reaches the button and a screen
  timeout cannot stop a drive. The power button still turns it off, and that stops driving.

The SDK does not stop the base by itself: in raw mode `Base.setLinearVelocity` and
`Base.setAngularVelocity` (basesdk 0.6.1653) each pass one value over binder to Segway's
locomotion service and return. The SDK keeps no timer and resends nothing, and `Base.stop()` is
only both velocities set to zero. Before this gate, the app forwarded every `/cmd_vel` and sent
nothing when they stopped.

| Topic | Type | QoS | Meaning |
|---|---|---|---|
| `/loomo/drive_enabled` | `std_msgs/Bool` | reliable, transient local, depth 1 | `true` while DRIVING. Published on every change and again every second. |

The app only publishes this topic; it subscribes to nothing that can start driving. A reader
behind a DDS bridge gets the current value within a second even if the bridge does not keep
transient-local samples.

Logcat, tag `DriveGate`: one line per start, stop (with its reason), refused start, `/cmd_vel`
timeout (with the last command), heartbeat loss and return. `StreamStats` adds a line every 5 s:

```
adb logcat -s DriveGate:* StreamStats:I
drive mode=NOT_DRIVING reason=START_UP heartbeat=ok following=false cmd passed=0 ignored=0 invalid=0 timeouts=0 starts=0 refused=0 stops button=0 heartbeat=0 hidden=0 zero_refused=0
```

### Slow Ethernet warning

The Ethernet link between the Loomo and the Jetson sometimes comes up at 100 Mb/s instead of
1000. The camera streams (~14 MB/s) do not fit, so frames drop; reseating the cable fixes it. The
Loomo cannot read its own link speed (its USB adapter runs under `cdc_ether`, which gives EINVAL
for `/sys/class/net/eth0/speed`), so the Jetson reports it:

| Topic | Type | QoS | Meaning |
|---|---|---|---|
| `/loomo/jetson_link` | `std_msgs/UInt16` | reliable, volatile | The link speed in Mb/s as the Jetson reads it, 0 without carrier. Sent every second. The app subscribes. |

While the reported speed is above 0 and below 1000 Mb/s, the screen shows an orange banner across
the top: "Ethernet to the Jetson at 100 Mb/s: camera frames will drop. Reseat the cable at both
ends." The banner goes away at 1000 Mb/s, and also when no report has arrived for more than 5 s:
the speed is then unknown, and an old value must not raise or keep a warning. The banner does not
change what the button does. `JetsonLink.kt` holds the logic; `JetsonLinkTest.kt` covers it.
Logcat tag `JetsonLink` logs each change of the reported speed, and `StreamStats` adds a line:

```
jetson_link state=FULL last=1000 Mb/s age=420 ms
```

## Camera streams

The app publishes the RealSense depth and colour cameras and the fisheye camera at 30 fps on
ROS domain 1 (see `MainActivity.kt`; the Jetson's DDS-Router bridges domain 1 to domain 0):

| Stream | Topics (default) | Frame |
|---|---|---|
| depth | `/loomo/realsense/depth/image_depth_rect` (`16UC1`), `/loomo/realsense/depth/camera_info` | 320x240, 154 KB |
| colour | `/loomo/realsense/color/image_color/h264` (`CompressedImage`, H.264), `/loomo/realsense/color/camera_info` | 640x480, 15-85 KB |
| fisheye | `/loomo/fisheye/image` (`mono8`), `/loomo/fisheye/camera_info` | 640x480, 307 KB |

All image and camera_info topics are RELIABLE with a keep-last history of one second (two for
H.264), published asynchronously. The Vision SDK callback only copies the frame into a bounded
per-stream queue; a worker thread publishes. When a worker falls more than `queue.depth` frames
behind, the incoming frame is dropped, counted and logged at error level with the queue state.
Nothing is ever skipped silently: every 5 s a `StreamStats` logcat line per stream reports the
frames the vision service delivered (and the ones it numbered but never delivered), queued,
dropped, published per topic and failed:

```
adb logcat -s StreamStats:* BridgeConfig:* MessageWarmup:*
```

By default `header.stamp.nanosec % 1000` carries the vision service's frame number modulo 1000
on every image and camera_info message (the stamp is truncated to the microsecond, so those
digits are otherwise zero; the stamp is perturbed by under a microsecond). A receiver can check
for missing frames without any extra topic. Set `stats.tagFrameNum=false` to turn it off.

### Time stamps

Every `header.stamp` is on the **Jetson's clock**, not the Loomo's. The Segway services stamp
frames, `Pose2D`, IMU and TF data in microseconds of the Loomo's wall clock, which has no internet
time source and ran ~652 s ahead of the Jetson (and moves at every reboot, when it is re-read
from the RTC). `TimeSync.kt` queries the SNTP responder on the Jetson's end of the Loomo link
(`10.0.0.1:123`, loomo_jetson_config's `loomo-sntp` service) once a second, keeps the answer
with the shortest round trip of the last 16, and adds that offset to every stamp. Neither clock
is changed: the app cannot set the Loomo's clock without root, and stepping it would disturb the
vision service, which drops frames whose timestamps do not increase.

- Until the first answer the app publishes **no stamped message** (TF, odometry, joint states,
  images, camera_info, ranges); listeners that once see a stamp 650 s in the future reject the
  correct ones afterwards. The watchdog heartbeat and `/cmd_vel` are unaffected. The first answer
  normally arrives 3-6 ms after ROS starts; without one, `TimeSync` logs an error every 30 s.
- Measured on 2026-10-13: round trip ~0.6 ms (offset error under 0.3 ms), Loomo crystal drift
  -17 to -27 ppm against the Jetson (under 0.5 ms across the 16 s window). On the Jetson,
  receive time minus stamp is 14-60 ms for camera_info, odometry, TF and joint states and
  ~100 ms for H.264 (it was -652 400 ms), and L2 LIDAR clouds transform into `loomo_odom` at
  their own stamps.
- A frame's camera_info, image and H.264 messages share one converted stamp.
- The sync is not the limit on stamp accuracy; the Segway stamps are. The fisheye's
  `platformTimeStamp` is the least consistent: right after a start some fisheye frames are only
  5 ms old when they reach the app (depth and colour: 21-28 ms), and within one session its
  stamp-to-arrival time shifted by ~35 ms. Once, shortly after a start, a fisheye camera_info
  arrived on the Jetson 19 ms *before* its stamp; not seen again in four more restarts.
- `adb logcat -s TimeSync:*` prints a line a minute: offset, round trips, drift, steps of either
  clock, and how old each SDK stamp source is when converted (all small and positive, which is
  how the sources were shown to be on the Loomo's wall clock).

### TF, odometry and joint states

One thread (`tf-publisher`) does two jobs. Per depth frame (30 Hz) it looks up the head and
camera transforms and the joint states at the frame's time. On its own 20 Hz timer it reads Pose2D
and the base IMU, which the Segway services update at 20 Hz (50 ms apart, each at its own phase;
the SDK only returns the latest snapshot). So the odometry and the tilt keep coming when the depth
stream stalls or is disabled; before, they were read per depth frame and stopped with it. Each SDK
sample is published once, decided by its raw timestamp (`SampleGate.kt`):

| Topic / transform | Rate | Stamp | Driven by |
|---|---|---|---|
| `/tf` `base_link -> neck_center_body_yaw_frame`, the camera frames and their optical frames | 30 Hz | depth frame | depth frame |
| `/tf` `loomo_odom -> base_odom` (only with `tf.odom=true`), `/loomo/odom` | 20 Hz | Pose2D sample | 20 Hz timer |
| `/tf` `base_odom -> base_link`, ultrasonic and IR mounts | 20 Hz | base IMU sample | 20 Hz timer |
| `/loomo/tilt/raw` (only with `tilt.log=true`, see Tilt calibration logging) | 20 Hz | base IMU sample | 20 Hz timer |
| `/loomo/joint_states` (`neck_yaw_joint`, `head_pitch_joint`) | 30 Hz | depth frame | depth frame |
| `/loomo/head/world_imu`, `/loomo/head/joint_roll` (only with `head.imu=true`; off by default, see Head attitude) | 20 Hz | head sample | 20 Hz timer |

`base_odom -> base_link` is the base's pitch and roll. Segway's locomotion service converts the
base controller's angles, counted in 0.01 degree, with `raw * PI / 32767`. BASE_IMU therefore
reports 18000/32767 = 0.549 times the true angles, and its roll has the opposite sign to ROS roll.
The app publishes pitch = `floatData[0] * 32767/18000` and roll = `-floatData[1] * 32767/18000`
(`BaseTilt.kt`). Before, `base_link` leaned about half as far as the body: on one Loomo
(2026-10-23) the reported pitch was 0.525 times and the roll -0.520 times the tilt of gravity
measured by a separate IMU.

The base controller's angles can also carry a constant offset. On one Loomo (2026-10-24), balancing
on a spot that a digital level read as level, the app's roll read +0.89 degree; on a spot the level
read as 1.4 degree right side down (ROS roll +1.4), it read +2.27. Pitch showed no offset beyond the
balance wobble (about +-0.5 degree). Segway's software applies no calibration on the Android side
and exposes no stored zero, so `tilt.roll_offset_deg` and `tilt.pitch_offset_deg` (see
Configuration) take what the app reads on a level floor and subtract it before `base_odom ->
base_link` is published (`TiltOffset.kt`). Everything mounted on `base_link` (the head, its cameras
and any sensor added on the ROS side) follows through TF. Nothing else the app publishes is changed:
`/loomo/odom` and `loomo_odom -> base_odom` carry no tilt; the head and camera transforms and
`/loomo/joint_states` are relative to `base_link`. `/loomo/head/world_imu` is left alone: it is not a
head IMU (its pitch is the base's plus the head joint, its roll a near-constant +0.2 degree with no
base roll in it), so the roll offset must not be subtracted from it. Whether the offset
changes between power-ups is not known yet: Tilt calibration logging (below) collects the data to
find out.

#### Tilt calibration logging

Off by default (`tilt.log=false`). With `tilt.log=true` the app, on the same 20 Hz timer and for
each new BASE_IMU sample (`TiltCalibrationLogger.kt`):

- publishes `/loomo/tilt/raw` (`geometry_msgs/Vector3Stamped`, frame `base_link`, stamped like
  `base_odom -> base_link`): `x` the roll and `y` the pitch in radians, corrected for scale and sign
  but **without** `tilt.roll_offset_deg` / `tilt.pitch_offset_deg`, `z` 0. Record it next to a
  reference IMU on the Jetson;
- averages the tilt while the robot balances in place (`TiltSession.kt`). Once the robot has stayed
  within 3 cm and 0.05 rad of heading of its rest pose for `tilt.log_settle_s`, it averages for
  `tilt.log_window_s`, then starts the next session at once. Pushing or turning it restarts the
  settling, so the robot can be turned between sessions without touching the app.

Each session is logged under `TiltCal` and appended as one JSON line to `tilt_sessions.jsonl` in the
app's external files directory, with the kernel's `boot_id`, so one file collects every boot:

```
adb logcat -s TiltCal:*
adb pull /sdcard/Android/data/com.autom8ed.lr2/files/tilt_sessions.jsonl
python tools/tilt_calibration/analyze_sessions.py tilt_sessions.jsonl --labels labels.csv
```

`tools/tilt_calibration/PROTOCOL.md` describes the tests (ten boots with a 180-degree turn, a
30-minute run, a power-on lean test) and `analyze_sessions.py` (standard-library Python) splits the
session means into between-boot and within-boot spread and says whether one configured offset fits.
`StreamStats` adds `tilt_log phase=... sessions=... interruptions=... published=...
write_failures=...`. Nothing here commands the robot or changes what else the app publishes.

Before, every capture republished the latest snapshot: ~33% of the odometry, `loomo_odom ->
base_odom` and `base_odom -> base_link` messages repeated the previous sample, and some copies
differed by a fraction of a millisecond after the clock-offset conversion. The joint states took
the neck yaw at the depth frame's time but the stamp and the head pitch from the 20 Hz head IMU, so
~32% repeated a stamp with different content and tf2 dropped robot_state_publisher's head transforms
for them (`TF_REPEATED_DATA`). Both joints now come from one TF lookup at the depth frame's time;
the pitch is the joint angle relative to the body (the head IMU's pitch was relative to the world).

The odometry twist is, by default, the Pose2D difference over 0.25 s (`PoseDiffTwist.kt`). The
SDK's own velocities are low-pass filtered (time constant ~0.45 s): against the L2 LIDAR's gyro on a
driven circuit the SDK's angular velocity lagged 395 ms (RMS error 0.062 rad/s), the 0.25-0.30 s
pose difference 160-190 ms (0.049-0.050 rad/s). Shorter windows are worse, because the pose is
quantised (yaw in 0.0193 rad encoder ticks, position in 4.45 mm steps). The SDK's values are used
until the window has filled and after a Pose2D gap of more than 0.6 s. A Pose2D stream stamp that
jumps back by more than a second (the Loomo's clock was set back) restarts both the dedupe and the
window.

`StreamStats` adds a line with the capture queue, the new and repeated SDK samples, the twist
fallbacks and the 20 Hz timer's ticks: `tf queue depth=0 drops=0 pose2d new=... repeat=...
base_imu new=... repeat=... twist=pose_diff sdk_fallbacks=... odom_tf=false base_ticks=...
skipped=... joint_state_skips=... head_imu new=... repeat=... head_roll new=... repeat=...
head_fail=...`. With the timer at the sources' rate, `pose2d new` should grow by about 100 every 5 s;
`skipped` counts timer ticks lost to a stalled thread; `head_fail` counts failed head queries or
publishes.

### Head attitude

**Off by default (`head.imu=false`): these topics carry no measurement from the head.** Measured on
the robot on 2026-10-24, against the base tilt, the head joints, an IMU on the column, the head's
fisheye image and a digital level:

- the world pitch is the base's pitch plus the head pitch joint minus 4.0 degrees (gain 0.99-1.00,
  residual 0.1-0.2 degree parked), so it adds nothing to `base_odom -> base_link` and
  `head_pitch_joint`;
- the world roll stays near +0.2 degree whatever the body does: it ignored a base roll of up to 9
  degrees and a 14-degree sway of the body that the head's own fisheye camera saw;
- the world yaw is always 0, and the roll joint is always 0 (no roll motor);
- the samples arrive with gaps over 100 ms in 4.5-11% of intervals.

So `HEAD_WORLD_IMU` looks computed by Segway's firmware from the base's pitch and the head encoder
(inferred), not read from an IMU in the head. With `head.imu=true`, on the same 20 Hz timer the app
reads the two values and publishes them. It only reads them: nothing here commands the head.

| Topic | Type | Content |
|---|---|---|
| `/loomo/head/world_imu` | `sensor_msgs/Imu`, frame `head_pitch_link` | `HEAD_WORLD_IMU`: the head's attitude in the world, as the orientation only. Angular velocity and linear acceleration are not provided (covariance element 0 is -1); the orientation covariance is unknown (all zeros) |
| `/loomo/head/joint_roll` | `sensor_msgs/JointState`, one joint `head_roll_joint` | `HEAD_JOINT_ROLL`: the head's roll joint. The URDF has no such joint, so it is not in `/loomo/joint_states`; a `JointState` rather than a `std_msgs/Float64` so the sample keeps its stamp |

Each sample is published once, stamped with its own SDK time on the Jetson's clock. The head's
angles need no scale correction: Segway's service converts them at 182 counts per degree, which is
how the head encodes them (BASE_IMU's factor does not apply). The conversion is in `HeadAttitude.kt`:

| ROS | From | Sign | How sure |
|---|---|---|---|
| pitch (nose down positive) | `-floatData[0]` | Segway's head pitch is positive nose up | Measured on the robot 2026-10-23: nose down read +58 degrees, nose up -63 |
| roll (left side up positive) | `+floatData[1]` | passed through | Untestable: the value stays near +0.2 degree whatever the body's roll |
| yaw (counterclockwise positive) | `+floatData[2]` | the service already negates it, as it does the joint yaw | Inferred from the joint yaw's checked sign; arbitrary zero |
| joint roll (left side up positive) | `+HEAD_JOINT_ROLL floatData[0]` | passed through | A guess, as for the roll |

The angles are taken as yaw, then pitch, then roll (tf2's `setRPY`); Segway does not document the
order. Near level it barely matters (0.08 degree of tilt at 10 degrees of pitch and 5 of roll).
`head.imu=false` turns both topics off and stops the head queries.

### Diagnostics and battery

Once a second (`LoomoDiagnostics.kt`), the app publishes:

- `/diagnostics` (`diagnostic_msgs/DiagnosticArray`), the standard topic. It carries four statuses
  (and the three audio statuses, see Audio),
  all with `hardware_id` `loomo` and a name starting with `loomo: `, so an aggregator can group
  them. The levels are in `LoomoStatus.kt`.

  | Status | Source | Levels |
  |---|---|---|
  | `loomo: Battery` | `Base.getRobotPower()` (percent) | OK at 20 % or more, WARN below 20 %, ERROR below 10 %, STALE without a reading (Base unbound) |
  | `loomo: Head battery` | Android's `ACTION_BATTERY_CHANGED`: the head's own Li-ion cell (one 4.2 V cell, max170xx fuel gauge, bq24192 charger), which the base keeps charged. It is not the base's battery | ERROR on a bad health (overheat, dead, over voltage, failure) or below 10 %; WARN when cold, below 20 %, at 45 °C or more, or without external power. Values: voltage, temperature, health, status |
  | `loomo: Base state` | The `RobotState` broadcast of Segway's locomotion service, asked for with `QUERY_STATE` after each of its events (`PUSHING`, `LIFT_UP`, ...) and otherwise every 5 s | ERROR when fallen or stuck; WARN when lifted, pushed or locked; STALE after 30 s without an answer (the answers once stalled for 20 s with nobody touching the robot, 2026-11-24). "Lifted" has not been seen on our Loomo: on 2026-11-24 a lift by the handle (its button stops the balancing) and a push gave a single 3 s "pushed", and the service logged `isLift=false` around it. Which of the two caused it is not known; the timing suggests the lift, so "pushed" may also mean "lifted by the handle". The other flags (spinning, stepped on, rider, the head locks) and the mode (robot or self-balancing vehicle) are values only |
  | `loomo: App` | The app itself | ERROR when Base is unbound (Segway's SDK unbinds a background app); WARN when Sensor or Head is unbound, the clock is not synced, or the Jetson's link report is missing or below 1000 Mb/s. Values: the clock offset, the link speed, and the APK's install time on the Loomo's own clock, which can be minutes off (`versionName` is always 1.0) |

- `/loomo/battery` (`sensor_msgs/BatteryState`, `location` `base`): `percentage` (0-1) and
  `present`. The SDK gives no voltage, current, temperature, capacity or charging state, so those
  fields are NaN or unknown. On 2026-11-24 `Sensor.CHARGE_STATUS` returned an empty list both on
  battery and on the charger, and Segway's `com.segway.robot.action.BATTERY_CHANGED` broadcast
  carried only `CURRENT_POWER`, the same percentage.
  The reading stops whenever the app is not on screen: Segway's SDK unbinds a background app, so
  `loomo: Battery` goes STALE, `percentage` is NaN and `present` is false (the battery is still
  there). `/loomo/head_battery` is not affected.
- `/loomo/head_battery` (`sensor_msgs/BatteryState`, `location` `head`): the head's cell from
  Android, with `percentage`, `voltage`, `temperature`, `power_supply_status` and
  `power_supply_health`. It is not under `/loomo/head/`, which holds the head's commands.

Messages are stamped on the Jetson's clock once the clock sync is ready, and with zero before. Unlike
the sensor topics, they are published even when the sync is down. Nothing here commands the robot.

### Audio

The app plays audio from ROS on the Loomo's speaker, says text with Segway's text to speech, and
publishes the raw microphone array (all the time), one of its microphones as mono, and the five
microphones with the speaker's echo removed. Topic names and types follow ros-drivers
[audio_common](https://github.com/ros-drivers/audio_common) (`audio_common_msgs`), so the stock
`audio_capture` and `audio_play` nodes only need the namespace (`/loomo/speaker`, `/loomo/mic`).
The code is in `app/src/main/java/com/autom8ed/lr2/audio/`; the logic is unit-tested on the JVM.
The old `/loomo/bark` topic is gone.

| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `/loomo/speaker/audio` | `audio_common_msgs/AudioData` | to the app | PCM, interleaved signed 16-bit little-endian, in chunks of any size |
| `/loomo/speaker/audio_info` | `audio_common_msgs/AudioInfo` | to the app | The format. Only `coding_format` `wave` with `sample_format` `S16LE`, 8-48 kHz, mono or stereo plays; anything else is refused (its audio dropped and counted, `loomo: Speaker` ERROR). Without one the app assumes 16 kHz mono |
| `/loomo/speaker/say` | `std_msgs/String` | to the app | Said with Segway's TTS (`Speaker.speak`); an empty string stops the speech |
| `/loomo/speaker/volume` | `std_msgs/Float32` | to the app | The speaker volume, 0.0 to 1.0 of Android's music stream; values outside are clamped, NaN is ignored |
| `/loomo/mic/array/audio` | `audio_common_msgs/AudioData` | from the app | The raw microphone array: 6 channels, interleaved S16LE in the array's channel order 0..5, 16 kHz, 512 frames per chunk (32 ms, 6 KB) |
| `/loomo/mic/array/audio_stamped` | `audio_common_msgs/AudioDataStamped` | from the app | The same chunks, `frame_id` `loomo_mic`, stamped with the capture time of the first sample on the Jetson's clock; the same stamp as the mono chunk with the same samples |
| `/loomo/mic/array/audio_info` | `audio_common_msgs/AudioInfo` | from the app | `wave`, `S16LE`, 6 channels, 16000 Hz, bitrate 1536000; every 5 s and transient local (depth 1) as `audio_capture` does |
| `/loomo/mic/audio` | `audio_common_msgs/AudioData` | from the app | One channel of the array (`audio.mic.mono_channel`, default 3) as mono S16LE, 512 samples per chunk (32 ms at 16 kHz) |
| `/loomo/mic/audio_stamped` | `audio_common_msgs/AudioDataStamped` | from the app | The same chunks, `frame_id` `loomo_mic`, stamped with the capture time of the first sample on the Jetson's clock |
| `/loomo/mic/audio_info` | `audio_common_msgs/AudioInfo` | from the app | `wave`, `S16LE`, 1 channel, 16000 Hz; every 5 s and transient local (depth 1) |
| `/loomo/mic/clean/audio` | `audio_common_msgs/AudioData` | from the app | The five microphones after echo cancellation (`audio.mic.aec`, default on): 5 channels, interleaved S16LE in the order array ch0, ch1, ch2, ch3, ch4 (channel 5, the speaker reference, is dropped), 16 kHz, 512 frames per chunk (32 ms, 5 KB) |
| `/loomo/mic/clean/audio_stamped` | `audio_common_msgs/AudioDataStamped` | from the app | The same chunks, `frame_id` `loomo_mic`; each holds the same instants as an array chunk and carries that chunk's stamp, unchanged |
| `/loomo/mic/clean/audio_info` | `audio_common_msgs/AudioInfo` | from the app | `wave`, `S16LE`, 5 channels, 16000 Hz, bitrate 1280000; every 5 s and transient local (depth 1) |

The `/loomo/speaker/*` topics make the robot emit sound: they are inputs, like the head and wheel
commands. All audio topics are RELIABLE, keep-last 50 for the audio, keep-last 1 for the volume.

**Speaker.** The subscription only queues the chunk. A writer thread feeds an `AudioTrack`
(`MODE_STREAM`, `STREAM_MUSIC`, so Android mixes it with the TTS). The queue holds 500 ms; when it
overflows, the oldest audio is dropped and counted. Silence counts as no data: a chunk whose samples
are all within `audio.speaker.silence_threshold` of zero (default 0, only exact zeros). This
matters because `audio_capture` on an ALSA loopback publishes zeros all the time while nothing plays
(~10 ms chunks, 320 bytes at 16 kHz mono). While paused, silent chunks are dropped, not queued.
Playback starts once 100 ms are held from the first non-silent chunk on (or that chunk has waited
100 ms, so a short sound plays). The track is paused and flushed after 300 ms of silence, or 300 ms
after the written audio ran out with nothing new. Nothing assumes a chunk size. An underrun is a chunk arriving after the audio written so far
should have finished (more than 20 ms late); the end of a sound is not one.

Android's first playback after the Loomo boots stalls for over a second, longer than the queue holds
(measured 2026-12-23: 1.1 s of a 1.55 s sentence lost). So when the app starts, it plays digital
silence until the output runs (`speaker warm-up` in logcat, with the time it took).

**Volume.** `/loomo/speaker/volume` sets Android's stream volume (`AudioManager.setStreamVolume`,
no UI flag) to the fraction of `getStreamMaxVolume`, rounded half up (15 steps on stock Android
5.1, so 0.5 is 8 of 15). It sets `STREAM_MUSIC`, which the speaker's `AudioTrack` plays on. Segway's
TTS plays in Segway's own speech service; the speech SDK is only a binder client and does not say
which stream that service uses, so `STREAM_MUSIC` is assumed for it too. `setStreamVolume` needs no
permission for that stream. The volume holds until the next message or until something else on
the robot changes it; `audio.speaker.volume` sets one at start (absent or empty leaves the system
volume alone). The value is read back from Android every diagnostics tick into the `loomo: Speaker`
status (`volume`, `volume_index`, `volume_max`, `volume_stream`); there is no separate state topic.
No ROS standard covers a device volume: `audio_common_msgs` has only `AudioData`,
`AudioDataStamped` and `AudioInfo`, none with a volume; `sound_play`'s `SoundRequest` carries a
volume (0..1), but for one sound it plays itself, not for the device; no REP defines one. So the
topic is a bare `std_msgs/Float32` with the same 0..1 scale as `SoundRequest`.

**Microphone.** Segway's voice service records the raw array only for the system user
(`IRecognizer.startMicArrayRecording`). A second, tiny app, the mic-array helper
(`com.autom8ed.lr2.mic`, module `mic`), runs as the system user (`android:sharedUserId
"android.uid.system"`), binds the voice service directly, records while a client is registered,
and passes the raw buffers on over AIDL (`IMicArray`, `IMicArrayListener`). It only answers the
bridge app's package. The bridge app binds it by explicit intent, decodes the buffers
(`MicArrayDecoder`) and publishes them; it binds again every 2 s while the helper is missing or
has died, and the helper binds the voice service again when that dies, and restarts a recording
that stalls for 3 s.

**Versions.** The two apps are installed together but versioned apart: the interface has a
protocol version (`IMicArray.PROTOCOL_VERSION`, defined once in the AIDL both modules build
from), and the apps' own versions do not matter. Right after binding, the bridge calls
`protocolVersion()`, the interface's first method, which keeps the same transaction code in every
version. It registers only when the helper answers the bridge's own number. Otherwise (another
number, no such method, or an exception) it unbinds, reports the mismatch and asks again every
30 s, or at once when the helper's package is installed, replaced or removed. Bump the protocol
only for an incompatible change of the interface or the data format; new methods go at the end
and need no bump. The helper's `versionCode` and `versionName` (now `1.0 (protocol 1)`) are its
own and change by hand only when the helper changes, so most bridge releases leave the installed
helper as it is. Every failure with the helper (missing, refused, mismatched or dead) stays in the
microphone: the cameras, odometry, speaker and text to speech carry on.

The stream, as measured on the robot (2026-12-17): buffers of 9216 bytes, about 42 a second
(386 kB/s). Little-endian 32-bit words, 6 per frame, 16 kHz. In each word byte 0 is `0x00`, the
low nibble of byte 1 is the channel tag (0 to 5, in order) and bits 12 to 31 are a signed 20-bit
sample. The first ~3700 words after a start are junk (zeros, `0x40`). The decoder locks after two
whole frames with the tags in order, drops a partial frame and locks again whenever the order
breaks (counted as a resync), and keeps the top 16 bits of each sample (`word >> 16`). In a room,
channels 0 to 4 are live microphones (RMS ~12000 in 20-bit units; a loud clap clips at ±2^19);
channel 5 is nearly silent (RMS ~67), probably a reference. Channel 3 looks like the centre
microphone from the delays of claps, hence the mono default.

Stamps: the helper passes the elapsed-realtime time it received each buffer; the app puts it on
the Loomo's wall clock, subtracts the duration of the audio after each chunk's first sample, and
converts it with the clock sync (see Time stamps). A gap in the helper's buffer sequence drops
the partial chunks, so a chunk never spans a gap.

**Echo cancellation.** The robot hears its own speaker. Array channel 5 carries the speaker's
signal (it leads the microphones' echo by about 1 ms), so the app removes the echo on the robot
with WebRTC's acoustic echo canceller AEC3, from
[webrtc-audio-processing](https://gitlab.freedesktop.org/pulseaudio/webrtc-audio-processing) 2.1
(BSD-3-Clause, the PulseAudio project's standalone build of WebRTC's audio processing). Channel 5
is the render (far end), channels 0 to 4 the capture (near end), processed together
(multi-channel capture) in 10 ms frames at 16 kHz. The high-pass filter is on; noise suppression
and gain control are off, so the level stays the microphones'. The stream delay is set to 0 ms;
AEC3 estimates the echo path itself. The native side is `app/src/main/cpp` (a JNI wrapper,
`EchoCanceller`); `AecFramer` cuts the 512-frame chunks into 160-frame frames and back.

AEC3's output lags its input by 128 frames (8 ms, its internal framing; measured 2026-12-19 by
cross-correlating input and output on a host build of the same wrapper and library). The app drops those frames once, so each clean chunk holds exactly the
samples of one array chunk and carries its stamp. The clean chunk is published when the next
array chunk has arrived: a fixed delay of one chunk (32 ms). Measured on the robot (2026-12-19,
a benchmark of the same library with 5 capture channels and 1 render channel at 16 kHz in 10 ms
frames): 6.5 % of one core. The canceller runs on its own thread (`mic-aec`, audio priority),
never on the binder thread; it holds up to 32 chunks (1 s), and drops new chunks beyond that
(counted, and the framing starts afresh). If the library does not load or the canceller refuses
the format, the clean topics are not created and the raw ones carry on (`loomo: Microphone` WARN,
`Echo canceller unavailable (...)`).

The library is built for the Loomo's Atom x7-Z8750, which has SSE4.2 but no AVX: with
`-march=x86-64 -msse4.2 -mpopcnt -mno-avx -mno-avx2`, and with its AVX2 run-time dispatch patched
out (`webrtc-apm/drop-avx2-dispatch.cmake`; the `*_avx2.cc` files are still compiled but never
called). `objdump -d` of the library shows `ymm` registers only in functions named `*AVX2`/`*Avx2`,
and no VEX-encoded instruction anywhere else.

**The helper's install.** Only an APK signed with the platform key installs as the system user.
The Loomo's firmware is signed with AOSP's public platform test key (certificate SHA-256
`c8a2e9bccf597c2fb6dc66bee293fc13f2fc47ec77bc6b2b0d52c11f51192ab8`). No key is in this
repository: put `platform.pk8` and `platform.x509.pem` from AOSP's
`build/make/target/product/security` in `~/.local/share/aosp-testkey/` (or pass
`-PaospTestKeyDir=<dir>`), then

```
./gradlew :mic:platformSignRelease     # build/outputs/apk/release/mic-platform.apk
adb install -r mic/build/outputs/apk/release/mic-platform.apk
```

The task signs with apksigner (v1 and v2) and fails if the result is not signed with that
certificate. CI builds and signs it the same way and attaches `loomo-mic-helper-<tag>.apk` to each
release next to the bridge's APK; the two are deployed as one unit. Without the helper the app
runs as before, minus the microphone (`loomo: Microphone` ERROR, `Mic helper not installed
(com.autom8ed.lr2.mic)`).

**Diagnostics.** Three more statuses on `/diagnostics`, each message with the reading and the
threshold, for example `Underruns 3 in 10 s (WARN above 0)`:

| Status | Levels |
|---|---|
| `loomo: Speaker` | ERROR for a refused format or an `AudioTrack` failure; WARN for underruns or dropped chunks in the last 10 s, or when the volume could not be set. Values: format, queue, counts, the volume (`volume` 0..1, `volume_index` of `volume_max`, `volume_stream`) |
| `loomo: Microphone` | ERROR when the mic-array helper is not installed, speaks another protocol (`Mic helper protocol 2, the bridge needs 1`), is not bound or refuses to register the app; WARN when the raw stream arrives below 90 % of 384 KB/s (judged over at least 2 s), or for resyncs, lost helper buffers or dropped partial chunks in the last 10 s; WARN when the echo canceller is unavailable, refuses frames, drops chunks in the last 10 s, or takes more than 50 % of a core. Values: helper state and its own report, `helper_installed`, `helper_protocol`, `bridge_protocol`, `helper_version_name`, rates, counts; the echo canceller's `aec` (`on`, `off`, `unavailable` with `aec_error`), `aec_ms_per_chunk_mean`, `aec_ms_per_chunk_max` and `aec_percent_of_core` (thread CPU time over the last 10 s), `aec_chunks`, `aec_errors_10s`, `aec_dropped_chunks_10s`, and AEC3's own estimates `aec_erl_db`, `aec_erle_db` and `aec_delay_ms` once it has them |
| `loomo: Text to speech` | ERROR when the speech service is unbound; WARN for errors in the last 10 s |

`StreamStats` adds an `audio speaker ...` and an `audio mic ...` line with the cumulative counts.

### Configuration

Settings are read once at start-up from `bridge.properties` in the app's external files
directory, then overridden by the extras of the starting intent. The effective values are logged
under `BridgeConfig`.

```
adb push bridge.properties /sdcard/Android/data/com.autom8ed.lr2/files/bridge.properties
adb shell am start -n com.autom8ed.lr2/.MainActivity --es colour.raw true   # one-off override
```

The file lives in the app's own directory, so Android deletes it when the app is uninstalled, for
example when an APK signed with a different key can only be installed after an uninstall. Push it
again after such an install, and check the `BridgeConfig` lines in logcat.

| Key | Default | Meaning |
|---|---|---|
| `depth.enabled`, `colour.enabled`, `fisheye.enabled` | `true` | run the stream |
| `depth.raw`, `fisheye.raw` | `true` | publish the raw `sensor_msgs/Image` |
| `colour.raw` | `false` | raw colour is 1.2 MB per frame (37 MB/s at 30 fps); the USB 2.0 link cannot carry it next to depth and fisheye |
| `colour.h264` | `true` | the H.264 stream (hardware encoder, 4 Mbit/s, I-frame every second) |
| `queue.depth` | `8` | frames of jitter a worker may fall behind before frames are dropped |
| `stats.tagFrameNum` | `true` | frame number in the stamp, see above |
| `stats.periodS` | `5` | seconds between `StreamStats` lines |
| `clock.sync` | `true` | stamp on the Jetson's clock (see Time stamps); `false` keeps the Loomo's own clock, as before |
| `clock.server` | `10.0.0.1` | the SNTP server to measure against |
| `odom.twist` | `pose_diff` | `/loomo/odom` twist from the Pose2D difference over `odom.twist_window_s` (see TF, odometry and joint states); `sdk` publishes the SDK's low-pass filtered velocities, as before |
| `odom.twist_window_s` | `0.25` | the `pose_diff` window in seconds, 0.05 to 0.5 |
| `head.imu` | `false` | publish `/loomo/head/world_imu` and `/loomo/head/joint_roll` (Segway's HEAD_WORLD_IMU and HEAD_JOINT_ROLL). Off by default: they carry no head measurement (see Head attitude) |
| `tf.odom` | `false` | publish `loomo_odom -> base_odom` (the Pose2D odometry) on `/tf`. Off by default: an odometry filter on the ROS side fuses `/loomo/odom` and owns `base_odom`'s parent (a frame has only one). Set `true` when nothing else publishes it |
| `tilt.roll_offset_deg` | `0.0` | the base's roll on a level floor, in degrees, ROS sign (positive right side down); subtracted from the roll in `base_odom -> base_link` so a level base reads 0 (see TF, odometry and joint states). -5 to 5 |
| `tilt.pitch_offset_deg` | `0.0` | the same for the pitch (positive nose down) |
| `tilt.log` | `false` | publish `/loomo/tilt/raw` and log tilt-calibration sessions to `tilt_sessions.jsonl` (see Tilt calibration logging) |
| `tilt.log_settle_s` | `10` | seconds the robot must stay still before a session averages, 1 to 600 |
| `tilt.log_window_s` | `60` | seconds each session averages, 5 to 3600 |
| `dds.priority` | `true` | load `assets/fastdds_profiles.xml`: TF, `/loomo/odom`, `/loomo/joint_states` and the two head topics get their own Fast DDS sender thread instead of queueing behind the raw images (#17), and the `/loomo/mic/*` topics another; `false` runs with Fast DDS defaults |
| `audio.speaker.enabled` | `true` | play `/loomo/speaker/audio` (see Audio) |
| `audio.speaker.silence_threshold` | `0` | a speaker chunk whose samples are all within this of zero is silence and pauses the speaker like no data; 0 to 32767 |
| `audio.speaker.volume` | empty | the speaker volume set at start, 0.0 to 1.0 (see Volume); empty leaves the system volume alone |
| `audio.tts.enabled` | `true` | say `/loomo/speaker/say` with Segway's TTS |
| `audio.mic.enabled` | `true` | publish the microphone array and its mono channel (needs the mic-array helper, see Audio) |
| `audio.mic.mono_channel` | `3` | the array channel published on `/loomo/mic/audio`, 0 to 5 |
| `audio.mic.aec` | `true` | also publish the five microphones with the speaker's echo removed, on `/loomo/mic/clean/*` |

## Preservation
The Loomo was discontinued at some point between 2019 and 2024. For now, the SDK documentation is still available [here](https://developer.segwayrobotics.com/developer/documents/segway-robots-sdk.html), and the SDK libraries can still be downloaded from the online Maven repositories.

I'm partially working on this project as a preservation effort, since I have some concerns:
- This SDK documentation could get pulled at anytime. I now have a backup, and can look into hosting solutions if the Segway site goes down.
- The SDK libraries are hosted on JCenter, which has been [deprecated in read-only mode since 2021](https://developer.android.com/build/jcenter-migration). I have a backup of all the SDK libraries, and can re-host them if needed.
## License
The project's own code is licensed under the [MIT License](LICENSE).

The third-party components in this repository are not covered by that license. They keep their own licenses:

| Path | What | License |
|---|---|---|
| `deps/localmaven/com/segway/robot/` | Segway Loomo SDK libraries (`basesdk`, `basic-class`, `headsdk`, `sdkbase`, `sensorsdk`, `speech-sdk`, `support-lib`, `visionsdk`), a copy of the Maven artifacts | Apache License 2.0, as declared in each artifact's POM |
| `app/src/main/java/com/autom8ed/lr2/Head.java`, `app/src/main/java/com/autom8ed/lr2/RobotHeadManager.java` | Copied from the Segway `headsdk` sources (`com.segway.robot.sdk.locomotion.head`) and modified: moved to this package and adapted for this app | Apache License 2.0 (from `headsdk`) |
| `deps/rclandroid/rclandroid-release.aar` | Prebuilt [ros2_java](https://github.com/skalldri/ros2_java) for Android x86_64: ROS 2 client libraries and messages, Fast DDS, Fast CDR, the LLVM `libc++`, Google Benchmark, Apache Commons Lang | Apache License 2.0 (`libc++`: Apache 2.0 with LLVM exception) |
| (inside the same AAR) | `spdlog`, `libyaml` | MIT |
| `gradle/wrapper/`, `gradlew`, `gradlew.bat` | Gradle wrapper | Apache License 2.0 |
| `app/src/main/res/mipmap-*/ic_launcher*.webp` | Android Studio default launcher icons | Apache License 2.0 |
