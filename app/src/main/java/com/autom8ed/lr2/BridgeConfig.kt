package com.autom8ed.lr2

import android.content.Context
import android.content.Intent
import android.util.Log
import java.io.File
import java.io.FileInputStream
import java.util.Properties

/**
 * Runtime configuration of the bridge, read once at start-up.
 *
 * Sources, later ones overriding earlier ones:
 *  1. the compiled defaults below;
 *  2. `bridge.properties` in the app's external files directory
 *     (`/sdcard/Android/data/com.autom8ed.lr2/files/bridge.properties`, which `adb push` can
 *     write without any permission);
 *  3. the extras of the Intent that started the activity, for one-off experiments:
 *     `am start -n com.autom8ed.lr2/.MainActivity --es colour.raw true`.
 * The boot receiver starts the activity without extras, so a persistent change goes in the file.
 * The effective configuration is logged under the tag "BridgeConfig".
 *
 * Keys (all optional):
 *  - `depth.enabled`, `colour.enabled`, `fisheye.enabled`: run the stream at all (default true).
 *  - `depth.raw`, `colour.raw`, `fisheye.raw`: publish the raw sensor_msgs/Image (defaults
 *    true, false, true). Raw colour is 1.2 MB per frame, 37 MB/s at 30 fps, which the USB 2.0
 *    link cannot carry next to depth and fisheye; colour leaves the robot as H.264.
 *  - `colour.h264`: publish the H.264 stream (default true). Only the colour camera has one.
 *  - `queue.depth`: frames of jitter a worker may fall behind before frames are dropped and
 *    counted (default 8).
 *  - `stats.tagFrameNum`: carry `frameNum % 1000` in the low digits of header.stamp.nanosec
 *    so the receiver can check for gaps (default true); see FrameStamp.
 *  - `stats.periodS`: seconds between StreamStats report lines (default 5).
 *  - `dds.priority`: load the Fast DDS profile (assets/fastdds_profiles.xml) that sends TF,
 *    odometry, joint states and the head topics ahead of the camera images (default true); see
 *    FastDdsProfile.
 *  - `clock.sync`: stamp messages on the Jetson's clock, measured with SNTP (default true); see
 *    TimeSync. Off, stamps are the Loomo's own clock, which ran ~652 s ahead of the Jetson's.
 *  - `clock.server`: the time server to measure against (default 10.0.0.1, the Jetson's
 *    `loomo-sntp` responder on the Loomo link).
 *  - `odom.twist`: where /loomo/odom's twist comes from: `pose_diff` (default), the Pose2D
 *    difference over `odom.twist_window_s`, or `sdk`, the SDK's low-pass filtered velocities;
 *    see PoseDiffTwist.
 *  - `odom.twist_window_s`: the pose_diff window in seconds (default 0.25, 0.05..0.5).
 *  - `tf.odom`: publish loomo_odom -> base_odom (the Pose2D odometry) on /tf (default false). Off,
 *    an odometry filter on the ROS side owns base_odom's parent (a frame can have only one) and
 *    fuses /loomo/odom. Set it to true when nothing else publishes that transform. /loomo/odom
 *    and the rest of the TF (base_odom -> base_link, the head and the sensors) are published
 *    either way.
 *  - `head.imu`: publish Segway's HEAD_WORLD_IMU (/loomo/head/world_imu) and HEAD_JOINT_ROLL
 *    (/loomo/head/joint_roll) (default false). They are not head measurements: the pitch is the
 *    base's plus the head joint, the roll a constant, the yaw zero (see HeadAttitude).
 *  - `tilt.roll_offset_deg`, `tilt.pitch_offset_deg`: a constant error of the base's roll and
 *    pitch, in degrees with the ROS signs, subtracted before base_odom -> base_link is published,
 *    so a level base reads 0 (default 0, -5..5). Set them to what the app reads on a level floor;
 *    see TiltOffset.
 *  - `tilt.log`: tilt-calibration logging (default false): publish /loomo/tilt/raw (the base's
 *    roll and pitch without the offsets above) and average the tilt in sessions while the robot
 *    balances in place, appending each to tilt_sessions.jsonl; see TiltCalibrationLogger.
 *  - `tilt.log_settle_s`: seconds the robot must stay in place before a session starts averaging
 *    (default 10, 1..600).
 *  - `tilt.log_window_s`: seconds each session averages (default 60, 5..3600).
 *  - `audio.speaker.enabled`: play /loomo/speaker/audio on the speaker (default true); see
 *    audio.SpeakerStream.
 *  - `audio.speaker.silence_threshold`: a speaker chunk whose samples are all within this of
 *    zero is silence, which pauses the speaker like no data (default 0: only exact zeros;
 *    0..32767); see audio.SilenceDetector.
 *  - `audio.speaker.volume`: the speaker volume set at start, 0.0..1.0 of Android's music stream
 *    (default empty: the system volume is left alone); /loomo/speaker/volume changes it later. See
 *    audio.SpeakerVolume.
 *  - `audio.tts.enabled`: say /loomo/speaker/say with Segway's text to speech (default true); see
 *    audio.SdkTts.
 *  - `audio.mic.enabled`: publish the microphone array and one channel of it as mono, from the
 *    mic-array helper app (default true); see audio.MicStream.
 *  - `audio.mic.mono_channel`: the array channel published as mono on /loomo/mic/audio (default
 *    3, the centre microphone by the clap delays measured 2026-12-17; 0..5).
 *  - `audio.mic.aec`: also publish the five microphones with the speaker's echo removed, on
 *    /loomo/mic/clean/ (default true); see audio.EchoCanceller.
 */
class BridgeConfig private constructor(private val values: Map<String, String>, private val sources: String) {

    class Stream(val name: String, val enabled: Boolean, val raw: Boolean, val h264: Boolean) {
        override fun toString() = "$name(enabled=$enabled raw=$raw h264=$h264)"
    }

    val depth = stream("depth", raw = true, h264 = false)
    val colour = stream("colour", raw = false, h264 = true)
    val fisheye = stream("fisheye", raw = true, h264 = false)
    val queueDepth = int("queue.depth", 8, min = 1)
    val tagFrameNum = bool("stats.tagFrameNum", true)
    val statsPeriodS = int("stats.periodS", 5, min = 1)
    val ddsPriority = bool("dds.priority", true)
    val clockSync = bool("clock.sync", true)
    val clockServer = values["clock.server"]?.trim()?.takeIf { it.isNotEmpty() } ?: "10.0.0.1"
    val odomTwistPoseDiff = choice("odom.twist", listOf("pose_diff", "sdk"), "pose_diff") == "pose_diff"
    val odomTwistWindowS = double("odom.twist_window_s", 0.25, min = 0.05, max = 0.5)
    val tfOdom = bool("tf.odom", false)
    val headImu = bool("head.imu", false)
    val tiltOffset = TiltOffset(
        rollDeg = double("tilt.roll_offset_deg", 0.0, min = -TiltOffset.MAX_DEG, max = TiltOffset.MAX_DEG),
        pitchDeg = double("tilt.pitch_offset_deg", 0.0, min = -TiltOffset.MAX_DEG, max = TiltOffset.MAX_DEG)
    )
    val tiltLog = bool("tilt.log", false)
    val tiltLogSettleS = double("tilt.log_settle_s", 10.0, min = 1.0, max = 600.0)
    val tiltLogWindowS = double("tilt.log_window_s", 60.0, min = 5.0, max = 3600.0)

    val audioSpeaker = bool("audio.speaker.enabled", true)
    val speakerSilenceThreshold = int("audio.speaker.silence_threshold", 0, min = 0, max = 32767)
    val speakerVolume = optionalDouble("audio.speaker.volume", min = 0.0, max = 1.0)
    val audioTts = bool("audio.tts.enabled", true)
    val audioMic = bool("audio.mic.enabled", true)
    val micMonoChannel = int("audio.mic.mono_channel", 3, min = 0, max = 5)
    val micAec = bool("audio.mic.aec", true)

    private fun stream(name: String, raw: Boolean, h264: Boolean) = Stream(
        name,
        enabled = bool("$name.enabled", true),
        raw = bool("$name.raw", raw),
        h264 = bool("$name.h264", h264)
    )

    private fun bool(key: String, default: Boolean): Boolean {
        val v = values[key]?.trim()?.lowercase() ?: return default
        return when (v) {
            "true", "1", "yes", "on" -> true
            "false", "0", "no", "off" -> false
            else -> {
                Log.e(TAG, "$key=\"$v\" is not a boolean; using $default")
                default
            }
        }
    }

    private fun int(key: String, default: Int, min: Int, max: Int = Int.MAX_VALUE): Int {
        val v = values[key]?.trim() ?: return default
        val n = v.toIntOrNull()
        if (n == null || n < min || n > max) {
            val range = if (max == Int.MAX_VALUE) ">= $min" else "in $min..$max"
            Log.e(TAG, "$key=\"$v\" is not an integer $range; using $default")
            return default
        }
        return n
    }

    private fun choice(key: String, allowed: List<String>, default: String): String {
        val v = values[key]?.trim()?.lowercase() ?: return default
        if (v !in allowed) {
            Log.e(TAG, "$key=\"$v\" is not one of $allowed; using $default")
            return default
        }
        return v
    }

    private fun double(key: String, default: Double, min: Double, max: Double): Double {
        val v = values[key]?.trim() ?: return default
        val d = v.toDoubleOrNull()
        if (d == null || d < min || d > max) {
            Log.e(TAG, "$key=\"$v\" is not a number in $min..$max; using $default")
            return default
        }
        return d
    }

    /** Null when the key is absent or empty, or not a number in [min]..[max] (logged). */
    private fun optionalDouble(key: String, min: Double, max: Double): Double? {
        val v = values[key]?.trim()?.takeIf { it.isNotEmpty() } ?: return null
        val d = v.toDoubleOrNull()
        if (d == null || d.isNaN() || d < min || d > max) {
            Log.e(TAG, "$key=\"$v\" is not a number in $min..$max; ignored")
            return null
        }
        return d
    }

    fun log() {
        Log.i(TAG, "sources: $sources")
        Log.i(TAG, "streams: $depth $colour $fisheye")
        Log.i(TAG, "queue.depth=$queueDepth stats.tagFrameNum=$tagFrameNum stats.periodS=$statsPeriodS dds.priority=$ddsPriority clock.sync=$clockSync clock.server=$clockServer")
        Log.i(TAG, "odom.twist=${if (odomTwistPoseDiff) "pose_diff" else "sdk"} odom.twist_window_s=$odomTwistWindowS tf.odom=$tfOdom head.imu=$headImu")
        Log.i(TAG, "$tiltOffset")
        Log.i(TAG, "audio.speaker.enabled=$audioSpeaker audio.speaker.silence_threshold=$speakerSilenceThreshold " +
            "audio.speaker.volume=${speakerVolume ?: "(system)"} audio.tts.enabled=$audioTts audio.mic.enabled=$audioMic " +
            "audio.mic.mono_channel=$micMonoChannel audio.mic.aec=$micAec")
        Log.i(TAG, "tilt.log=$tiltLog tilt.log_settle_s=$tiltLogSettleS tilt.log_window_s=$tiltLogWindowS")
        for (k in values.keys.sorted()) {
            if (k !in KNOWN_KEYS) Log.w(TAG, "unknown key \"$k\" ignored")
        }
    }

    companion object {
        const val TAG = "BridgeConfig"
        const val FILE_NAME = "bridge.properties"
        private val KNOWN_KEYS = setOf(
            "depth.enabled", "depth.raw", "depth.h264",
            "colour.enabled", "colour.raw", "colour.h264",
            "fisheye.enabled", "fisheye.raw", "fisheye.h264",
            "queue.depth", "stats.tagFrameNum", "stats.periodS", "dds.priority",
            "clock.sync", "clock.server", "odom.twist", "odom.twist_window_s", "tf.odom", "head.imu",
            "tilt.roll_offset_deg", "tilt.pitch_offset_deg",
            "tilt.log", "tilt.log_settle_s", "tilt.log_window_s",
            "audio.speaker.enabled", "audio.speaker.silence_threshold", "audio.speaker.volume", "audio.tts.enabled", "audio.mic.enabled",
            "audio.mic.mono_channel", "audio.mic.aec"
        )

        fun load(context: Context, intent: Intent?): BridgeConfig {
            val values = HashMap<String, String>()
            val sources = StringBuilder("defaults")

            val dir = context.getExternalFilesDir(null)
            val file = if (dir != null) File(dir, FILE_NAME) else null
            if (file != null && file.isFile) {
                try {
                    val p = Properties()
                    FileInputStream(file).use { p.load(it) }
                    for (name in p.stringPropertyNames()) values[name] = p.getProperty(name)
                    sources.append(", ").append(file.path).append(" (").append(p.size).append(" keys)")
                } catch (e: Exception) {
                    Log.e(TAG, "could not read ${file.path}; ignoring it", e)
                }
            } else {
                sources.append(", no ").append(file?.path ?: FILE_NAME)
            }

            val extras = intent?.extras
            if (extras != null && !extras.isEmpty) {
                var n = 0
                for (k in extras.keySet()) {
                    val v = extras.get(k) ?: continue
                    values[k] = v.toString()
                    n++
                }
                sources.append(", intent extras (").append(n).append(" keys)")
            }

            return BridgeConfig(values, sources.toString())
        }
    }
}
