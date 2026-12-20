package com.autom8ed.lr2

import android.content.Context
import android.os.SystemClock
import android.util.Log
import org.ros2.rcljava.publisher.Publisher
import java.io.File
import java.io.FileWriter

/**
 * Tilt-calibration logging (BridgeConfig `tilt.log`, off by default): data to tell whether the
 * base's tilt offset changes between boots (Segway's software) or with the robot's state
 * (mechanics: tyre pressure, head position, the spot it stands on).
 *
 * While on, for every new BASE_IMU sample it:
 *  - publishes `/loomo/tilt/raw` (geometry_msgs/Vector3Stamped, frame base_link): x = roll and
 *    y = pitch in radians, corrected for scale and sign (BaseTilt) but WITHOUT the configured
 *    TiltOffset, z = 0. A Jetson can record it next to a reference IMU;
 *  - feeds a TiltSession, which averages the tilt while the robot balances in place.
 * Each completed session is logged under the tag "TiltCal" and appended as one JSON line to
 * `tilt_sessions.jsonl` in the app's external files directory, with the boot id, so the file
 * collects one record per session across reboots:
 *
 *   adb pull /sdcard/Android/data/com.autom8ed.lr2/files/tilt_sessions.jsonl
 *
 * tools/tilt_calibration/ analyses the file. Nothing here commands the robot or changes what the
 * rest of the app publishes. Called only from TfPublisher's tf-publisher thread.
 */
class TiltCalibrationLogger(ctx: Context, node: RosNode, config: BridgeConfig) {
    private val mPublisher: Publisher<geometry_msgs.msg.Vector3Stamped> =
        node.node.createPublisher(geometry_msgs.msg.Vector3Stamped::class.java, TOPIC)
    private val mSession = TiltSession(
        settleUs = (config.tiltLogSettleS * 1e6).toLong(),
        windowUs = (config.tiltLogWindowS * 1e6).toLong(),
    )
    private val mFile: File? = ctx.getExternalFilesDir(null)?.let { File(it, FILE_NAME) }
    private val mBootId: String = readBootId()
    private val mOffset: TiltOffset = config.tiltOffset
    private val mAppStartElapsedMs: Long = SystemClock.elapsedRealtime()
    @Volatile private var mPublished = 0L
    @Volatile private var mWriteFailures = 0L

    init {
        Log.i(TAG, "tilt.log on: settle ${config.tiltLogSettleS} s, window ${config.tiltLogWindowS} s, " +
            "boot_id=$mBootId, file=${mFile?.path ?: "none (no external files dir)"}")
    }

    /**
     * One new BASE_IMU sample ([sdkPitch], [sdkRoll] = floatData[0], [1]) at [timestampUs] on the
     * Loomo's clock, already converted to [stamp] on the Jetson's clock, with the latest Pose2D.
     */
    fun onBaseImu(
        sdkPitch: Float, sdkRoll: Float, timestampUs: Long, stamp: builtin_interfaces.msg.Time,
        poseX: Double, poseY: Double, poseTheta: Double,
    ) {
        val msg = geometry_msgs.msg.Vector3Stamped()
        msg.header.setFrameId(TfPublisherConstants.BASE_LINK)
        msg.header.stamp.sec = stamp.sec
        msg.header.stamp.nanosec = stamp.nanosec
        msg.vector.setX(BaseTilt.rollRad(sdkRoll))
        msg.vector.setY(BaseTilt.pitchRad(sdkPitch))
        msg.vector.setZ(0.0)
        mPublisher.publish(msg)
        mPublished++

        val summary = mSession.addSample(timestampUs, sdkPitch, sdkRoll, poseX, poseY, poseTheta) ?: return
        Log.i(TAG, summary.toLogLine())
        append(summary)
    }

    /** One fragment for TfPublisher's StatsReporter line. */
    fun statsLine(): String =
        "tilt_log phase=${mSession.phase} sessions=${mSession.completed} " +
            "interruptions=${mSession.totalInterruptions} published=$mPublished write_failures=$mWriteFailures"

    private fun append(summary: TiltSession.Summary) {
        val file = mFile ?: return
        val context = linkedMapOf<String, Any?>(
            "boot_id" to mBootId,
            "uptime_s" to SystemClock.elapsedRealtime() / 1000.0,
            "app_uptime_s" to (SystemClock.elapsedRealtime() - mAppStartElapsedMs) / 1000.0,
            // The Loomo's own wall clock: it can be minutes off (see TimeSync), so it only orders records.
            "loomo_wall_ms" to System.currentTimeMillis(),
            "configured_roll_offset_deg" to mOffset.rollDeg,
            "configured_pitch_offset_deg" to mOffset.pitchDeg,
        )
        try {
            FileWriter(file, true).use { it.write(summary.toJson(context) + "\n") }
        } catch (e: Exception) {
            mWriteFailures++
            Log.e(TAG, "could not append to ${file.path}", e)
        }
    }

    companion object {
        const val TAG = "TiltCal"
        const val TOPIC = "/loomo/tilt/raw"
        const val FILE_NAME = "tilt_sessions.jsonl"

        /** The kernel's id for this boot, so records from one boot can be grouped; "unknown" if unreadable. */
        private fun readBootId(): String = try {
            File("/proc/sys/kernel/random/boot_id").readText().trim().ifEmpty { "unknown" }
        } catch (e: Exception) {
            "unknown"
        }
    }
}
