package com.autom8ed.lr2

import java.util.Locale
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Running count, mean, sample standard deviation and extremes of a stream of values (Welford's
 * method, numerically stable for long sessions).
 */
class RunningStats {
    var count: Long = 0
        private set
    private var mMean = 0.0
    private var mM2 = 0.0
    var min: Double = Double.NaN
        private set
    var max: Double = Double.NaN
        private set

    fun add(x: Double) {
        count++
        val delta = x - mMean
        mMean += delta / count
        mM2 += delta * (x - mMean)
        if (count == 1L) {
            min = x
            max = x
        } else {
            if (x < min) min = x
            if (x > max) max = x
        }
    }

    /** The mean, or NaN before the first value. */
    val mean: Double get() = if (count > 0) mMean else Double.NaN

    /** The sample standard deviation, or NaN with fewer than two values. */
    val std: Double get() = if (count > 1) sqrt(mM2 / (count - 1)) else Double.NaN
}

/**
 * Tilt-calibration sessions (BridgeConfig `tilt.log`): averages the base's tilt while the robot
 * balances in place, so that offsets can be compared between boots, spots and orientations.
 *
 * Each sample is one new BASE_IMU snapshot plus the latest Pose2D. A session runs in two phases:
 *  1. settling: the robot must stay within [stillDistanceM] and [stillYawRad] of the pose where it
 *     came to rest for [settleUs] (the balance controller's sway after a push dies down);
 *  2. collecting: the tilt is averaged for [windowUs] while the robot stays still.
 * Moving away from the rest pose in either phase starts settling again from the new pose and
 * counts an interruption. When a window completes, [addSample] returns the session's [Summary],
 * and the next session starts settling at once, so turning the robot on the spot between sessions
 * (the 180 degree test) needs no restart.
 *
 * The tilt is corrected for scale and sign (BaseTilt) but the configured TiltOffset is NOT
 * subtracted: the sessions measure that offset. Durations use the samples' own SDK timestamps
 * (microseconds of the Loomo's clock); a timestamp that goes backwards restarts settling.
 * Not thread-safe: call from one thread (TfPublisher's tf-publisher thread).
 */
class TiltSession(
    private val settleUs: Long,
    private val windowUs: Long,
    private val stillDistanceM: Double = DEFAULT_STILL_DISTANCE_M,
    private val stillYawRad: Double = DEFAULT_STILL_YAW_RAD,
) {
    enum class Phase { WAITING, SETTLING, COLLECTING }

    /** One completed session. Angles in degrees with the ROS signs (roll right side down positive, pitch nose down positive). */
    class Summary(
        val index: Int,
        val samples: Long,
        val durationS: Double,
        val interruptions: Int,
        val rollDeg: RunningStats,
        val pitchDeg: RunningStats,
        val sdkRollMean: Double,
        val sdkPitchMean: Double,
        val poseX: Double,
        val poseY: Double,
        val poseThetaDeg: Double,
    ) {
        /** One logcat line, key=value pairs. */
        fun toLogLine(): String = String.format(
            Locale.US,
            "tilt_session index=%d samples=%d duration_s=%.1f interruptions=%d " +
                "roll_deg mean=%.3f std=%.3f min=%.3f max=%.3f " +
                "pitch_deg mean=%.3f std=%.3f min=%.3f max=%.3f " +
                "sdk_roll_mean=%.6f sdk_pitch_mean=%.6f pose x=%.3f y=%.3f theta_deg=%.1f",
            index, samples, durationS, interruptions,
            rollDeg.mean, rollDeg.std, rollDeg.min, rollDeg.max,
            pitchDeg.mean, pitchDeg.std, pitchDeg.min, pitchDeg.max,
            sdkRollMean, sdkPitchMean, poseX, poseY, poseThetaDeg
        )

        /**
         * One JSON object (a single line) with the session and the [context] key/values, for
         * appending to a JSON Lines file. String values in [context] are quoted and escaped;
         * numbers and booleans are written as they are.
         */
        fun toJson(context: Map<String, Any?> = emptyMap()): String {
            val sb = StringBuilder("{")
            fun key(k: String) {
                if (sb.length > 1) sb.append(',')
                sb.append('"').append(escape(k)).append("\":")
            }
            fun num(k: String, v: Double) {
                key(k)
                sb.append(if (v.isNaN() || v.isInfinite()) "null" else String.format(Locale.US, "%.6f", v))
            }
            for ((k, v) in context) {
                key(k)
                when (v) {
                    null -> sb.append("null")
                    is Number, is Boolean -> sb.append(v.toString())
                    else -> sb.append('"').append(escape(v.toString())).append('"')
                }
            }
            key("index"); sb.append(index)
            key("samples"); sb.append(samples)
            num("duration_s", durationS)
            key("interruptions"); sb.append(interruptions)
            num("roll_deg_mean", rollDeg.mean); num("roll_deg_std", rollDeg.std)
            num("roll_deg_min", rollDeg.min); num("roll_deg_max", rollDeg.max)
            num("pitch_deg_mean", pitchDeg.mean); num("pitch_deg_std", pitchDeg.std)
            num("pitch_deg_min", pitchDeg.min); num("pitch_deg_max", pitchDeg.max)
            num("sdk_roll_mean", sdkRollMean); num("sdk_pitch_mean", sdkPitchMean)
            num("pose_x", poseX); num("pose_y", poseY); num("pose_theta_deg", poseThetaDeg)
            return sb.append('}').toString()
        }
    }

    var phase: Phase = Phase.WAITING
        private set

    /** Sessions completed so far. */
    var completed: Int = 0
        private set

    /** Times the robot moved during settling or collecting, over all sessions. */
    var totalInterruptions: Int = 0
        private set

    private var mInterruptions = 0
    private var mLastUs = 0L
    private var mPhaseStartUs = 0L
    private var mRestX = 0.0
    private var mRestY = 0.0
    private var mRestTheta = 0.0
    private var mRoll = RunningStats()
    private var mPitch = RunningStats()
    private var mSdkRoll = RunningStats()
    private var mSdkPitch = RunningStats()

    /**
     * Adds one BASE_IMU sample ([sdkPitch], [sdkRoll] as in floatData[0] and [1]) taken at
     * [timestampUs], with the latest Pose2D ([poseX], [poseY] in metres, [poseTheta] in radians).
     * Returns the session's summary when this sample completes a window, else null.
     */
    fun addSample(
        timestampUs: Long, sdkPitch: Float, sdkRoll: Float,
        poseX: Double, poseY: Double, poseTheta: Double,
    ): Summary? {
        if (phase == Phase.WAITING || timestampUs < mLastUs) {
            startSettling(timestampUs, poseX, poseY, poseTheta, interrupted = false)
            mLastUs = timestampUs
            return null
        }
        mLastUs = timestampUs

        if (moved(poseX, poseY, poseTheta)) {
            startSettling(timestampUs, poseX, poseY, poseTheta, interrupted = true)
            return null
        }

        when (phase) {
            Phase.SETTLING -> {
                if (timestampUs - mPhaseStartUs >= settleUs) {
                    phase = Phase.COLLECTING
                    mPhaseStartUs = timestampUs
                    mRoll = RunningStats(); mPitch = RunningStats()
                    mSdkRoll = RunningStats(); mSdkPitch = RunningStats()
                    collect(sdkPitch, sdkRoll)
                }
                return null
            }
            Phase.COLLECTING -> {
                collect(sdkPitch, sdkRoll)
                val elapsed = timestampUs - mPhaseStartUs
                if (elapsed < windowUs) return null
                completed++
                val summary = Summary(
                    index = completed,
                    samples = mRoll.count,
                    durationS = elapsed / 1e6,
                    interruptions = mInterruptions,
                    rollDeg = mRoll,
                    pitchDeg = mPitch,
                    sdkRollMean = mSdkRoll.mean,
                    sdkPitchMean = mSdkPitch.mean,
                    poseX = mRestX,
                    poseY = mRestY,
                    poseThetaDeg = Math.toDegrees(mRestTheta),
                )
                // The next session settles from here without needing a move.
                startSettling(timestampUs, poseX, poseY, poseTheta, interrupted = false)
                mInterruptions = 0
                return summary
            }
            Phase.WAITING -> return null
        }
    }

    private fun collect(sdkPitch: Float, sdkRoll: Float) {
        mRoll.add(Math.toDegrees(BaseTilt.rollRad(sdkRoll)))
        mPitch.add(Math.toDegrees(BaseTilt.pitchRad(sdkPitch)))
        mSdkRoll.add(sdkRoll.toDouble())
        mSdkPitch.add(sdkPitch.toDouble())
    }

    private fun moved(x: Double, y: Double, theta: Double): Boolean {
        if (hypot(x - mRestX, y - mRestY) > stillDistanceM) return true
        val dTheta = atan2(sin(theta - mRestTheta), cos(theta - mRestTheta))
        return abs(dTheta) > stillYawRad
    }

    private fun startSettling(nowUs: Long, x: Double, y: Double, theta: Double, interrupted: Boolean) {
        if (interrupted) {
            mInterruptions++
            totalInterruptions++
        }
        phase = Phase.SETTLING
        mPhaseStartUs = nowUs
        mRestX = x
        mRestY = y
        mRestTheta = theta
    }

    companion object {
        /**
         * Rest tolerance. Pose2D is quantised to ~4.45 mm and ~0.0193 rad of yaw and the balance
         * controller sways a little, so the tolerances sit well above both while still catching a
         * deliberate push or turn.
         */
        const val DEFAULT_STILL_DISTANCE_M = 0.03
        const val DEFAULT_STILL_YAW_RAD = 0.05

        private fun escape(s: String): String {
            val sb = StringBuilder(s.length + 8)
            for (c in s) {
                when (c) {
                    '"' -> sb.append("\\\"")
                    '\\' -> sb.append("\\\\")
                    '\n' -> sb.append("\\n")
                    '\r' -> sb.append("\\r")
                    '\t' -> sb.append("\\t")
                    else -> if (c < ' ') sb.append(String.format(Locale.US, "\\u%04x", c.code)) else sb.append(c)
                }
            }
            return sb.toString()
        }
    }
}
