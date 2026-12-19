package com.autom8ed.lr2.audio

import android.content.Context
import android.media.AudioManager
import android.util.Log
import com.autom8ed.lr2.RosNode
import com.autom8ed.lr2.vision.reliableKeepLast

/**
 * The speaker's volume: [TOPIC] (std_msgs/Float32, 0.0 to 1.0) sets Android's stream volume
 * (AudioManager.setStreamVolume, no UI flag) to that fraction of the stream's maximum, rounded.
 * Values out of range are clamped; NaN is ignored with a warning. [start] (BridgeConfig
 * `audio.speaker.volume`) is applied once at start; null leaves the system volume alone.
 *
 * The stream set is STREAM_MUSIC: the speaker stream's AudioTrack plays on it. Segway's text to
 * speech plays in Segway's speech service, and the speech SDK (a binder client) does not say on
 * which stream; STREAM_MUSIC is assumed for it too.
 *
 * setStreamVolume needs no permission for STREAM_MUSIC on Android 5.1.
 *
 * The topic is an input of the app: it changes how loud the robot is, and only the user or a node
 * acting for the user publishes it. The current volume is read back for the speaker's status on
 * /diagnostics ([reading]).
 */
class SpeakerVolume(ctx: Context, node: RosNode, start: Double?) {
    private val mAudio = ctx.getSystemService(Context.AUDIO_SERVICE) as AudioManager
    @Volatile private var mError: String? = null

    init {
        if (start != null) set(start.toFloat(), "audio.speaker.volume")
        node.node.createSubscription(
            std_msgs.msg.Float32::class.java, TOPIC,
            { msg: std_msgs.msg.Float32 -> set(msg.data, TOPIC) },
            reliableKeepLast(HISTORY)
        )
        Log.i(TAG, "speaker volume on $TOPIC (0.0..1.0 of STREAM_MUSIC)" +
            if (start == null) ", system volume kept at start" else "")
    }

    private fun set(requested: Float, source: String) {
        val fraction = VolumeLevel.clamp(requested)
        if (fraction == null) {
            Log.w(TAG, "$source: volume NaN ignored")
            return
        }
        if (fraction != requested) Log.w(TAG, "$source: volume $requested is outside 0.0..1.0, clamped to $fraction")
        try {
            val max = mAudio.getStreamMaxVolume(STREAM)
            val index = VolumeLevel.toIndex(fraction, max)
            mAudio.setStreamVolume(STREAM, index, 0)
            mError = null
            Log.i(TAG, "$source: volume $fraction -> STREAM_MUSIC $index of $max")
        } catch (e: Exception) {
            mError = e.toString()
            Log.e(TAG, "$source: setting the volume to $fraction failed", e)
        }
    }

    /** The current STREAM_MUSIC volume; null if Android would not say. */
    fun reading(): VolumeLevel.Reading? = try {
        VolumeLevel.Reading(mAudio.getStreamVolume(STREAM), mAudio.getStreamMaxVolume(STREAM))
    } catch (e: Exception) {
        null
    }

    /** The last failure to set the volume, while it lasts. */
    val error: String? get() = mError

    companion object {
        private const val TAG = "Audio"
        const val TOPIC = "/loomo/speaker/volume"
        const val STREAM = AudioManager.STREAM_MUSIC
        const val STREAM_NAME = "music"
        private const val HISTORY = 1
    }
}
