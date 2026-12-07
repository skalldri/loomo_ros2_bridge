package com.autom8ed.lr2.audio

import android.content.Context
import android.util.Log
import com.autom8ed.lr2.AdvancedPublisher
import com.autom8ed.lr2.LoomoStatus
import com.autom8ed.lr2.RosNode
import com.autom8ed.lr2.TimeSync
import com.autom8ed.lr2.audio.AudioStatus.MicMode
import com.autom8ed.lr2.vision.reliableKeepLast
import com.segway.robot.sdk.base.bind.ServiceBinder
import com.segway.robot.sdk.voice.Recognizer
import com.segway.robot.sdk.voice.audiodata.RawDataListener
import com.segway.robot.sdk.voice.recognition.WakeupListener
import com.segway.robot.sdk.voice.recognition.WakeupResult
import org.ros2.rcljava.interfaces.MessageDefinition
import org.ros2.rcljava.publisher.Publisher
import org.ros2.rcljava.qos.QoSProfile
import org.ros2.rcljava.qos.policies.Durability
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicLong

/**
 * The Loomo's microphones on ROS, through Segway's voice service (speech SDK Recognizer), in the
 * layout of ros-drivers audio_common's `audio_capture` with `format:=wave`:
 *  - [TOPIC_AUDIO] (audio_common_msgs/AudioData) and [TOPIC_AUDIO_STAMPED]
 *    (audio_common_msgs/AudioDataStamped, frame [FRAME_ID], stamped with the capture time of the
 *    chunk's first sample on the Jetson's clock): the beamformed stream, in chunks of
 *    [CHUNK_SAMPLES] samples per channel;
 *  - [TOPIC_INFO] (audio_common_msgs/AudioInfo): the format, every [INFO_PERIOD_MS] ms;
 *  - [TOPIC_WAKEUP] (geometry_msgs/Vector3Stamped): a unit vector in [FRAME_ID] towards whoever
 *    said the wake word, one per wake word (see [WakeDirection] for the assumed convention).
 *
 * The SDK's beamformed listener (Recognizer.startBeamFormingListen) blocks wake-up, so the two
 * take turns: while [TOPIC_AUDIO] or [TOPIC_AUDIO_STAMPED] has a subscriber the voice service
 * streams, and otherwise it sits in wake-up mode and only the wake word's direction is published.
 * Mode switches run on one thread, in order.
 *
 * The format is what BridgeConfig says (16 kHz, 16-bit, mono by default, from the SDK's unused
 * SAMPLE_RATE and BIT_RATE constants): the SDK does not report it. Every [LOG_PERIOD_MS] ms
 * while streaming, a line under the tag "Audio" gives the callback sizes and the byte rate
 * measured, so the format can be checked on the robot.
 */
class MicStream(
    private val ctx: Context,
    private val node: RosNode,
    val format: PcmFormat,
    private val wake: WakeDirection,
) {
    private val mRecognizer: Recognizer = Recognizer.getInstance()
    private val mExecutor = Executors.newSingleThreadScheduledExecutor { r ->
        Thread(r, "mic").apply { isDaemon = true }
    }

    @Volatile private var mRunning = false
    @Volatile private var mBound = false
    @Volatile private var mMode = MicMode.OFF
    @Volatile private var mError: String? = null
    @Volatile private var mLastWindow: CaptureMeter.Window? = null

    private val mWakeups = AtomicLong()
    private val mChunks = AtomicLong()
    private val mMeter = CaptureMeter()
    private val mRechunker = Rechunker(format, CHUNK_SAMPLES * format.frameBytes)

    private lateinit var mAudioPublisher: DemandPublisher<audio_common_msgs.msg.AudioData>
    private lateinit var mStampedPublisher: DemandPublisher<audio_common_msgs.msg.AudioDataStamped>
    private lateinit var mInfoPublisher: Publisher<audio_common_msgs.msg.AudioInfo>
    private lateinit var mWakeupPublisher: Publisher<geometry_msgs.msg.Vector3Stamped>

    /** An AdvancedPublisher that reports subscriber changes, so capture follows demand. */
    private class DemandPublisher<T : MessageDefinition>(
        type: Class<T>, node: RosNode, topic: String, qos: QoSProfile, private val onChange: () -> Unit,
    ) : AdvancedPublisher<T>(type, node, topic, qos) {
        init {
            enableSubscriptionStateCallbacks()
        }

        override fun onSubscriptionStateChange(hasSubscribers: Boolean) {
            onChange()
        }
    }

    private val mRawListener = object : RawDataListener {
        override fun onRawData(data: ByteArray?, dataLength: Int) {
            if (data == null || mMode != MicMode.STREAMING) return
            onAudio(data, dataLength)
        }
    }

    private val mWakeupListener = object : WakeupListener {
        override fun onStandby() {
            Log.d(TAG, "wake-up: standby")
        }

        override fun onWakeupResult(result: WakeupResult?) {
            if (result != null) onWakeup(result)
            // Whether wake-up mode goes on after a wake word is not documented: arm it again.
            mExecutor.schedule({ rearmWakeup() }, REARM_DELAY_MS, TimeUnit.MILLISECONDS)
        }

        override fun onWakeupError(error: String?) {
            fail("wake-up error: $error")
        }
    }

    fun start() {
        if (mRunning || this::mAudioPublisher.isInitialized) return
        // The publishers' subscriber callbacks can fire while they are created; requestApply()
        // ignores them until mRunning is set below, and the bind (or the retry) applies the mode.
        mAudioPublisher = DemandPublisher(
            audio_common_msgs.msg.AudioData::class.java, node, TOPIC_AUDIO, reliableKeepLast(AUDIO_HISTORY)
        ) { requestApply() }
        mStampedPublisher = DemandPublisher(
            audio_common_msgs.msg.AudioDataStamped::class.java, node, TOPIC_AUDIO_STAMPED, reliableKeepLast(AUDIO_HISTORY)
        ) { requestApply() }
        mInfoPublisher = node.node.createPublisher(
            audio_common_msgs.msg.AudioInfo::class.java, TOPIC_INFO,
            // As audio_capture: reliable, transient local, depth 1, so a late subscriber gets it at once.
            reliableKeepLast(INFO_HISTORY).setDurability(Durability.TRANSIENT_LOCAL)
        )
        mWakeupPublisher = node.node.createPublisher(
            geometry_msgs.msg.Vector3Stamped::class.java, TOPIC_WAKEUP, reliableKeepLast(WAKEUP_HISTORY)
        )

        mRunning = true

        val bindListener = object : ServiceBinder.BindStateListener {
            override fun onBind() {
                Log.i(TAG, "bound to Segway's voice service")
                mBound = true
                requestApply()
            }

            override fun onUnbind(reason: String?) {
                Log.w(TAG, "unbound from Segway's voice service: $reason")
                mBound = false
                mMode = MicMode.OFF
            }
        }
        if (!mRecognizer.bindService(ctx, bindListener)) {
            Log.e(TAG, "Recognizer.bindService refused (the app is not in the foreground?)")
        }

        mExecutor.scheduleAtFixedRate({ guard { publishInfo() } }, 0, INFO_PERIOD_MS, TimeUnit.MILLISECONDS)
        mExecutor.scheduleAtFixedRate({ guard { logWindow() } }, LOG_PERIOD_MS, LOG_PERIOD_MS, TimeUnit.MILLISECONDS)
        // Retries a failed switch, and catches a subscriber change that raced a switch.
        mExecutor.scheduleWithFixedDelay({ guard { applyMode() } }, RETRY_MS, RETRY_MS, TimeUnit.MILLISECONDS)
        Log.i(TAG, "microphone: $format (configured), chunks of $CHUNK_SAMPLES samples; streams on $TOPIC_AUDIO " +
            "and $TOPIC_AUDIO_STAMPED while subscribed, else wake-up mode with $TOPIC_WAKEUP " +
            "(angle sign ${wake.sign}, offset ${wake.offsetDeg} deg)")
    }

    fun stop() {
        if (!mRunning) return
        mRunning = false
        try {
            mExecutor.submit { guard { leaveMode() } }.get(STOP_WAIT_MS, TimeUnit.MILLISECONDS)
        } catch (e: Exception) {
            Log.w(TAG, "stopping the microphone timed out or failed", e)
        }
        mExecutor.shutdownNow()
        try {
            mRecognizer.unbindService()
        } catch (t: Throwable) {
            Log.w(TAG, "Recognizer.unbindService failed", t)
        }
    }

    private fun requestApply() {
        if (!mRunning) return
        try {
            mExecutor.execute { guard { applyMode() } }
        } catch (e: java.util.concurrent.RejectedExecutionException) {
            // Stopping.
        }
    }

    private fun wanted(): MicMode = when {
        !mRunning || !mBound -> MicMode.OFF
        mAudioPublisher.hasSubscribers() || mStampedPublisher.hasSubscribers() -> MicMode.STREAMING
        else -> MicMode.WAKEUP
    }

    /** Mic thread only. Brings the voice service into the wanted mode, or retries a failed one. */
    private fun applyMode() {
        val want = wanted()
        if (want == mMode && mError == null) return
        leaveMode()
        if (want == MicMode.OFF) return
        try {
            when (want) {
                MicMode.STREAMING -> {
                    synchronized(mRechunker) { mRechunker.reset() }
                    mMeter.reset(System.nanoTime())
                    mLastWindow = null
                    // Set first: the first callback can arrive before the call returns.
                    mMode = MicMode.STREAMING
                    mRecognizer.startBeamFormingListen(mRawListener)
                    Log.i(TAG, "microphone streaming (a subscriber is on $TOPIC_AUDIO or $TOPIC_AUDIO_STAMPED)")
                }
                MicMode.WAKEUP -> {
                    mMode = MicMode.WAKEUP
                    mRecognizer.startWakeupMode(mWakeupListener)
                    Log.i(TAG, "microphone in wake-up mode (no subscriber to the audio)")
                }
                MicMode.OFF -> Unit
            }
            if (mError != null) Log.i(TAG, "microphone recovered: ${want.label}")
            mError = null
        } catch (e: Exception) {
            mMode = MicMode.OFF
            fail("starting ${want.label} failed: $e")
        }
    }

    /** Mic thread only. Stops whatever the voice service is doing for us. */
    private fun leaveMode() {
        val was = mMode
        mMode = MicMode.OFF
        if (!mBound) return
        try {
            when (was) {
                MicMode.STREAMING -> mRecognizer.stopBeamFormingListen()
                MicMode.WAKEUP -> mRecognizer.stopRecognition()
                MicMode.OFF -> Unit
            }
        } catch (e: Exception) {
            Log.w(TAG, "leaving ${was.label} failed", e)
        }
    }

    private fun rearmWakeup() {
        if (!mRunning || mMode != MicMode.WAKEUP) return
        try {
            mRecognizer.startWakeupMode(mWakeupListener)
        } catch (e: Exception) {
            fail("re-arming wake-up failed: $e")
        }
    }

    private fun fail(what: String) {
        if (mError != what) Log.e(TAG, "$what; retrying every $RETRY_MS ms")
        mError = what
    }

    /** SDK callback thread. */
    private fun onAudio(data: ByteArray, length: Int) {
        val arrivalUs = TimeSync.nowLoomoUs()
        val n = length.coerceIn(0, data.size)
        mMeter.add(n)
        val chunks = synchronized(mRechunker) { mRechunker.push(data, n, arrivalUs) }
        for (c in chunks) {
            mChunks.incrementAndGet()
            if (mAudioPublisher.hasSubscribers()) {
                mAudioPublisher.publish(audio_common_msgs.msg.AudioData().setData(c.data))
            }
            if (mStampedPublisher.hasSubscribers()) {
                if (!TimeSync.isReady()) {
                    TimeSync.dropUnsynced()
                    continue
                }
                val msg = audio_common_msgs.msg.AudioDataStamped()
                msg.header.frameId = FRAME_ID
                TimeSync.toJetson(msg.header.stamp, c.firstSampleUs)
                msg.audio.data = c.data
                mStampedPublisher.publish(msg)
            }
        }
    }

    /** SDK callback thread. */
    private fun onWakeup(result: WakeupResult) {
        val n = mWakeups.incrementAndGet()
        val raw = result.angle
        val yaw = wake.yawDeg(raw)
        Log.i(TAG, String.format(Locale.ROOT,
            "wake word #%d \"%s\": raw angle %d -> yaw %.1f deg in %s (sign %d, offset %.1f deg), duration %d",
            n, result.result, raw, yaw, FRAME_ID, wake.sign, wake.offsetDeg, result.duration))
        if (!TimeSync.isReady()) {
            TimeSync.dropUnsynced()
            return
        }
        val (x, y, z) = wake.vector(raw)
        val msg = geometry_msgs.msg.Vector3Stamped()
        msg.header.frameId = FRAME_ID
        TimeSync.toJetson(msg.header.stamp, TimeSync.nowLoomoUs())
        msg.vector.x = x
        msg.vector.y = y
        msg.vector.z = z
        mWakeupPublisher.publish(msg)
    }

    private fun publishInfo() {
        val msg = audio_common_msgs.msg.AudioInfo()
        msg.channels = format.channels.toByte()
        msg.sampleRate = format.sampleRate
        msg.sampleFormat = PcmFormat.SAMPLE_FORMAT
        msg.bitrate = format.bitrate
        msg.codingFormat = PcmFormat.CODING_FORMAT
        mInfoPublisher.publish(msg)
    }

    private fun logWindow() {
        val w = mMeter.take(System.nanoTime())
        if (mMode != MicMode.STREAMING) {
            mLastWindow = null
            return
        }
        mLastWindow = w
        Log.i(TAG, String.format(Locale.ROOT,
            "mic %.1f s: %d callbacks, %d bytes, sizes %d..%d bytes, %.0f B/s measured; " +
                "configured %s = %d B/s; %d chunks published so far",
            w.spanNs / 1e9, w.callbacks, w.bytes, w.minSize, w.maxSize, w.bytesPerSecond,
            format, format.bytesPerSecond, mChunks.get()))
    }

    private inline fun guard(block: () -> Unit) {
        try {
            block()
        } catch (t: Throwable) {
            Log.e(TAG, "microphone task failed", t)
        }
    }

    /** The microphone's status for /diagnostics. */
    fun statuses(): List<LoomoStatus.Status> {
        val w = mLastWindow
        return listOf(
            AudioStatus.microphone(
                AudioStatus.MicHealth(
                    bound = mBound,
                    mode = mMode,
                    error = mError,
                    format = format,
                    measuredBytesPerSecond = w?.bytesPerSecond,
                    spanS = (w?.spanNs ?: 0L) / 1e9,
                    wakeups = mWakeups.get(),
                )
            )
        )
    }

    /** One StreamStats line: cumulative counts since the app started. */
    fun statsLine(): String =
        "audio mic mode=${mMode.label} bound=$mBound format=$format bytes=${mMeter.totalBytes()} " +
            "chunks=${mChunks.get()} wake_words=${mWakeups.get()}${mError?.let { " error=$it" } ?: ""}"

    companion object {
        private const val TAG = "Audio"
        const val TOPIC_AUDIO = "/loomo/mic/audio"
        const val TOPIC_AUDIO_STAMPED = "/loomo/mic/audio_stamped"
        const val TOPIC_INFO = "/loomo/mic/audio_info"
        const val TOPIC_WAKEUP = "/loomo/mic/wakeup_direction"
        const val FRAME_ID = "loomo_mic"
        /** 512 samples per channel: 32 ms at 16 kHz. */
        const val CHUNK_SAMPLES = 512
        /** As audio_capture: AudioInfo every 5 s. */
        const val INFO_PERIOD_MS = 5000L
        const val LOG_PERIOD_MS = 10_000L
        const val RETRY_MS = 2000L
        private const val REARM_DELAY_MS = 500L
        private const val STOP_WAIT_MS = 1000L
        const val AUDIO_HISTORY = 50
        const val INFO_HISTORY = 1
        const val WAKEUP_HISTORY = 10
    }
}
