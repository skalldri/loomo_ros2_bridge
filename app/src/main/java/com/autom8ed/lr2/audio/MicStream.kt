package com.autom8ed.lr2.audio

import android.content.BroadcastReceiver
import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.ServiceConnection
import android.content.pm.PackageManager
import android.os.DeadObjectException
import android.os.IBinder
import android.os.SystemClock
import android.util.Log
import com.autom8ed.lr2.LoomoStatus
import com.autom8ed.lr2.RosNode
import com.autom8ed.lr2.TimeSync
import com.autom8ed.lr2.audio.AudioStatus.HelperState
import com.autom8ed.lr2.mic.IMicArray
import com.autom8ed.lr2.mic.IMicArrayListener
import com.autom8ed.lr2.vision.reliableKeepLast
import org.ros2.rcljava.publisher.Publisher
import org.ros2.rcljava.qos.policies.Durability
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicLong

/**
 * The Loomo's microphone array on ROS, all the time, from the mic-array helper app
 * (com.autom8ed.lr2.mic, the `mic` module), which records it as the system user through
 * Segway's voice service and passes the raw buffers on. Topics, in the layout of ros-drivers
 * audio_common's `audio_capture` with `format:=wave`:
 *  - [TOPIC_ARRAY_AUDIO] (audio_common_msgs/AudioData) and [TOPIC_ARRAY_AUDIO_STAMPED]
 *    (audio_common_msgs/AudioDataStamped): all 6 channels, interleaved S16LE in tag order 0..5,
 *    and [TOPIC_ARRAY_INFO] (audio_common_msgs/AudioInfo) with that format;
 *  - [TOPIC_AUDIO] (AudioData) and [TOPIC_AUDIO_STAMPED] (AudioDataStamped): one channel,
 *    [monoChannel], as mono S16LE; [TOPIC_INFO] gives its format.
 * Both stamped topics use frame [FRAME_ID] and the capture time of the chunk's first sample on the
 * Jetson's clock. The array and mono chunkers get the same frames, so a mono chunk and the array
 * chunk with the same samples carry the same stamp.
 * Every chunk holds [CHUNK_FRAMES] frames (32 ms); the AudioInfo topics repeat every
 * [INFO_PERIOD_MS] ms, transient local.
 *
 * The raw words are decoded here ([MicArrayDecoder]), so the helper stays tiny. Stamps: the
 * helper gives the elapsed-realtime time it received each buffer; that is moved onto the Loomo's
 * wall clock, the [Rechunker] subtracts the duration of the audio after each chunk's first
 * sample, and TimeSync puts the result on the Jetson's clock.
 *
 * Binding: by explicit Intent; retried every [RETRY_MS] ms while the helper is missing, refuses,
 * or has died. Helper calls arrive on one binder thread at a time (the listener is oneway).
 *
 * Protocol: right after binding, the helper's IMicArray.protocolVersion() must equal
 * [MicProtocol.BRIDGE]. A helper that answers another number, nothing, or an exception is not
 * used: the bridge unbinds and asks again every [MicProtocol.MISMATCH_RETRY_MS] ms, or at once
 * when the helper's package is installed, replaced or removed. Every failure stays inside this
 * class; the rest of the app runs without the microphone.
 */
class MicStream(
    private val ctx: Context,
    private val node: RosNode,
    val monoChannel: Int,
) {
    init {
        require(monoChannel in 0 until MicArrayDecoder.CHANNELS) {
            "monoChannel must be in 0..${MicArrayDecoder.CHANNELS - 1}, not $monoChannel"
        }
    }

    private val mExecutor = Executors.newSingleThreadScheduledExecutor { r ->
        Thread(r, "mic").apply { isDaemon = true }
    }

    @Volatile private var mRunning = false
    @Volatile private var mHelper = HelperState.UNBOUND
    @Volatile private var mError: String? = null
    @Volatile private var mHelperStatus: String? = null
    @Volatile private var mHelperVersionName: String? = null
    @Volatile private var mHandshake: MicProtocol.Handshake? = null
    @Volatile private var mLastWindow: CaptureMeter.Window? = null

    // Executor thread only.
    private var mBinding = false
    private var mMic: IMicArray? = null
    private var mMicBinder: IBinder? = null
    /** No bind before this elapsedRealtime, after a protocol mismatch. */
    private var mNotBeforeMs = 0L
    private var mReceiverRegistered = false

    // Listener thread (one call at a time); mLock guards against a reset from the executor.
    private val mLock = Any()
    private val mDecoder = MicArrayDecoder()
    private val mArrayChunker = Rechunker(MicArrayDecoder.FORMAT, CHUNK_FRAMES * MicArrayDecoder.FORMAT.frameBytes)
    private val mMonoChunker = Rechunker(MONO_FORMAT, CHUNK_FRAMES * MONO_FORMAT.frameBytes)
    private var mLastSequence = -1L

    private val mMeter = CaptureMeter()
    private val mChunks = AtomicLong()
    private val mLostBuffers = AtomicLong()
    private val mDroppedChunks = AtomicLong()
    @Volatile private var mResyncs = 0L
    @Volatile private var mSkippedWords = 0L

    private val mResyncWindow = WindowCounter(AudioStatus.WINDOW_S * NS_PER_S)
    private val mLostWindow = WindowCounter(AudioStatus.WINDOW_S * NS_PER_S)
    private val mDroppedWindow = WindowCounter(AudioStatus.WINDOW_S * NS_PER_S)

    private lateinit var mArrayPublisher: Publisher<audio_common_msgs.msg.AudioData>
    private lateinit var mArrayInfoPublisher: Publisher<audio_common_msgs.msg.AudioInfo>
    private lateinit var mAudioPublisher: Publisher<audio_common_msgs.msg.AudioData>
    private lateinit var mStampedPublisher: Publisher<audio_common_msgs.msg.AudioDataStamped>
    private lateinit var mArrayStampedPublisher: Publisher<audio_common_msgs.msg.AudioDataStamped>
    private lateinit var mInfoPublisher: Publisher<audio_common_msgs.msg.AudioInfo>

    private val mListener = object : IMicArrayListener.Stub() {
        override fun onRawFrames(data: ByteArray?, length: Int, elapsedRealtimeNanos: Long, sequence: Long) {
            if (data == null || !mRunning) return
            try {
                onRaw(data, length, elapsedRealtimeNanos, sequence)
            } catch (t: Throwable) {
                Log.e(TAG, "mic-array buffer failed", t)
            }
        }
    }

    private val mConnection = object : ServiceConnection {
        override fun onServiceConnected(name: ComponentName, service: IBinder) {
            post { onHelperConnected(service) }
        }

        override fun onServiceDisconnected(name: ComponentName) {
            post { onHelperLost("disconnected") }
        }
    }

    private val mDeath = IBinder.DeathRecipient { post { onHelperLost("died") } }

    /** The helper installed, replaced or removed: check it now rather than at the next retry. */
    private val mPackageReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            if (intent.data?.schemeSpecificPart != HELPER_PACKAGE) return
            Log.i(TAG, "the mic-array helper's package changed (${intent.action}); checking it now")
            post {
                mNotBeforeMs = 0L
                connect()
            }
        }
    }

    fun start() {
        if (mRunning || this::mArrayPublisher.isInitialized) return
        mArrayPublisher = node.node.createPublisher(
            audio_common_msgs.msg.AudioData::class.java, TOPIC_ARRAY_AUDIO, reliableKeepLast(AUDIO_HISTORY)
        )
        mArrayStampedPublisher = node.node.createPublisher(
            audio_common_msgs.msg.AudioDataStamped::class.java, TOPIC_ARRAY_AUDIO_STAMPED, reliableKeepLast(AUDIO_HISTORY)
        )
        mArrayInfoPublisher = node.node.createPublisher(audio_common_msgs.msg.AudioInfo::class.java, TOPIC_ARRAY_INFO, infoQos())
        mAudioPublisher = node.node.createPublisher(
            audio_common_msgs.msg.AudioData::class.java, TOPIC_AUDIO, reliableKeepLast(AUDIO_HISTORY)
        )
        mStampedPublisher = node.node.createPublisher(
            audio_common_msgs.msg.AudioDataStamped::class.java, TOPIC_AUDIO_STAMPED, reliableKeepLast(AUDIO_HISTORY)
        )
        mInfoPublisher = node.node.createPublisher(audio_common_msgs.msg.AudioInfo::class.java, TOPIC_INFO, infoQos())
        mRunning = true
        mMeter.reset(System.nanoTime())

        mExecutor.scheduleAtFixedRate({ guard { publishInfo() } }, 0, INFO_PERIOD_MS, TimeUnit.MILLISECONDS)
        mExecutor.scheduleAtFixedRate({ guard { logWindow() } }, LOG_PERIOD_MS, LOG_PERIOD_MS, TimeUnit.MILLISECONDS)
        registerPackageReceiver()
        mExecutor.scheduleWithFixedDelay({ guard { connect() } }, 0, RETRY_MS, TimeUnit.MILLISECONDS)
        Log.i(TAG, "microphone array: ${MicArrayDecoder.FORMAT} on $TOPIC_ARRAY_AUDIO and " +
            "$TOPIC_ARRAY_AUDIO_STAMPED, channel $monoChannel as " +
            "$MONO_FORMAT on $TOPIC_AUDIO and $TOPIC_AUDIO_STAMPED, chunks of $CHUNK_FRAMES frames, " +
            "from the helper $HELPER_PACKAGE, protocol ${MicProtocol.BRIDGE}")
    }

    fun stop() {
        if (!mRunning) return
        mRunning = false
        if (mReceiverRegistered) {
            try {
                ctx.unregisterReceiver(mPackageReceiver)
            } catch (e: Exception) {
                Log.w(TAG, "unregistering the package receiver failed", e)
            }
            mReceiverRegistered = false
        }
        try {
            mExecutor.submit { guard { disconnect() } }.get(STOP_WAIT_MS, TimeUnit.MILLISECONDS)
        } catch (e: Exception) {
            Log.w(TAG, "stopping the microphone timed out or failed", e)
        }
        mExecutor.shutdownNow()
    }

    /** Package broadcasts are system broadcasts: no export flag needed. Optional: the retry covers it. */
    private fun registerPackageReceiver() {
        val filter = IntentFilter().apply {
            addAction(Intent.ACTION_PACKAGE_ADDED)
            addAction(Intent.ACTION_PACKAGE_REPLACED)
            addAction(Intent.ACTION_PACKAGE_REMOVED)
            addDataScheme("package")
        }
        try {
            ctx.registerReceiver(mPackageReceiver, filter)
            mReceiverRegistered = true
        } catch (e: Exception) {
            Log.w(TAG, "no package receiver; noticing a new helper by the slow retry only", e)
        }
    }

    /** As audio_capture: reliable, transient local, depth 1, so a late subscriber gets it at once. */
    private fun infoQos() = reliableKeepLast(INFO_HISTORY).setDurability(Durability.TRANSIENT_LOCAL)

    private fun post(block: () -> Unit) {
        try {
            mExecutor.execute { guard(block) }
        } catch (e: java.util.concurrent.RejectedExecutionException) {
            // Stopping.
        }
    }

    // ---- Executor thread only, down to onRaw. ----

    /**
     * Binds the helper unless it is bound or binding; every [RETRY_MS] ms, but after a protocol
     * mismatch not before [mNotBeforeMs].
     */
    private fun connect() {
        if (!mRunning || mBinding) return
        val info = try {
            ctx.packageManager.getPackageInfo(HELPER_PACKAGE, 0)
        } catch (e: PackageManager.NameNotFoundException) {
            if (mHelper != HelperState.NOT_INSTALLED) {
                Log.e(TAG, "the mic-array helper $HELPER_PACKAGE is not installed; checking every $RETRY_MS ms")
            }
            mHelper = HelperState.NOT_INSTALLED
            mHelperVersionName = null
            mHandshake = null
            mNotBeforeMs = 0L
            return
        }
        mHelperVersionName = info.versionName
        if (mHelper == HelperState.NOT_INSTALLED) mHelper = HelperState.UNBOUND
        if (SystemClock.elapsedRealtime() < mNotBeforeMs) return
        val intent = Intent().setComponent(ComponentName(HELPER_PACKAGE, HELPER_SERVICE))
        val ok = try {
            ctx.bindService(intent, mConnection, Context.BIND_AUTO_CREATE)
        } catch (e: SecurityException) {
            fail("bindService refused: $e")
            false
        }
        if (!ok) {
            if (mError == null) fail("bindService to $HELPER_SERVICE returned false")
            try {
                ctx.unbindService(mConnection)
            } catch (e: Exception) {
                // Nothing was bound.
            }
            return
        }
        mBinding = true
    }

    private fun onHelperConnected(service: IBinder) {
        if (!mRunning || !mBinding) return
        val mic = IMicArray.Stub.asInterface(service)
        val handshake = try {
            MicProtocol.check(mic.protocolVersion())
        } catch (e: DeadObjectException) {
            onHelperLost("died during the protocol check")
            return
        } catch (e: Exception) {
            // SecurityException, RemoteException, or a helper that throws: not a helper we can use.
            MicProtocol.failed(e)
        }
        if (handshake != mHandshake || mHelper != HelperState.MISMATCH) {
            if (handshake.compatible) {
                Log.i(TAG, "${handshake.describe()} (helper version $mHelperVersionName)")
            } else {
                Log.e(TAG, "${handshake.describe()} (helper version $mHelperVersionName); not using it, " +
                    "checking again every ${MicProtocol.MISMATCH_RETRY_MS / 1000} s or when it is reinstalled")
            }
        }
        mHandshake = handshake
        if (!handshake.compatible) {
            mHelper = HelperState.MISMATCH
            mNotBeforeMs = SystemClock.elapsedRealtime() + MicProtocol.MISMATCH_RETRY_MS
            disconnect()
            return
        }
        mNotBeforeMs = 0L
        if (mHelper == HelperState.MISMATCH) mHelper = HelperState.UNBOUND
        mMic = mic
        mMicBinder = service
        try {
            service.linkToDeath(mDeath, 0)
            resetStream()
            mic.register(mListener)
        } catch (e: Exception) {
            // A SecurityException means the helper refuses this app's package.
            fail("registering with the mic-array helper failed: $e")
            disconnect()
            return
        }
        mHelper = HelperState.BOUND
        if (mError != null) Log.i(TAG, "microphone recovered")
        mError = null
        Log.i(TAG, "registered with the mic-array helper")
    }

    private fun onHelperLost(how: String) {
        if (!mBinding) return
        Log.w(TAG, "mic-array helper $how; binding it again in $RETRY_MS ms")
        disconnect()
    }

    private fun disconnect() {
        mMic?.let {
            try {
                it.unregister(mListener)
            } catch (e: Exception) {
                // Dead already.
            }
        }
        mMicBinder?.let {
            try {
                it.unlinkToDeath(mDeath, 0)
            } catch (e: Exception) {
                // Dead already.
            }
        }
        mMic = null
        mMicBinder = null
        mHelperStatus = null
        if (mBinding) {
            try {
                ctx.unbindService(mConnection)
            } catch (e: Exception) {
                Log.w(TAG, "unbinding the mic-array helper failed", e)
            }
        }
        mBinding = false
        if (mHelper == HelperState.BOUND) mHelper = HelperState.UNBOUND
    }

    private fun fail(what: String) {
        if (mError != what) Log.e(TAG, "$what; retrying every $RETRY_MS ms")
        mError = what
    }

    /** Drops partial chunks and the decoder's lock; the next buffer starts afresh. */
    private fun resetStream() {
        synchronized(mLock) {
            dropPartial()
            mLastSequence = -1L
        }
    }

    /** mLock held. The partial chunks would join audio across a gap: drop them. */
    private fun dropPartial() {
        if (mArrayChunker.pendingBytes > 0) mDroppedChunks.incrementAndGet()
        mDecoder.reset()
        mArrayChunker.reset()
        mMonoChunker.reset()
    }

    // ---- Listener (binder) thread. ----

    private fun onRaw(data: ByteArray, length: Int, elapsedNs: Long, sequence: Long) {
        // When the helper received the buffer, on the Loomo's wall clock (what TimeSync converts).
        val arrivalUs = TimeSync.nowLoomoUs() - (SystemClock.elapsedRealtimeNanos() - elapsedNs) / 1000
        val n = length.coerceIn(0, data.size)
        mMeter.add(n)
        synchronized(mLock) {
            if (mLastSequence >= 0 && sequence != mLastSequence + 1) {
                val lost = sequence - mLastSequence - 1
                if (lost > 0) mLostBuffers.addAndGet(lost)
                dropPartial()
            }
            mLastSequence = sequence
            val frames = mDecoder.decode(data, n)
            mResyncs = mDecoder.resyncs
            mSkippedWords = mDecoder.skippedWords
            if (frames.isEmpty()) return
            for (c in mArrayChunker.push(frames, frames.size, arrivalUs)) {
                mArrayPublisher.publish(audio_common_msgs.msg.AudioData().setData(c.data))
                // Unsynced drops are counted once, for the mono chunks below.
                if (TimeSync.isReady()) mArrayStampedPublisher.publish(stamped(c))
            }
            val mono = MicArrayDecoder.channel(frames, monoChannel)
            for (c in mMonoChunker.push(mono, mono.size, arrivalUs)) {
                mChunks.incrementAndGet()
                mAudioPublisher.publish(audio_common_msgs.msg.AudioData().setData(c.data))
                if (!TimeSync.isReady()) {
                    // Counted by TimeSync; only until the first clock sample.
                    TimeSync.dropUnsynced()
                    continue
                }
                mStampedPublisher.publish(stamped(c))
            }
        }
    }

    /** [c] in frame [FRAME_ID], stamped with its first sample's capture time on the Jetson's clock. */
    private fun stamped(c: Rechunker.Chunk) = audio_common_msgs.msg.AudioDataStamped().also { msg ->
        msg.header.frameId = FRAME_ID
        TimeSync.toJetson(msg.header.stamp, c.firstSampleUs)
        msg.audio.data = c.data
    }

    // ---- Executor thread. ----

    private fun info(format: PcmFormat) = audio_common_msgs.msg.AudioInfo().also { msg ->
        msg.channels = format.channels.toByte()
        msg.sampleRate = format.sampleRate
        msg.sampleFormat = PcmFormat.SAMPLE_FORMAT
        msg.bitrate = format.bitrate
        msg.codingFormat = PcmFormat.CODING_FORMAT
    }

    private fun publishInfo() {
        mArrayInfoPublisher.publish(info(MicArrayDecoder.FORMAT))
        mInfoPublisher.publish(info(MONO_FORMAT))
    }

    private fun logWindow() {
        val w = mMeter.take(System.nanoTime())
        mLastWindow = w
        mHelperStatus = try {
            mMic?.status()
        } catch (e: Exception) {
            "status failed: $e"
        }
        Log.i(TAG, String.format(Locale.ROOT,
            "mic array %.1f s: %d buffers, %d bytes, sizes %d..%d bytes, %.0f B/s measured (expected %d B/s); " +
                "helper %s (%s); totals: %d mono chunks, %d resyncs, %d skipped words, %d lost buffers, %d dropped chunks",
            w.spanNs / 1e9, w.callbacks, w.bytes, w.minSize, w.maxSize, w.bytesPerSecond,
            MicArrayDecoder.RAW_BYTES_PER_SECOND, mHelper.label, mHelperStatus ?: "-", mChunks.get(),
            mResyncs, mSkippedWords, mLostBuffers.get(), mDroppedChunks.get()))
    }

    private inline fun guard(block: () -> Unit) {
        try {
            block()
        } catch (t: Throwable) {
            Log.e(TAG, "microphone task failed", t)
        }
    }

    /** The microphone's status for /diagnostics (called about once a second, by one caller). */
    fun statuses(): List<LoomoStatus.Status> {
        val now = System.nanoTime()
        val w = mLastWindow
        return listOf(
            AudioStatus.microphone(
                AudioStatus.MicHealth(
                    helper = mHelper,
                    helperVersionName = mHelperVersionName,
                    handshake = mHandshake,
                    error = mError,
                    helperStatus = mHelperStatus,
                    measuredBytesPerSecond = w?.bytesPerSecond,
                    spanS = (w?.spanNs ?: 0L) / 1e9,
                    resyncs = mResyncWindow.update(now, mResyncs),
                    lostBuffers = mLostWindow.update(now, mLostBuffers.get()),
                    droppedChunks = mDroppedWindow.update(now, mDroppedChunks.get()),
                    monoChannel = monoChannel,
                )
            )
        )
    }

    /** One StreamStats line: cumulative counts since the app started. */
    fun statsLine(): String =
        "audio mic helper=${mHelper.label} bytes=${mMeter.totalBytes()} mono_chunks=${mChunks.get()} " +
            "resyncs=$mResyncs skipped_words=$mSkippedWords lost_buffers=${mLostBuffers.get()} " +
            "dropped_chunks=${mDroppedChunks.get()}${mError?.let { " error=$it" } ?: ""}"

    companion object {
        private const val TAG = "Audio"
        const val HELPER_PACKAGE = AudioStatus.HELPER_PACKAGE
        const val HELPER_SERVICE = "com.autom8ed.lr2.mic.MicArrayService"
        const val TOPIC_ARRAY_AUDIO = "/loomo/mic/array/audio"
        const val TOPIC_ARRAY_AUDIO_STAMPED = "/loomo/mic/array/audio_stamped"
        const val TOPIC_ARRAY_INFO = "/loomo/mic/array/audio_info"
        const val TOPIC_AUDIO = "/loomo/mic/audio"
        const val TOPIC_AUDIO_STAMPED = "/loomo/mic/audio_stamped"
        const val TOPIC_INFO = "/loomo/mic/audio_info"
        const val FRAME_ID = "loomo_mic"
        val MONO_FORMAT = PcmFormat(MicArrayDecoder.SAMPLE_RATE, 1)
        /** 512 frames per chunk: 32 ms at 16 kHz. */
        const val CHUNK_FRAMES = 512
        /** As audio_capture: AudioInfo every 5 s. */
        const val INFO_PERIOD_MS = 5000L
        const val LOG_PERIOD_MS = 10_000L
        const val RETRY_MS = 2000L
        private const val STOP_WAIT_MS = 1000L
        private const val NS_PER_S = 1_000_000_000L
        const val AUDIO_HISTORY = 50
        const val INFO_HISTORY = 1
    }
}
