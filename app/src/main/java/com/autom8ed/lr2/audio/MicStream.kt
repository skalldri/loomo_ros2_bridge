package com.autom8ed.lr2.audio

import android.content.BroadcastReceiver
import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.ServiceConnection
import android.content.pm.PackageManager
import android.os.DeadObjectException
import android.os.Debug
import android.os.IBinder
import android.os.Process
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
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.Executors
import java.util.concurrent.RejectedExecutionException
import java.util.concurrent.ThreadPoolExecutor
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
 *    [monoChannel], as mono S16LE; [TOPIC_INFO] gives its format;
 *  - with [aec] on: [TOPIC_CLEAN_AUDIO] (AudioData) and [TOPIC_CLEAN_AUDIO_STAMPED]
 *    (AudioDataStamped): the five microphones after acoustic echo cancellation, 5 channels
 *    interleaved S16LE in the order array ch0, ch1, ch2, ch3, ch4, with the speaker's echo
 *    (array ch5, the reference) removed by WebRTC's AEC3 ([EchoCanceller], [AecFramer]);
 *    [TOPIC_CLEAN_INFO] gives its format.
 * The stamped topics use frame [FRAME_ID] and the capture time of the chunk's first sample on the
 * Jetson's clock. The array and mono chunkers get the same frames, so a mono chunk and the array
 * chunk with the same samples carry the same stamp. A clean chunk holds the same instants as the
 * array chunk it came from and carries that chunk's stamp, unchanged; it is published one chunk
 * (32 ms) after it, the canceller's fixed framing delay.
 *
 * The canceller runs on a thread of its own ("mic-aec"), never on the binder thread. If its
 * library does not load or it refuses the format, the clean topics are not created, the raw
 * topics carry on, and the `loomo: Microphone` status says why (WARN). If it falls
 * [AEC_QUEUE] chunks behind, new chunks are dropped (counted) and it starts afresh.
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
    /** Publish the echo-cancelled microphones (config `audio.mic.aec`). */
    val aec: Boolean = true,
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

    // ---- The echo canceller. ----
    /** Its own thread; a bounded queue, so a slow canceller drops chunks instead of piling up. */
    private val mAecExecutor = ThreadPoolExecutor(1, 1, 0L, TimeUnit.MILLISECONDS, ArrayBlockingQueue(AEC_QUEUE)) { r ->
        Thread({
            Process.setThreadPriority(Process.THREAD_PRIORITY_AUDIO)
            r.run()
        }, "mic-aec").apply { isDaemon = true }
    }
    /** Null while the canceller is off or unavailable. Set in start(), used on the mic-aec thread. */
    @Volatile private var mCanceller: EchoCanceller? = null
    @Volatile private var mFramer: AecFramer<Long>? = null
    /** Why the canceller is not running though asked for; null when it runs or is off. */
    @Volatile private var mAecUnavailable: String? = null
    /** Listener thread, under mLock: the next chunk sent to the canceller must reset it first. */
    private var mAecGap = false
    private val mAecMeter = ProcessingMeter()
    @Volatile private var mLastAecWindow: ProcessingMeter.Window? = null
    private val mAecChunks = AtomicLong()
    private val mAecDropped = AtomicLong()
    @Volatile private var mAecErrors = 0L
    @Volatile private var mAecStats: EchoCanceller.Stats? = null
    private val mAecErrorWindow = WindowCounter(AudioStatus.WINDOW_S * NS_PER_S)
    private val mAecDroppedWindow = WindowCounter(AudioStatus.WINDOW_S * NS_PER_S)
    /** The thread's CPU time if Android gives it, else wall time. */
    private val mUseThreadCpu = Debug.threadCpuTimeNanos() >= 0
    private lateinit var mCleanPublisher: Publisher<audio_common_msgs.msg.AudioData>
    private lateinit var mCleanStampedPublisher: Publisher<audio_common_msgs.msg.AudioDataStamped>
    private lateinit var mCleanInfoPublisher: Publisher<audio_common_msgs.msg.AudioInfo>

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
        if (aec) startCanceller()
        mRunning = true
        mMeter.reset(System.nanoTime())
        mAecMeter.reset(System.nanoTime())

        mExecutor.scheduleAtFixedRate({ guard { publishInfo() } }, 0, INFO_PERIOD_MS, TimeUnit.MILLISECONDS)
        mExecutor.scheduleAtFixedRate({ guard { logWindow() } }, LOG_PERIOD_MS, LOG_PERIOD_MS, TimeUnit.MILLISECONDS)
        registerPackageReceiver()
        mExecutor.scheduleWithFixedDelay({ guard { connect() } }, 0, RETRY_MS, TimeUnit.MILLISECONDS)
        Log.i(TAG, "microphone array: ${MicArrayDecoder.FORMAT} on $TOPIC_ARRAY_AUDIO and " +
            "$TOPIC_ARRAY_AUDIO_STAMPED, channel $monoChannel as " +
            "$MONO_FORMAT on $TOPIC_AUDIO and $TOPIC_AUDIO_STAMPED, chunks of $CHUNK_FRAMES frames, " +
            "from the helper $HELPER_PACKAGE, protocol ${MicProtocol.BRIDGE}; echo canceller " + when {
                !aec -> "off"
                mAecUnavailable != null -> "unavailable: $mAecUnavailable"
                else -> "on: ${AecFramer.OUTPUT_FORMAT} on $TOPIC_CLEAN_AUDIO and $TOPIC_CLEAN_AUDIO_STAMPED"
            })
    }

    /**
     * Loads and creates the canceller and its publishers. On failure the clean topics are not
     * created and the raw ones carry on.
     */
    private fun startCanceller() {
        val canceller = try {
            EchoCanceller.load()?.let { throw IllegalStateException(it) }
            EchoCanceller.create(MicArrayDecoder.SAMPLE_RATE, AecFramer.CAPTURE_CHANNELS.size)
        } catch (t: Throwable) {
            mAecUnavailable = t.message ?: t.toString()
            Log.e(TAG, "echo canceller unavailable, publishing the raw array only", t)
            return
        }
        mCleanPublisher = node.node.createPublisher(
            audio_common_msgs.msg.AudioData::class.java, TOPIC_CLEAN_AUDIO, reliableKeepLast(AUDIO_HISTORY)
        )
        mCleanStampedPublisher = node.node.createPublisher(
            audio_common_msgs.msg.AudioDataStamped::class.java, TOPIC_CLEAN_AUDIO_STAMPED, reliableKeepLast(AUDIO_HISTORY)
        )
        mCleanInfoPublisher = node.node.createPublisher(audio_common_msgs.msg.AudioInfo::class.java, TOPIC_CLEAN_INFO, infoQos())
        mFramer = AecFramer(canceller, CHUNK_FRAMES, canceller.blockFrames, canceller.delayFrames)
        mCanceller = canceller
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
        mFramer = null
        mCanceller?.let { c ->
            mCanceller = null
            try {
                mAecExecutor.execute { c.close() }
            } catch (e: RejectedExecutionException) {
                // Queue full: the native state leaks, once, at a stop.
            }
        }
        mAecExecutor.shutdown()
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
        mAecGap = true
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
                var stampNs = NO_STAMP
                if (TimeSync.isReady()) {
                    val msg = stamped(c)
                    mArrayStampedPublisher.publish(msg)
                    stampNs = msg.header.stamp.sec * NS_PER_S + msg.header.stamp.nanosec
                }
                if (mFramer != null) offerToCanceller(c.data, stampNs)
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

    /**
     * mLock held. Queues an array chunk for the canceller, with the Jetson stamp of its array
     * message ([NO_STAMP] before the clock syncs). After a gap or a dropped chunk, the next chunk
     * tells the canceller's framing to start afresh.
     */
    private fun offerToCanceller(data: ByteArray, stampNs: Long) {
        val resetFirst = mAecGap
        try {
            mAecExecutor.execute { guard { cancel(data, stampNs, resetFirst) } }
            mAecGap = false
        } catch (e: RejectedExecutionException) {
            if (!mRunning) return
            val n = mAecDropped.incrementAndGet()
            if (n == 1L || n % 100 == 0L) Log.w(TAG, "echo canceller behind by $AEC_QUEUE chunks; $n chunks dropped so far")
            mAecGap = true
        }
    }

    // ---- The canceller's thread (mic-aec). ----

    private fun cancel(data: ByteArray, stampNs: Long, resetFirst: Boolean) {
        val framer = mFramer ?: return
        val canceller = mCanceller ?: return
        if (resetFirst) framer.reset()
        val t0 = processingClockNs()
        val out = framer.push(data, stampNs)
        mAecMeter.add(processingClockNs() - t0)
        mAecErrors = canceller.errors
        val n = mAecChunks.get()
        if (n % AEC_STATS_EVERY == 0L) mAecStats = canceller.stats()
        if (out == null) return
        mAecChunks.incrementAndGet()
        mCleanPublisher.publish(audio_common_msgs.msg.AudioData().setData(out.data))
        if (out.tag != NO_STAMP) {
            mCleanStampedPublisher.publish(audio_common_msgs.msg.AudioDataStamped().also { msg ->
                msg.header.frameId = FRAME_ID
                msg.header.stamp.sec = (out.tag / NS_PER_S).toInt()
                msg.header.stamp.nanosec = (out.tag % NS_PER_S).toInt()
                msg.audio.data = out.data
            })
        }
    }

    private fun processingClockNs(): Long = if (mUseThreadCpu) Debug.threadCpuTimeNanos() else System.nanoTime()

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
        if (mFramer != null) mCleanInfoPublisher.publish(info(AecFramer.OUTPUT_FORMAT))
    }

    private fun logWindow() {
        val w = mMeter.take(System.nanoTime())
        mLastWindow = w
        val a = mAecMeter.take(System.nanoTime())
        mLastAecWindow = a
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
        if (mFramer != null) {
            val st = mAecStats
            Log.i(TAG, String.format(Locale.ROOT,
                "echo canceller %.1f s: %d chunks, %.2f ms mean, %.2f ms max per chunk (%s), %.1f %% of a core; " +
                    "ERL %.1f dB, ERLE %.1f dB, delay %.0f ms; totals: %d clean chunks, %d errors, %d dropped chunks",
                a.spanNs / 1e9, a.chunks, a.meanMs, a.maxMs, if (mUseThreadCpu) "thread CPU" else "wall time",
                a.percentOfCore, st?.erlDb ?: Double.NaN, st?.erleDb ?: Double.NaN, st?.delayMs ?: Double.NaN,
                mAecChunks.get(), mAecErrors, mAecDropped.get()))
        }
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
                    aec = aecHealth(now),
                )
            )
        )
    }

    private fun aecHealth(now: Long): AudioStatus.AecHealth? {
        if (!aec) return null
        mAecUnavailable?.let { return AudioStatus.AecHealth(unavailable = it, window = null, chunks = 0, errors = 0, droppedChunks = 0) }
        val st = mAecStats
        return AudioStatus.AecHealth(
            unavailable = null,
            window = mLastAecWindow,
            chunks = mAecChunks.get(),
            errors = mAecErrorWindow.update(now, mAecErrors),
            droppedChunks = mAecDroppedWindow.update(now, mAecDropped.get()),
            erlDb = st?.erlDb ?: Double.NaN,
            erleDb = st?.erleDb ?: Double.NaN,
            delayMs = st?.delayMs ?: Double.NaN,
        )
    }

    /** One StreamStats line: cumulative counts since the app started. */
    fun statsLine(): String =
        "audio mic helper=${mHelper.label} bytes=${mMeter.totalBytes()} mono_chunks=${mChunks.get()} " +
            "resyncs=$mResyncs skipped_words=$mSkippedWords lost_buffers=${mLostBuffers.get()} " +
            "dropped_chunks=${mDroppedChunks.get()} aec=${aecLabel()} aec_chunks=${mAecChunks.get()} " +
            "aec_errors=$mAecErrors aec_dropped_chunks=${mAecDropped.get()}${mError?.let { " error=$it" } ?: ""}"

    private fun aecLabel() = when {
        !aec -> "off"
        mAecUnavailable != null -> "unavailable"
        else -> "on"
    }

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
        const val TOPIC_CLEAN_AUDIO = "/loomo/mic/clean/audio"
        const val TOPIC_CLEAN_AUDIO_STAMPED = "/loomo/mic/clean/audio_stamped"
        const val TOPIC_CLEAN_INFO = "/loomo/mic/clean/audio_info"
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
        /** Chunks waiting for the canceller before new ones are dropped: 32 x 32 ms, about 1 s. */
        const val AEC_QUEUE = 32
        /** AEC3's statistics are read every this many chunks (about 1 s). */
        private const val AEC_STATS_EVERY = 31L
        /** The canceller's tag for a chunk without a Jetson stamp (before the clock syncs). */
        private const val NO_STAMP = -1L
        const val INFO_HISTORY = 1
    }
}
