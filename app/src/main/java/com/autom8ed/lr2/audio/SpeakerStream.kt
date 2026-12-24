package com.autom8ed.lr2.audio

import android.media.AudioFormat
import android.media.AudioManager
import android.media.AudioTrack
import android.util.Log
import com.autom8ed.lr2.LoomoStatus
import com.autom8ed.lr2.RosNode
import com.autom8ed.lr2.vision.reliableKeepLast
import java.util.concurrent.atomic.AtomicLong

/**
 * Plays PCM audio streamed from ROS on the Loomo's speaker, in the layout of ros-drivers
 * audio_common (`audio_capture` with `format:=wave` publishes exactly this):
 *  - [TOPIC_INFO] (audio_common_msgs/AudioInfo): the format. Only coding_format "wave" with
 *    sample_format "S16LE", 8-48 kHz, mono or stereo plays; any other format is refused, its
 *    audio dropped and counted, and the speaker status on /diagnostics is ERROR until an accepted
 *    format arrives. Before the first AudioInfo the speaker assumes [PcmFormat.DEFAULT].
 *  - [TOPIC_AUDIO] (audio_common_msgs/AudioData): the samples, in chunks of any size.
 *
 * The subscription only queues the chunk. A writer thread feeds an AudioTrack (MODE_STREAM,
 * STREAM_MUSIC, so Android mixes it with the SDK's text to speech):
 *  - the queue holds [QUEUE_MS] of audio; on overflow the oldest is dropped and counted;
 *  - silence counts as no data: a chunk whose samples are all within the silence threshold of
 *    zero (BridgeConfig `audio.speaker.silence_threshold`, default 0, see [SilenceDetector]).
 *    audio_capture on an ALSA loopback publishes zeros all the time while nothing plays;
 *  - while paused, silent chunks are dropped, not queued. Playback starts once [PREBUFFER_MS]
 *    of audio from the first non-silent chunk on are held (or that chunk has waited that long);
 *  - after [IDLE_MS] without data (once the written audio ran out) or [IDLE_MS] of silence, the
 *    track is paused and flushed.
 * Nothing assumes a chunk size (audio_capture's are ~10 ms). See [PlaybackGate].
 *
 * Android's first playback after a boot stalls for over a second, longer than the queue holds, so
 * the first sound would be lost. The writer therefore starts with a [WarmUp]: digital silence,
 * until the output runs.
 *
 * The volume is set on [SpeakerVolume.TOPIC] (see [SpeakerVolume]) and reported in this status.
 *
 * Both topics are inputs of the app: they make the robot emit sound, and only the user or a node
 * acting for the user publishes them.
 */
class SpeakerStream(node: RosNode, silenceThreshold: Int = 0, private val mVolume: SpeakerVolume? = null) {

    private val mSilence = SilenceDetector(silenceThreshold)

    /** Everything that depends on the format; replaced as a whole when the format changes. */
    private class Stream(val format: PcmFormat) {
        val queue = ChunkQueue(format.bytesFor(QUEUE_MS), format.frameBytes)
        val aligner = FrameAligner(format.frameBytes)
        val gate = PlaybackGate(prebufferBytes = format.bytesFor(PREBUFFER_MS))
    }

    @Volatile private var mStream = Stream(PcmFormat.DEFAULT)
    @Volatile private var mFormatFromInfo = false
    @Volatile private var mRefused: String? = null
    @Volatile private var mTrackError: String? = null
    @Volatile private var mRunning = true

    private val mChunks = AtomicLong()
    private val mDropped = AtomicLong()
    private val mRefusedChunks = AtomicLong()
    private val mUnderruns = AtomicLong()
    private val mSilentSkipped = AtomicLong()
    private val mSilenceStops = AtomicLong()

    // Read by the diagnostics thread only.
    private val mUnderrunWindow = WindowCounter(AudioStatus.WINDOW_S * NS_PER_S)
    private val mDroppedWindow = WindowCounter(AudioStatus.WINDOW_S * NS_PER_S)
    private val mRefusedWindow = WindowCounter(AudioStatus.WINDOW_S * NS_PER_S)

    private val mThread = Thread({ writerLoop() }, "speaker-writer").apply { isDaemon = true }

    init {
        mThread.start()
        node.node.createSubscription(
            audio_common_msgs.msg.AudioInfo::class.java, TOPIC_INFO,
            { msg: audio_common_msgs.msg.AudioInfo -> onInfo(msg) },
            reliableKeepLast(INFO_HISTORY)
        )
        node.node.createSubscription(
            audio_common_msgs.msg.AudioData::class.java, TOPIC_AUDIO,
            { msg: audio_common_msgs.msg.AudioData -> onAudio(msg) },
            reliableKeepLast(AUDIO_HISTORY)
        )
        Log.i(TAG, "speaker on $TOPIC_AUDIO, format from $TOPIC_INFO (default ${PcmFormat.DEFAULT}), " +
            "queue $QUEUE_MS ms, prebuffer $PREBUFFER_MS ms, pause after $IDLE_MS ms of no data or silence " +
            "(silence threshold ${mSilence.threshold})")
    }

    private fun onInfo(msg: audio_common_msgs.msg.AudioInfo) {
        if (!mRunning) return
        val parsed = PcmFormat.parse(
            channels = msg.channels.toInt() and 0xFF,
            sampleRate = msg.sampleRate,
            sampleFormat = msg.sampleFormat,
            codingFormat = msg.codingFormat,
            maxChannels = MAX_CHANNELS,
        )
        when (parsed) {
            is PcmFormat.Parsed.Refused -> {
                if (mRefused != parsed.reason) Log.e(TAG, "audio_info refused: ${parsed.reason}; dropping the audio")
                mRefused = parsed.reason
            }
            is PcmFormat.Parsed.Accepted -> {
                if (mRefused != null) Log.i(TAG, "audio_info accepted again: ${parsed.format}")
                mRefused = null
                mFormatFromInfo = true
                if (parsed.format != mStream.format) {
                    Log.i(TAG, "format ${mStream.format} -> ${parsed.format}")
                    mStream = Stream(parsed.format)
                }
            }
        }
    }

    private fun onAudio(msg: audio_common_msgs.msg.AudioData) {
        if (!mRunning) return
        val data = msg.data ?: return
        if (data.isEmpty()) return
        mChunks.incrementAndGet()
        if (mRefused != null) {
            mRefusedChunks.incrementAndGet()
            return
        }
        val s = mStream
        if (s.gate.dropAtProducer(mSilence.isSilent(data))) {
            mSilentSkipped.incrementAndGet()
            return
        }
        val dropped = s.queue.offer(data)
        if (dropped > 0) {
            val total = mDropped.addAndGet(dropped.toLong())
            // The first drop of an episode is worth a line; the diagnostics count the rest.
            if (total == dropped.toLong() || total % 100 < dropped) {
                Log.w(TAG, "speaker queue full ($QUEUE_MS ms): dropped $dropped oldest chunks ($total so far)")
            }
        }
    }

    private fun writerLoop() {
        var current: Stream? = null
        var track: AudioTrack? = null
        // While paused: the chunks held for the prebuffer, from the first non-silent one on.
        val held = ArrayList<ByteArray>()
        var heldBytes = 0
        try {
            val first = mStream
            current = first
            track = createTrack(first.format)?.also { warmUp(it, first.format) }
            while (mRunning) {
                val s = mStream
                if (s !== current) {
                    track?.let { releaseTrack(it) }
                    track = null
                    current = s
                    held.clear()
                    heldBytes = 0
                }
                if (s.gate.state == PlaybackGate.State.IDLE) {
                    val chunk = s.queue.poll(if (heldBytes > 0) PREBUFFER_POLL_MS else POLL_MS)
                    if (chunk != null) {
                        if (s.gate.keepWhileIdle(mSilence.isSilent(chunk), heldBytes, System.nanoTime())) {
                            held.add(chunk)
                            heldBytes += chunk.size
                        } else {
                            mSilentSkipped.incrementAndGet()
                        }
                    }
                    if (!s.gate.shouldStart(heldBytes, System.nanoTime())) continue
                    val t = track ?: createTrack(s.format)
                    if (t == null) {
                        // Logged; drop what waits and try again later rather than spin.
                        held.clear()
                        heldBytes = 0
                        s.gate.onStopped()
                        s.queue.clear()
                        Thread.sleep(TRACK_RETRY_MS)
                        continue
                    }
                    track = t
                    t.play()
                    s.gate.onStarted(System.nanoTime())
                    for (c in held) write(s, t, c)
                    held.clear()
                    heldBytes = 0
                    continue
                }
                val t = track ?: continue
                val chunk = s.queue.poll(POLL_MS)
                if (chunk != null) write(s, t, chunk)
                if (s.gate.shouldStop(System.nanoTime())) {
                    t.pause()
                    t.flush()
                    val before = s.gate.silenceStops
                    s.gate.onStopped()
                    if (s.gate.silenceStops > before) mSilenceStops.incrementAndGet()
                    s.aligner.reset()
                }
            }
        } catch (e: InterruptedException) {
            // stop()
        } catch (t: Throwable) {
            Log.e(TAG, "speaker writer failed; no more playback until the app restarts", t)
            mTrackError = t.toString()
        } finally {
            track?.let { releaseTrack(it) }
        }
    }

    /** Writer thread, before the first sound: takes the output's slow first start on silence. */
    private fun warmUp(t: AudioTrack, format: PcmFormat) {
        val start = System.nanoTime()
        t.play()
        val result = WarmUp.run(
            chunk = ByteArray(format.bytesFor(WARM_UP_CHUNK_MS)),
            maxChunks = WARM_UP_MAX_MS / WARM_UP_CHUNK_MS,
            write = { if (mRunning) t.write(it, 0, it.size) else 0 },
            framesPlayed = { t.playbackHeadPosition },
        )
        t.pause()
        t.flush()
        val ms = (System.nanoTime() - start) / 1_000_000
        if (result.started) {
            Log.i(TAG, "speaker warm-up: the output started after $ms ms (${result.chunks * WARM_UP_CHUNK_MS} ms of silence written)")
        } else if (mRunning) {
            Log.w(TAG, "speaker warm-up: the output had not started after $ms ms; the first sound may be cut off")
        }
    }

    /** Writer thread, PLAYING: one chunk to the track, accounted in the gate. */
    private fun write(s: Stream, t: AudioTrack, chunk: ByteArray) {
        val aligned = s.aligner.align(chunk) ?: return
        val silent = mSilence.isSilent(aligned)
        if (s.gate.onWritten(s.format.durationNs(aligned.size), System.nanoTime(), silent)) {
            val n = mUnderruns.incrementAndGet()
            if (n == 1L || n % 100 == 0L) Log.w(TAG, "speaker underrun: the queue ran dry while playing ($n so far)")
        }
        writeFully(t, aligned)
    }

    private fun writeFully(t: AudioTrack, data: ByteArray) {
        var off = 0
        while (off < data.size && mRunning) {
            val n = t.write(data, off, data.size - off)
            if (n < 0) {
                mTrackError = "AudioTrack.write returned $n"
                Log.e(TAG, "AudioTrack.write returned $n; dropping ${data.size - off} bytes")
                return
            }
            if (n == 0) {
                // Paused or stopped under us; do not spin.
                return
            }
            off += n
        }
        mTrackError = null
    }

    @Suppress("DEPRECATION") // AudioTrack.Builder needs API 23; the app runs on API 22.
    private fun createTrack(format: PcmFormat): AudioTrack? {
        val mask = if (format.channels == 1) AudioFormat.CHANNEL_OUT_MONO else AudioFormat.CHANNEL_OUT_STEREO
        val min = AudioTrack.getMinBufferSize(format.sampleRate, mask, AudioFormat.ENCODING_PCM_16BIT)
        if (min <= 0) {
            mTrackError = "getMinBufferSize($format) returned $min"
            Log.e(TAG, "AudioTrack cannot play $format: getMinBufferSize returned $min")
            return null
        }
        val size = maxOf(min, format.bytesFor(TRACK_BUFFER_MS))
        return try {
            val t = AudioTrack(
                AudioManager.STREAM_MUSIC, format.sampleRate, mask, AudioFormat.ENCODING_PCM_16BIT,
                size, AudioTrack.MODE_STREAM
            )
            if (t.state != AudioTrack.STATE_INITIALIZED) {
                t.release()
                mTrackError = "AudioTrack not initialised for $format"
                Log.e(TAG, "AudioTrack not initialised for $format (buffer $size bytes)")
                null
            } else {
                mTrackError = null
                Log.i(TAG, "AudioTrack for $format, buffer $size bytes (${format.durationNs(size) / 1_000_000} ms, min $min), " +
                    "output ${AudioTrack.getNativeOutputSampleRate(AudioManager.STREAM_MUSIC)} Hz")
                t
            }
        } catch (e: Exception) {
            mTrackError = e.toString()
            Log.e(TAG, "AudioTrack for $format failed", e)
            null
        }
    }

    private fun releaseTrack(t: AudioTrack) {
        try {
            if (t.playState != AudioTrack.PLAYSTATE_STOPPED) {
                t.pause()
                t.flush()
            }
            t.release()
        } catch (e: Exception) {
            Log.w(TAG, "AudioTrack release failed", e)
        }
    }

    fun stop() {
        mRunning = false
        mThread.interrupt()
        try {
            mThread.join(STOP_JOIN_MS)
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    /** The speaker's status for /diagnostics. Call from one thread (the diagnostics tick). */
    fun statuses(): List<LoomoStatus.Status> {
        val now = System.nanoTime()
        val s = mStream
        val bps = s.format.bytesPerSecond
        return listOf(
            AudioStatus.speaker(
                AudioStatus.SpeakerHealth(
                    format = s.format,
                    formatFromInfo = mFormatFromInfo,
                    refused = mRefused,
                    trackError = mTrackError,
                    playing = s.gate.state == PlaybackGate.State.PLAYING,
                    queuedMs = (s.queue.queuedBytes().toLong() * 1000 / bps).toInt(),
                    capacityMs = (s.queue.capacityBytes.toLong() * 1000 / bps).toInt(),
                    underruns = mUnderrunWindow.update(now, mUnderruns.get()),
                    droppedChunks = mDroppedWindow.update(now, mDropped.get()),
                    refusedChunks = mRefusedWindow.update(now, mRefusedChunks.get()),
                    volume = mVolume?.reading(),
                    volumeStream = SpeakerVolume.STREAM_NAME,
                    volumeError = mVolume?.error,
                )
            )
        )
    }

    /** One StreamStats line: cumulative counts since the app started. */
    fun statsLine(): String {
        val s = mStream
        return "audio speaker state=${s.gate.state} format=${s.format}${if (mFormatFromInfo) "" else " (default)"} " +
            "queue=${s.queue.queuedBytes()} B chunks=${mChunks.get()} dropped=${mDropped.get()} " +
            "underruns=${mUnderruns.get()} silent_skipped=${mSilentSkipped.get()} silence_stops=${mSilenceStops.get()} refused=${mRefusedChunks.get()}${mRefused?.let { " ($it)" } ?: ""}"
    }

    companion object {
        private const val TAG = "Audio"
        const val TOPIC_AUDIO = "/loomo/speaker/audio"
        const val TOPIC_INFO = "/loomo/speaker/audio_info"
        const val QUEUE_MS = 500
        const val PREBUFFER_MS = 100
        const val IDLE_MS = 300
        /** The AudioTrack's own buffer, at least the platform minimum. */
        const val TRACK_BUFFER_MS = 100
        const val MAX_CHANNELS = 2
        /** The warm-up writes silence in chunks this long, and at most [WARM_UP_MAX_MS] of it. */
        const val WARM_UP_CHUNK_MS = 20
        const val WARM_UP_MAX_MS = 1000
        /**
         * Chunks DDS keeps: 50 is 0.5 s of audio_capture's ~10 ms chunks (more for larger ones),
         * as much as the queue holds, so a burst is not lost before it reaches the queue.
         */
        const val AUDIO_HISTORY = 50
        /**
         * audio_capture offers audio_info reliable, transient local, depth 1, and repeats it every
         * 5 s. The subscription stays volatile, which matches any publisher's durability (a
         * transient-local subscription would not match a volatile publisher); the format then
         * arrives within 5 s, and until then the default is used.
         */
        const val INFO_HISTORY = 5
        private const val POLL_MS = 20L
        private const val PREBUFFER_POLL_MS = 5L
        private const val TRACK_RETRY_MS = 1000L
        private const val STOP_JOIN_MS = 500L
        private const val NS_PER_S = 1_000_000_000L
    }
}
