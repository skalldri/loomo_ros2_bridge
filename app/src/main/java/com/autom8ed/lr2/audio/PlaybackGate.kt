package com.autom8ed.lr2.audio

/**
 * When the speaker starts and stops, and when it ran dry, from the writer thread's point of view.
 * Plain Kotlin, times in nanoseconds of a monotonic clock, so it is unit-tested on the JVM.
 * Silence (see [SilenceDetector]) counts as no data: the producer may stream zeros all the time.
 *
 *  - IDLE: the AudioTrack is paused and flushed. Silent chunks are dropped ([keepWhileIdle],
 *    [dropAtProducer]). The first non-silent chunk is held, with everything after it, until
 *    [prebufferBytes] are held or the first has waited [prebufferNs] (a sound shorter than the
 *    prebuffer still plays).
 *  - PLAYING: every chunk written extends the estimated end of the audio written so far. The
 *    track is paused and flushed (IDLE) when nothing more has come [idleNs] after that end, or
 *    when the last [idleNs] of audio written were all silent.
 *  - An underrun is a chunk written after the estimated end plus [underrunToleranceNs], while
 *    PLAYING: the track had nothing to play in between. The end of a sound is not an underrun;
 *    the stop after [idleNs] ends the episode.
 *
 * The end is estimated on the wall: start time plus the duration of everything written since,
 * with any gap added. AudioTrack's own output latency is not counted, so the estimate errs early
 * and a gap shorter than that latency may be counted though nothing was heard.
 *
 * Nothing here assumes a chunk size: audio_capture sends ~10 ms chunks (320 bytes at 16 kHz
 * mono), so the 100 ms prebuffer is about ten of them.
 */
class PlaybackGate(
    val prebufferBytes: Int,
    val prebufferNs: Long = 100_000_000L,
    val idleNs: Long = 300_000_000L,
    val underrunToleranceNs: Long = 20_000_000L,
) {
    enum class State { IDLE, PLAYING }

    /** Written by the writer thread, read by the producer ([dropAtProducer]) and diagnostics. */
    @Volatile var state: State = State.IDLE
        private set

    /** IDLE and holding sound for the prebuffer. Read by the producer. */
    @Volatile var holding: Boolean = false
        private set

    /** Underruns since construction (never reset). */
    var underruns: Long = 0
        private set

    /** Starts since construction (never reset). */
    var starts: Long = 0
        private set

    /** Stops on silence (rather than on no data) since construction (never reset). */
    var silenceStops: Long = 0
        private set

    private var firstHeldNs: Long? = null
    private var endOfAudioNs: Long = 0
    private var silentRunNs: Long = 0

    /**
     * Producer side: true when a chunk can be dropped without queueing it, because it is silent
     * and the speaker is paused with nothing held. A race with the writer only means one silent
     * chunk is queued, and [keepWhileIdle] drops it there.
     */
    fun dropAtProducer(silent: Boolean): Boolean = silent && state == State.IDLE && !holding

    /**
     * IDLE only: whether to hold a chunk for the prebuffer. A silent chunk is dropped unless sound
     * is already held (then it is part of the sound, e.g. a pause between words).
     */
    fun keepWhileIdle(silent: Boolean, heldBytes: Int, nowNs: Long): Boolean {
        if (state != State.IDLE) return true
        if (silent && heldBytes <= 0) return false
        if (firstHeldNs == null) firstHeldNs = nowNs
        holding = true
        return true
    }

    /** IDLE only: true when the [heldBytes] held at [nowNs] should start playback. */
    fun shouldStart(heldBytes: Int, nowNs: Long): Boolean {
        if (state != State.IDLE) return false
        val first = firstHeldNs
        if (heldBytes <= 0 || first == null) return false
        return heldBytes >= prebufferBytes || nowNs - first >= prebufferNs
    }

    /** The track was started (play()) at [nowNs]. */
    fun onStarted(nowNs: Long) {
        state = State.PLAYING
        starts++
        endOfAudioNs = nowNs
        silentRunNs = 0
        firstHeldNs = null
        holding = false
    }

    /**
     * [durationNs] of audio, [silent] or not, was written at [nowNs]. Returns true if it ended an
     * underrun.
     */
    fun onWritten(durationNs: Long, nowNs: Long, silent: Boolean = false): Boolean {
        if (state != State.PLAYING) return false
        val underrun = nowNs > endOfAudioNs + underrunToleranceNs
        if (underrun) underruns++
        endOfAudioNs = maxOf(endOfAudioNs, nowNs) + durationNs
        silentRunNs = if (silent) silentRunNs + durationNs else 0
        return underrun
    }

    /** PLAYING only: true after [idleNs] without data after the audio ran out, or of silence. */
    fun shouldStop(nowNs: Long): Boolean =
        state == State.PLAYING && (nowNs >= endOfAudioNs + idleNs || silentRunNs >= idleNs)

    /** The track was paused and flushed. */
    fun onStopped() {
        if (state == State.PLAYING && silentRunNs >= idleNs) silenceStops++
        state = State.IDLE
        firstHeldNs = null
        holding = false
        silentRunNs = 0
    }

    /** Nanoseconds of written audio still to play at [nowNs] (0 when IDLE or run dry). */
    fun aheadNs(nowNs: Long): Long = if (state == State.PLAYING) maxOf(0L, endOfAudioNs - nowNs) else 0L
}
