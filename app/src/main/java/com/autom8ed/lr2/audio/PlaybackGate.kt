package com.autom8ed.lr2.audio

/**
 * When the speaker starts and stops, and when it ran dry, from the writer thread's point of view.
 * Plain Kotlin, times in nanoseconds of a monotonic clock, so it is unit-tested on the JVM.
 *
 *  - IDLE: the AudioTrack is paused and flushed. Incoming audio waits in the queue until
 *    [prebufferBytes] are there, or the first of it has waited [prebufferNs] (a sound shorter
 *    than the prebuffer still plays).
 *  - PLAYING: every chunk written extends the estimated end of the audio written so far. When
 *    nothing more has come [idleNs] after that end, the track is paused and flushed (IDLE).
 *  - An underrun is a chunk written after the estimated end plus [underrunToleranceNs], while
 *    PLAYING: the track had nothing to play in between. The end of a sound is not an underrun;
 *    the stop after [idleNs] ends the episode.
 *
 * The end is estimated on the wall: start time plus the duration of everything written since,
 * with any gap added. AudioTrack's own output latency is not counted, so the estimate errs early
 * and a gap shorter than that latency may be counted though nothing was heard.
 */
class PlaybackGate(
    val prebufferBytes: Int,
    val prebufferNs: Long = 100_000_000L,
    val idleNs: Long = 300_000_000L,
    val underrunToleranceNs: Long = 20_000_000L,
) {
    enum class State { IDLE, PLAYING }

    var state: State = State.IDLE
        private set

    /** Underruns since construction (never reset). */
    var underruns: Long = 0
        private set

    /** Starts since construction (never reset). */
    var starts: Long = 0
        private set

    private var firstQueuedNs: Long? = null
    private var endOfAudioNs: Long = 0

    /** IDLE only: true when the [queuedBytes] waiting at [nowNs] should start playback. */
    fun shouldStart(queuedBytes: Int, nowNs: Long): Boolean {
        if (state != State.IDLE) return false
        if (queuedBytes <= 0) {
            firstQueuedNs = null
            return false
        }
        val first = firstQueuedNs ?: nowNs.also { firstQueuedNs = it }
        return queuedBytes >= prebufferBytes || nowNs - first >= prebufferNs
    }

    /** The track was started (play()) at [nowNs]. */
    fun onStarted(nowNs: Long) {
        state = State.PLAYING
        starts++
        endOfAudioNs = nowNs
        firstQueuedNs = null
    }

    /** [durationNs] of audio was written at [nowNs]. Returns true if it ended an underrun. */
    fun onWritten(durationNs: Long, nowNs: Long): Boolean {
        if (state != State.PLAYING) return false
        val underrun = nowNs > endOfAudioNs + underrunToleranceNs
        if (underrun) underruns++
        endOfAudioNs = maxOf(endOfAudioNs, nowNs) + durationNs
        return underrun
    }

    /** PLAYING only: true when nothing has been written for [idleNs] after the audio ran out. */
    fun shouldStop(nowNs: Long): Boolean = state == State.PLAYING && nowNs >= endOfAudioNs + idleNs

    /** The track was paused and flushed. */
    fun onStopped() {
        state = State.IDLE
        firstQueuedNs = null
    }

    /** Nanoseconds of written audio still to play at [nowNs] (0 when IDLE or run dry). */
    fun aheadNs(nowNs: Long): Long = if (state == State.PLAYING) maxOf(0L, endOfAudioNs - nowNs) else 0L
}
