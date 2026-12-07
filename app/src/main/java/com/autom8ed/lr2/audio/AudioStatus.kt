package com.autom8ed.lr2.audio

import com.autom8ed.lr2.LoomoStatus
import com.autom8ed.lr2.LoomoStatus.ERROR
import com.autom8ed.lr2.LoomoStatus.OK
import com.autom8ed.lr2.LoomoStatus.Status
import com.autom8ed.lr2.LoomoStatus.WARN
import java.util.Locale

/**
 * The audio statuses on /diagnostics, as plain values (like [LoomoStatus]): the speaker stream,
 * the microphone and the robot's text to speech. Every message carries the reading and the
 * threshold it was judged against.
 */
object AudioStatus {
    const val SPEAKER = LoomoStatus.PREFIX + "Speaker"
    const val MICROPHONE = LoomoStatus.PREFIX + "Microphone"
    const val TTS = LoomoStatus.PREFIX + "Text to speech"

    /** The window the counts are taken over, in seconds. */
    const val WINDOW_S = 10

    /** Below this share of the expected byte rate, a streaming microphone is WARN. */
    const val CAPTURE_WARN_FRACTION = 0.9

    /** The capture rate is judged only over at least this many seconds of streaming. */
    const val CAPTURE_MIN_SPAN_S = 2.0

    data class SpeakerHealth(
        val format: PcmFormat,
        /** False while the default format is used because no audio_info has arrived. */
        val formatFromInfo: Boolean,
        /** Why the last audio_info was refused; null when the format is accepted. */
        val refused: String?,
        /** The last AudioTrack failure, while it lasts. */
        val trackError: String?,
        val playing: Boolean,
        val queuedMs: Int,
        val capacityMs: Int,
        val underruns: Long,
        val droppedChunks: Long,
        val refusedChunks: Long,
    )

    fun speaker(h: SpeakerHealth): Status {
        val problems = ArrayList<Pair<Byte, String>>()
        if (h.refused != null) {
            problems += ERROR to "Format refused: ${h.refused}; ${h.refusedChunks} chunks refused in $WINDOW_S s"
        }
        if (h.trackError != null) problems += ERROR to "AudioTrack failed: ${h.trackError}"
        if (h.underruns > 0) problems += WARN to "Underruns ${h.underruns} in $WINDOW_S s (WARN above 0)"
        if (h.droppedChunks > 0) {
            problems += WARN to "Dropped ${h.droppedChunks} chunks in $WINDOW_S s, queue full at ${h.capacityMs} ms (WARN above 0)"
        }
        val values = listOf(
            "format" to h.format.toString() + if (h.formatFromInfo) "" else " (default, no audio_info yet)",
            "state" to if (h.playing) "playing" else "idle",
            "queue_ms" to h.queuedMs.toString(),
            "queue_capacity_ms" to h.capacityMs.toString(),
            "underruns_${WINDOW_S}s" to h.underruns.toString(),
            "dropped_chunks_${WINDOW_S}s" to h.droppedChunks.toString(),
            "refused_chunks_${WINDOW_S}s" to h.refusedChunks.toString(),
        )
        if (problems.isNotEmpty()) {
            return Status(SPEAKER, problems.maxOf { it.first }, problems.joinToString("; ") { it.second }, values)
        }
        val state = if (h.playing) "Playing, queue ${h.queuedMs} ms of ${h.capacityMs} ms" else "Idle"
        return Status(SPEAKER, OK, "$state; underruns 0 in $WINDOW_S s (WARN above 0)", values)
    }

    enum class MicMode(val label: String) { OFF("off"), WAKEUP("wake-up"), STREAMING("streaming") }

    data class MicHealth(
        val bound: Boolean,
        val mode: MicMode,
        /** The last failure to switch modes, or a wake-up error, while it lasts. */
        val error: String?,
        val format: PcmFormat,
        /** Bytes per second measured while streaming; null when not streaming. */
        val measuredBytesPerSecond: Double?,
        /** Seconds the measurement covers. */
        val spanS: Double,
        val wakeups: Long,
    )

    fun microphone(h: MicHealth): Status {
        val expected = h.format.bytesPerSecond
        val values = ArrayList<Pair<String, String>>().apply {
            add("bound" to h.bound.toString())
            add("mode" to h.mode.label)
            add("format" to h.format.toString() + " (configured, not measured)")
            add("expected_bytes_per_s" to expected.toString())
            if (h.measuredBytesPerSecond != null) {
                add("measured_bytes_per_s" to String.format(Locale.ROOT, "%.0f", h.measuredBytesPerSecond))
            }
            add("wake_words" to h.wakeups.toString())
        }
        if (!h.bound) return Status(MICROPHONE, ERROR, "Not bound to Segway's voice service", values)
        if (h.error != null) return Status(MICROPHONE, ERROR, h.error, values)
        val threshold = "WARN below ${(CAPTURE_WARN_FRACTION * 100).toInt()} % of ${kbps(expected.toDouble())}"
        if (h.mode == MicMode.STREAMING) {
            val measured = h.measuredBytesPerSecond
            if (measured == null || h.spanS < CAPTURE_MIN_SPAN_S) {
                return Status(MICROPHONE, OK, "Streaming, capture rate not measured yet ($threshold)", values)
            }
            val level = if (measured < CAPTURE_WARN_FRACTION * expected) WARN else OK
            return Status(MICROPHONE, level, "Streaming, capture ${kbps(measured)} ($threshold)", values)
        }
        if (h.mode == MicMode.WAKEUP) {
            return Status(
                MICROPHONE, OK,
                "Wake-up mode, ${h.wakeups} wake words; streams while /loomo/mic/audio has a subscriber",
                values
            )
        }
        return Status(MICROPHONE, WARN, "Neither streaming nor in wake-up mode", values)
    }

    data class TtsHealth(
        val bound: Boolean,
        val said: Long,
        val errors: Long,
        val lastError: String?,
    )

    fun tts(h: TtsHealth): Status {
        val values = listOf(
            "bound" to h.bound.toString(),
            "said" to h.said.toString(),
            "errors_${WINDOW_S}s" to h.errors.toString(),
        )
        if (!h.bound) return Status(TTS, ERROR, "Not bound to Segway's speech service", values)
        if (h.errors > 0) {
            return Status(TTS, WARN, "Errors ${h.errors} in $WINDOW_S s (WARN above 0), last: ${h.lastError}", values)
        }
        return Status(TTS, OK, "Bound, ${h.said} phrases said; errors 0 in $WINDOW_S s (WARN above 0)", values)
    }

    /** "32.0 KB/s" (1 KB = 1000 bytes). */
    fun kbps(bytesPerSecond: Double): String = String.format(Locale.ROOT, "%.1f KB/s", bytesPerSecond / 1000.0)
}
