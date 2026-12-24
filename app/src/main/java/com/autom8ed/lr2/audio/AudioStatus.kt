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

    /** The mic-array helper's package (the mic module). */
    const val HELPER_PACKAGE = "com.autom8ed.lr2.mic"

    /** Below this share of the expected byte rate, a streaming microphone is WARN. */
    const val CAPTURE_WARN_FRACTION = 0.9

    /** The capture rate is judged only over at least this many seconds of streaming. */
    const val CAPTURE_MIN_SPAN_S = 2.0

    /** Above this share of one core, the echo canceller is WARN (it needs 100 % to keep up). */
    const val AEC_CPU_WARN_PERCENT = 50.0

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
        /** The speaker volume read back from Android; null when not known. */
        val volume: VolumeLevel.Reading? = null,
        /** The stream the volume is read from (for the values). */
        val volumeStream: String = "music",
        /** The last failure to set the volume, while it lasts. */
        val volumeError: String? = null,
    )

    fun speaker(h: SpeakerHealth): Status {
        val problems = ArrayList<Pair<Byte, String>>()
        if (h.refused != null) {
            problems += ERROR to "Format refused: ${h.refused}; ${h.refusedChunks} chunks refused in $WINDOW_S s"
        }
        if (h.trackError != null) problems += ERROR to "AudioTrack failed: ${h.trackError}"
        if (h.volumeError != null) problems += WARN to "Volume not set: ${h.volumeError}"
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
        ) + if (h.volume == null) emptyList() else listOf(
            "volume" to h.volume.fractionText(),
            "volume_index" to h.volume.index.toString(),
            "volume_max" to h.volume.max.toString(),
            "volume_stream" to h.volumeStream,
        )
        if (problems.isNotEmpty()) {
            return Status(SPEAKER, problems.maxOf { it.first }, problems.joinToString("; ") { it.second }, values)
        }
        val state = if (h.playing) "Playing, queue ${h.queuedMs} ms of ${h.capacityMs} ms" else "Idle"
        return Status(SPEAKER, OK, "$state; underruns 0 in $WINDOW_S s (WARN above 0)", values)
    }

    /** Where the bridge stands with the mic-array helper (package com.autom8ed.lr2.mic). */
    enum class HelperState(val label: String) {
        NOT_INSTALLED("not installed"),
        UNBOUND("not bound"),
        /** Installed and answering, but not speaking the bridge's protocol: not used. */
        MISMATCH("protocol mismatch"),
        BOUND("bound"),
    }

    data class MicHealth(
        val helper: HelperState,
        /** The helper's versionName from PackageManager; null when not installed. */
        val helperVersionName: String?,
        /** The last protocol check; null before the first one. */
        val handshake: MicProtocol.Handshake?,
        /** The last failure to bind or register, while it lasts. */
        val error: String?,
        /** The helper's own report (IMicArray.status), when bound. */
        val helperStatus: String?,
        /** Raw bytes per second received from the helper over the last window; null before one. */
        val measuredBytesPerSecond: Double?,
        /** Seconds the measurement covers. */
        val spanS: Double,
        /** Lost locks on the channel-tag sequence in the last [WINDOW_S] s. */
        val resyncs: Long,
        /** Helper buffers missing from the sequence in the last [WINDOW_S] s. */
        val lostBuffers: Long,
        /** Partial chunks dropped at a gap or a re-registration in the last [WINDOW_S] s. */
        val droppedChunks: Long,
        val monoChannel: Int,
        /** The echo canceller; null when it is off (audio.mic.aec=false). */
        val aec: AecHealth? = null,
    )

    data class AecHealth(
        /** Why the canceller is not running (library or canceller failed); null when it runs. */
        val unavailable: String?,
        /** Processing time over the last window; null before one. */
        val window: ProcessingMeter.Window?,
        /** Chunks published on the clean topics since the start. */
        val chunks: Long,
        /** Blocks the canceller refused in the last [WINDOW_S] s (passed through uncleaned). */
        val errors: Long,
        /** Chunks dropped because the canceller's queue was full, in the last [WINDOW_S] s. */
        val droppedChunks: Long,
        /** AEC3's estimates, NaN when it has none: echo return loss and its enhancement in dB, delay in ms. */
        val erlDb: Double = Double.NaN,
        val erleDb: Double = Double.NaN,
        val delayMs: Double = Double.NaN,
    )

    private fun aecValues(a: AecHealth?): List<Pair<String, String>> {
        if (a == null) return listOf("aec" to "off")
        if (a.unavailable != null) return listOf("aec" to "unavailable", "aec_error" to a.unavailable)
        val out = arrayListOf(
            "aec" to "on",
            "aec_output" to "${AecFramer.OUTPUT_FORMAT}, array channels " + AecFramer.CAPTURE_CHANNELS.joinToString(","),
            "aec_reference_channel" to AecFramer.RENDER_CHANNEL.toString(),
            "aec_chunks" to a.chunks.toString(),
            "aec_errors_${WINDOW_S}s" to a.errors.toString(),
            "aec_dropped_chunks_${WINDOW_S}s" to a.droppedChunks.toString(),
        )
        a.window?.let { w ->
            out += "aec_ms_per_chunk_mean" to String.format(Locale.ROOT, "%.2f", w.meanMs)
            out += "aec_ms_per_chunk_max" to String.format(Locale.ROOT, "%.2f", w.maxMs)
            out += "aec_percent_of_core" to String.format(Locale.ROOT, "%.1f", w.percentOfCore)
        }
        if (!a.erlDb.isNaN()) out += "aec_erl_db" to String.format(Locale.ROOT, "%.1f", a.erlDb)
        if (!a.erleDb.isNaN()) out += "aec_erle_db" to String.format(Locale.ROOT, "%.1f", a.erleDb)
        if (!a.delayMs.isNaN()) out += "aec_delay_ms" to String.format(Locale.ROOT, "%.0f", a.delayMs)
        return out
    }

    /** The echo canceller's problems (WARN), and its part of an OK message. */
    private fun aecProblems(a: AecHealth?): List<String> {
        if (a == null) return emptyList()
        if (a.unavailable != null) return listOf("Echo canceller unavailable (${a.unavailable}), raw array only")
        val out = ArrayList<String>()
        if (a.errors > 0) out += "Echo canceller errors ${a.errors} in $WINDOW_S s (WARN above 0)"
        if (a.droppedChunks > 0) out += "Echo canceller dropped ${a.droppedChunks} chunks in $WINDOW_S s, queue full (WARN above 0)"
        val w = a.window
        if (w != null && w.percentOfCore > AEC_CPU_WARN_PERCENT) {
            out += String.format(Locale.ROOT, "Echo canceller %.1f %% of a core (WARN above %.0f %%)", w.percentOfCore, AEC_CPU_WARN_PERCENT)
        }
        return out
    }

    private fun aecSummary(a: AecHealth?): String {
        if (a == null) return "echo canceller off"
        val w = a.window ?: return "echo canceller on"
        return String.format(Locale.ROOT, "echo canceller %.2f ms per chunk, %.1f %% of a core (WARN above %.0f %%)",
            w.meanMs, w.percentOfCore, AEC_CPU_WARN_PERCENT)
    }

    fun microphone(h: MicHealth): Status {
        val expected = MicArrayDecoder.RAW_BYTES_PER_SECOND.toDouble()
        val values = ArrayList<Pair<String, String>>().apply {
            add("helper" to h.helper.label)
            add("helper_installed" to (h.helper != HelperState.NOT_INSTALLED).toString())
            add("helper_protocol" to when {
                h.handshake == null -> "not checked"
                else -> h.handshake.helperProtocol?.toString() ?: "unknown"
            })
            add("bridge_protocol" to MicProtocol.BRIDGE.toString())
            add("helper_version_name" to (h.helperVersionName ?: "-"))
            if (h.helperStatus != null) add("helper_status" to h.helperStatus)
            add("array_format" to MicArrayDecoder.FORMAT.toString())
            add("mono_channel" to h.monoChannel.toString())
            add("expected_raw_bytes_per_s" to MicArrayDecoder.RAW_BYTES_PER_SECOND.toString())
            if (h.measuredBytesPerSecond != null) {
                add("measured_raw_bytes_per_s" to String.format(Locale.ROOT, "%.0f", h.measuredBytesPerSecond))
            }
            add("resyncs_${WINDOW_S}s" to h.resyncs.toString())
            add("lost_buffers_${WINDOW_S}s" to h.lostBuffers.toString())
            add("dropped_chunks_${WINDOW_S}s" to h.droppedChunks.toString())
            addAll(aecValues(h.aec))
        }
        when (h.helper) {
            HelperState.NOT_INSTALLED -> return Status(MICROPHONE, ERROR, "Mic helper not installed ($HELPER_PACKAGE)", values)
            HelperState.MISMATCH -> return Status(
                MICROPHONE, ERROR,
                h.handshake?.describe() ?: "Mic helper protocol unknown, the bridge needs ${MicProtocol.BRIDGE}",
                values
            )
            HelperState.UNBOUND -> return Status(
                MICROPHONE, ERROR, "Not bound to the mic-array helper" + (h.error?.let { ": $it" } ?: ""), values
            )
            HelperState.BOUND -> Unit
        }
        if (h.error != null) return Status(MICROPHONE, ERROR, h.error, values)
        val rateThreshold = "WARN below ${(CAPTURE_WARN_FRACTION * 100).toInt()} % of ${kbps(expected)}"
        val counts = "resyncs ${h.resyncs} in $WINDOW_S s (WARN above 0); " +
            "lost buffers ${h.lostBuffers} in $WINDOW_S s (WARN above 0); " +
            "dropped chunks ${h.droppedChunks} in $WINDOW_S s (WARN above 0)"
        val measured = h.measuredBytesPerSecond
        val problems = ArrayList<String>()
        problems += aecProblems(h.aec)
        if (measured == null || h.spanS < CAPTURE_MIN_SPAN_S) {
            if (problems.isNotEmpty()) return Status(MICROPHONE, WARN, problems.joinToString("; "), values)
            return Status(MICROPHONE, OK, "Bound, capture rate not measured yet ($rateThreshold); $counts", values)
        }
        if (measured < CAPTURE_WARN_FRACTION * expected) problems += "Capture ${kbps(measured)} ($rateThreshold)"
        if (h.resyncs > 0) problems += "Resyncs ${h.resyncs} in $WINDOW_S s (WARN above 0)"
        if (h.lostBuffers > 0) problems += "Lost buffers ${h.lostBuffers} in $WINDOW_S s (WARN above 0)"
        if (h.droppedChunks > 0) problems += "Dropped chunks ${h.droppedChunks} in $WINDOW_S s (WARN above 0)"
        if (problems.isNotEmpty()) return Status(MICROPHONE, WARN, problems.joinToString("; "), values)
        return Status(MICROPHONE, OK,
            "Streaming 6 channels, capture ${kbps(measured)} ($rateThreshold); $counts; ${aecSummary(h.aec)}", values)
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
