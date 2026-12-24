package com.autom8ed.lr2.audio

import com.autom8ed.lr2.LoomoStatus
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class AudioStatusTest {

    private val speakerOk = AudioStatus.SpeakerHealth(
        format = PcmFormat.DEFAULT, formatFromInfo = true, refused = null, trackError = null,
        playing = true, queuedMs = 120, capacityMs = 500, underruns = 0, droppedChunks = 0, refusedChunks = 0,
    )

    @Test
    fun speakerReportsTheVolume() {
        val s = AudioStatus.speaker(speakerOk.copy(volume = VolumeLevel.Reading(8, 15)))
        assertEquals(LoomoStatus.OK, s.level)
        assertTrue(s.values.contains("volume" to "0.53"))
        assertTrue(s.values.contains("volume_index" to "8"))
        assertTrue(s.values.contains("volume_max" to "15"))
        assertTrue(s.values.contains("volume_stream" to "music"))
        assertTrue(AudioStatus.speaker(speakerOk).values.none { it.first.startsWith("volume") })
    }

    @Test
    fun speakerVolumeFailureIsWarn() {
        val s = AudioStatus.speaker(speakerOk.copy(volumeError = "java.lang.SecurityException: no"))
        assertEquals(LoomoStatus.WARN, s.level)
        assertEquals("Volume not set: java.lang.SecurityException: no", s.message)
    }

    @Test
    fun speakerOkCarriesTheQueueAndThreshold() {
        val s = AudioStatus.speaker(speakerOk)
        assertEquals(LoomoStatus.OK, s.level)
        assertEquals(AudioStatus.SPEAKER, s.name)
        assertEquals("Playing, queue 120 ms of 500 ms; underruns 0 in 10 s (WARN above 0)", s.message)
    }

    @Test
    fun speakerUnderrunsWarnWithReadingAndThreshold() {
        val s = AudioStatus.speaker(speakerOk.copy(underruns = 3))
        assertEquals(LoomoStatus.WARN, s.level)
        assertEquals("Underruns 3 in 10 s (WARN above 0)", s.message)
    }

    @Test
    fun speakerDropsWarn() {
        val s = AudioStatus.speaker(speakerOk.copy(droppedChunks = 2))
        assertEquals(LoomoStatus.WARN, s.level)
        assertTrue(s.message, s.message.startsWith("Dropped 2 chunks in 10 s"))
        assertTrue(s.message, s.message.contains("(WARN above 0)"))
    }

    @Test
    fun refusedFormatIsAnErrorAndWins() {
        val s = AudioStatus.speaker(
            speakerOk.copy(refused = "coding_format \"mp3\" (only \"wave\")", refusedChunks = 31, underruns = 1)
        )
        assertEquals(LoomoStatus.ERROR, s.level)
        assertTrue(s.message, s.message.startsWith("Format refused: coding_format \"mp3\""))
        assertTrue(s.message, s.message.contains("31 chunks refused in 10 s"))
        assertTrue(s.message, s.message.contains("Underruns 1 in 10 s"))
    }

    @Test
    fun speakerShowsTheDefaultFormat() {
        val s = AudioStatus.speaker(speakerOk.copy(formatFromInfo = false, playing = false))
        assertEquals("Idle; underruns 0 in 10 s (WARN above 0)", s.message)
        assertTrue(s.values.contains("format" to "16000 Hz x 1 ch S16LE (default, no audio_info yet)"))
    }

    private val micStreaming = AudioStatus.MicHealth(
        helper = AudioStatus.HelperState.BOUND, helperVersionName = "1.0 (protocol 1)",
        handshake = MicProtocol.check(MicProtocol.BRIDGE), error = null, helperStatus = "recording",
        measuredBytesPerSecond = 386000.0, spanS = 10.0, resyncs = 0, lostBuffers = 0, droppedChunks = 0,
        monoChannel = 3,
    )

    @Test
    fun micStreamingAtTheExpectedRate() {
        val s = AudioStatus.microphone(micStreaming)
        assertEquals(LoomoStatus.OK, s.level)
        assertEquals(
            "Streaming 6 channels, capture 386.0 KB/s (WARN below 90 % of 384.0 KB/s); " +
                "resyncs 0 in 10 s (WARN above 0); lost buffers 0 in 10 s (WARN above 0); " +
                "dropped chunks 0 in 10 s (WARN above 0); echo canceller off",
            s.message
        )
        assertTrue(s.values.contains("helper" to "bound"))
        assertTrue(s.values.contains("aec" to "off"))
        assertTrue(s.values.contains("mono_channel" to "3"))
    }

    private val aecRunning = AudioStatus.AecHealth(
        unavailable = null,
        // 2.08 ms per 32 ms chunk over 10 s: 6.5 % of a core.
        window = ProcessingMeter.Window(chunks = 312, totalNs = 650_000_000L, maxNs = 4_100_000L, spanNs = 10_000_000_000L),
        chunks = 1000, errors = 0, droppedChunks = 0, erlDb = 3.25, erleDb = 21.4, delayMs = 4.0,
    )

    @Test
    fun micWithTheEchoCancellerReportsItsCpu() {
        val s = AudioStatus.microphone(micStreaming.copy(aec = aecRunning))
        assertEquals(LoomoStatus.OK, s.level)
        assertTrue(s.message, s.message.endsWith("; echo canceller 2.08 ms per chunk, 6.5 % of a core (WARN above 50 %)"))
        assertTrue(s.values.contains("aec" to "on"))
        assertTrue(s.values.contains("aec_output" to "16000 Hz x 5 ch S16LE, array channels 0,1,2,3,4"))
        assertTrue(s.values.contains("aec_reference_channel" to "5"))
        assertTrue(s.values.contains("aec_ms_per_chunk_mean" to "2.08"))
        assertTrue(s.values.contains("aec_ms_per_chunk_max" to "4.10"))
        assertTrue(s.values.contains("aec_percent_of_core" to "6.5"))
        assertTrue(s.values.contains("aec_erle_db" to "21.4"))
        assertTrue(s.values.contains("aec_erl_db" to "3.3"))
        assertTrue(s.values.contains("aec_delay_ms" to "4"))
    }

    @Test
    fun micEchoCancellerUnknownStatsAreLeftOut() {
        val s = AudioStatus.microphone(micStreaming.copy(aec = aecRunning.copy(erlDb = Double.NaN, erleDb = Double.NaN, delayMs = Double.NaN)))
        assertTrue(s.values.none { it.first in setOf("aec_erl_db", "aec_erle_db", "aec_delay_ms") })
    }

    @Test
    fun micEchoCancellerUnavailableWarnsAndKeepsStreaming() {
        val s = AudioStatus.microphone(
            micStreaming.copy(aec = AudioStatus.AecHealth("libloomo_aec.so not loaded: UnsatisfiedLinkError", null, 0, 0, 0))
        )
        assertEquals(LoomoStatus.WARN, s.level)
        assertEquals("Echo canceller unavailable (libloomo_aec.so not loaded: UnsatisfiedLinkError), raw array only", s.message)
        assertTrue(s.values.contains("aec" to "unavailable"))
    }

    @Test
    fun micEchoCancellerErrorsDropsAndCpuWarn() {
        val busy = ProcessingMeter.Window(chunks = 312, totalNs = 6_000_000_000L, maxNs = 30_000_000L, spanNs = 10_000_000_000L)
        val s = AudioStatus.microphone(micStreaming.copy(aec = aecRunning.copy(window = busy, errors = 2, droppedChunks = 5)))
        assertEquals(LoomoStatus.WARN, s.level)
        assertEquals(
            "Echo canceller errors 2 in 10 s (WARN above 0); " +
                "Echo canceller dropped 5 chunks in 10 s, queue full (WARN above 0); " +
                "Echo canceller 60.0 % of a core (WARN above 50 %)",
            s.message
        )
    }

    @Test
    fun micStreamingSlowWarns() {
        val s = AudioStatus.microphone(micStreaming.copy(measuredBytesPerSecond = 201000.0))
        assertEquals(LoomoStatus.WARN, s.level)
        assertEquals("Capture 201.0 KB/s (WARN below 90 % of 384.0 KB/s)", s.message)
    }

    @Test
    fun micResyncsLostAndDroppedWarn() {
        val s = AudioStatus.microphone(micStreaming.copy(resyncs = 2, lostBuffers = 1, droppedChunks = 3))
        assertEquals(LoomoStatus.WARN, s.level)
        assertEquals(
            "Resyncs 2 in 10 s (WARN above 0); Lost buffers 1 in 10 s (WARN above 0); " +
                "Dropped chunks 3 in 10 s (WARN above 0)",
            s.message
        )
    }

    @Test
    fun micRateIsNotJudgedOnAShortSpan() {
        val s = AudioStatus.microphone(micStreaming.copy(measuredBytesPerSecond = 0.0, spanS = 1.0))
        assertEquals(LoomoStatus.OK, s.level)
        assertTrue(s.message, s.message.startsWith("Bound, capture rate not measured yet (WARN below 90 % of 384.0 KB/s)"))
    }

    @Test
    fun micStreamingShowsTheProtocolsAndVersion() {
        val s = AudioStatus.microphone(micStreaming)
        assertTrue(s.values.contains("helper_installed" to "true"))
        assertTrue(s.values.contains("helper_protocol" to "1"))
        assertTrue(s.values.contains("bridge_protocol" to "1"))
        assertTrue(s.values.contains("helper_version_name" to "1.0 (protocol 1)"))
    }

    @Test
    fun micHelperNotInstalledIsAnError() {
        val s = AudioStatus.microphone(
            micStreaming.copy(helper = AudioStatus.HelperState.NOT_INSTALLED, helperVersionName = null, handshake = null)
        )
        assertEquals(LoomoStatus.ERROR, s.level)
        assertEquals("Mic helper not installed (com.autom8ed.lr2.mic)", s.message)
        assertTrue(s.values.contains("helper_installed" to "false"))
        assertTrue(s.values.contains("helper_protocol" to "not checked"))
        assertTrue(s.values.contains("bridge_protocol" to "1"))
        assertTrue(s.values.contains("helper_version_name" to "-"))
    }

    @Test
    fun micHelperOtherProtocolIsAnErrorWithBothNumbers() {
        val s = AudioStatus.microphone(
            micStreaming.copy(
                helper = AudioStatus.HelperState.MISMATCH, helperVersionName = "2.0 (protocol 2)",
                handshake = MicProtocol.check(2, bridge = 1),
            )
        )
        assertEquals(LoomoStatus.ERROR, s.level)
        assertEquals("Mic helper protocol 2, the bridge needs 1", s.message)
        assertTrue(s.values.contains("helper_installed" to "true"))
        assertTrue(s.values.contains("helper_protocol" to "2"))
        assertTrue(s.values.contains("helper_version_name" to "2.0 (protocol 2)"))
    }

    @Test
    fun micHelperWithoutProtocolVersionIsAnError() {
        val s = AudioStatus.microphone(
            micStreaming.copy(helper = AudioStatus.HelperState.MISMATCH, handshake = MicProtocol.check(0, bridge = 1))
        )
        assertEquals(LoomoStatus.ERROR, s.level)
        assertEquals("Mic helper protocol unknown (no protocolVersion), the bridge needs 1", s.message)
        assertTrue(s.values.contains("helper_protocol" to "unknown"))
    }

    @Test
    fun micUnboundIsAnError() {
        val s = AudioStatus.microphone(micStreaming.copy(helper = AudioStatus.HelperState.UNBOUND, error = "bindService refused"))
        assertEquals(LoomoStatus.ERROR, s.level)
        assertEquals("Not bound to the mic-array helper: bindService refused", s.message)
    }

    @Test
    fun micRegisterFailureIsAnError() {
        val s = AudioStatus.microphone(micStreaming.copy(error = "register refused: x"))
        assertEquals(LoomoStatus.ERROR, s.level)
        assertEquals("register refused: x", s.message)
    }

    @Test
    fun tts() {
        assertEquals(LoomoStatus.ERROR, AudioStatus.tts(AudioStatus.TtsHealth(false, 0, 0, null)).level)
        val ok = AudioStatus.tts(AudioStatus.TtsHealth(true, 3, 0, null))
        assertEquals(LoomoStatus.OK, ok.level)
        assertEquals("Bound, 3 phrases said; errors 0 in 10 s (WARN above 0)", ok.message)
        val warn = AudioStatus.tts(AudioStatus.TtsHealth(true, 3, 1, "speak failed: x"))
        assertEquals(LoomoStatus.WARN, warn.level)
        assertEquals("Errors 1 in 10 s (WARN above 0), last: speak failed: x", warn.message)
    }

    @Test
    fun namesHaveTheLoomoPrefix() {
        for (n in listOf(AudioStatus.SPEAKER, AudioStatus.MICROPHONE, AudioStatus.TTS)) {
            assertTrue(n.startsWith(LoomoStatus.PREFIX))
        }
    }
}
