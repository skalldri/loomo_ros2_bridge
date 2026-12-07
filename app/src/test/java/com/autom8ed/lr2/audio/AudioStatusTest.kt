package com.autom8ed.lr2.audio

import com.autom8ed.lr2.LoomoStatus
import com.autom8ed.lr2.audio.AudioStatus.MicMode
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class AudioStatusTest {

    private val speakerOk = AudioStatus.SpeakerHealth(
        format = PcmFormat.DEFAULT, formatFromInfo = true, refused = null, trackError = null,
        playing = true, queuedMs = 120, capacityMs = 500, underruns = 0, droppedChunks = 0, refusedChunks = 0,
    )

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
        bound = true, mode = MicMode.STREAMING, error = null, format = PcmFormat.DEFAULT,
        measuredBytesPerSecond = 32000.0, spanS = 10.0, wakeups = 0,
    )

    @Test
    fun micStreamingAtTheExpectedRate() {
        val s = AudioStatus.microphone(micStreaming)
        assertEquals(LoomoStatus.OK, s.level)
        assertEquals("Streaming, capture 32.0 KB/s (WARN below 90 % of 32.0 KB/s)", s.message)
    }

    @Test
    fun micStreamingSlowWarns() {
        val s = AudioStatus.microphone(micStreaming.copy(measuredBytesPerSecond = 20100.0))
        assertEquals(LoomoStatus.WARN, s.level)
        assertEquals("Streaming, capture 20.1 KB/s (WARN below 90 % of 32.0 KB/s)", s.message)
    }

    @Test
    fun micRateIsNotJudgedOnAShortSpan() {
        val s = AudioStatus.microphone(micStreaming.copy(measuredBytesPerSecond = 0.0, spanS = 1.0))
        assertEquals(LoomoStatus.OK, s.level)
        assertTrue(s.message, s.message.startsWith("Streaming, capture rate not measured yet"))
    }

    @Test
    fun micUnboundIsAnError() {
        val s = AudioStatus.microphone(micStreaming.copy(bound = false))
        assertEquals(LoomoStatus.ERROR, s.level)
        assertEquals("Not bound to Segway's voice service", s.message)
    }

    @Test
    fun micSwitchFailureIsAnError() {
        val s = AudioStatus.microphone(micStreaming.copy(mode = MicMode.OFF, error = "starting streaming failed: x"))
        assertEquals(LoomoStatus.ERROR, s.level)
        assertEquals("starting streaming failed: x", s.message)
    }

    @Test
    fun micWakeupMode() {
        val s = AudioStatus.microphone(micStreaming.copy(mode = MicMode.WAKEUP, measuredBytesPerSecond = null, wakeups = 2))
        assertEquals(LoomoStatus.OK, s.level)
        assertTrue(s.message, s.message.startsWith("Wake-up mode, 2 wake words"))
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
