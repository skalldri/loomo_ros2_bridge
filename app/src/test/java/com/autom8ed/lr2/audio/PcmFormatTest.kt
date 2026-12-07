package com.autom8ed.lr2.audio

import com.autom8ed.lr2.audio.PcmFormat.Parsed
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class PcmFormatTest {

    @Test
    fun defaultIs16kMono() {
        assertEquals(PcmFormat(16000, 1), PcmFormat.DEFAULT)
        assertEquals(2, PcmFormat.DEFAULT.frameBytes)
        assertEquals(32000, PcmFormat.DEFAULT.bytesPerSecond)
        assertEquals(256000, PcmFormat.DEFAULT.bitrate)
    }

    @Test
    fun bitrateIsRateTimes16TimesChannels() {
        assertEquals(48000 * 16 * 2, PcmFormat(48000, 2).bitrate)
    }

    @Test
    fun bytesForRoundsToWholeFrames() {
        assertEquals(16000, PcmFormat(16000, 1).bytesFor(500))
        assertEquals(3200, PcmFormat(16000, 1).bytesFor(100))
        // 44.1 kHz stereo: 4410 frames in 100 ms, 4 bytes each.
        assertEquals(4410 * 4, PcmFormat(44100, 2).bytesFor(100))
        // 22050 Hz, 1 ms: 22.05 frames, rounded down to 22.
        assertEquals(44, PcmFormat(22050, 1).bytesFor(1))
    }

    @Test
    fun durations() {
        assertEquals(32_000_000L, PcmFormat(16000, 1).durationNs(1024))
        assertEquals(32_000L, PcmFormat(16000, 1).durationUs(1024))
        assertEquals(1_000_000_000L, PcmFormat(48000, 2).durationNs(192000))
    }

    @Test
    fun acceptsAudioCaptureWave() {
        // What audio_capture publishes with format:=wave, channels:=1, sample_rate:=16000.
        assertEquals(Parsed.Accepted(PcmFormat(16000, 1)), PcmFormat.parse(1, 16000, "S16LE", "wave"))
    }

    @Test
    fun acceptsCaseAndWavSpelling() {
        assertEquals(Parsed.Accepted(PcmFormat(44100, 2)), PcmFormat.parse(2, 44100, "s16le", " WAV "))
    }

    @Test
    fun refusesMp3() {
        val p = PcmFormat.parse(1, 16000, "S16LE", "mp3")
        assertTrue(p is Parsed.Refused)
        assertTrue((p as Parsed.Refused).reason.contains("mp3"))
    }

    @Test
    fun refusesOtherSampleFormats() {
        for (f in listOf("S24LE", "F32LE", "U8", "S16BE", "", null)) {
            assertTrue("$f", PcmFormat.parse(1, 16000, f, "wave") is Parsed.Refused)
        }
    }

    @Test
    fun refusesRatesOutOfRange() {
        assertTrue(PcmFormat.parse(1, 0, "S16LE", "wave") is Parsed.Refused)
        assertTrue(PcmFormat.parse(1, 7999, "S16LE", "wave") is Parsed.Refused)
        assertTrue(PcmFormat.parse(1, 96000, "S16LE", "wave") is Parsed.Refused)
        assertTrue(PcmFormat.parse(1, 8000, "S16LE", "wave") is Parsed.Accepted)
        assertTrue(PcmFormat.parse(1, 48000, "S16LE", "wave") is Parsed.Accepted)
    }

    @Test
    fun refusesChannelCountsTheSpeakerCannotPlay() {
        assertTrue(PcmFormat.parse(0, 16000, "S16LE", "wave") is Parsed.Refused)
        assertTrue(PcmFormat.parse(3, 16000, "S16LE", "wave") is Parsed.Refused)
        assertTrue(PcmFormat.parse(6, 16000, "S16LE", "wave", maxChannels = 8) is Parsed.Accepted)
        // A uint8 255 widened without sign is refused, not taken as -1.
        assertTrue(PcmFormat.parse(255, 16000, "S16LE", "wave") is Parsed.Refused)
    }
}
