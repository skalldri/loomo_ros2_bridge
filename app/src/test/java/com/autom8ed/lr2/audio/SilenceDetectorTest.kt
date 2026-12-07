package com.autom8ed.lr2.audio

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class SilenceDetectorTest {

    /** S16LE bytes of [samples]. */
    private fun pcm(vararg samples: Int): ByteArray {
        val b = ByteArray(samples.size * 2)
        for ((i, s) in samples.withIndex()) {
            b[2 * i] = (s and 0xFF).toByte()
            b[2 * i + 1] = (s shr 8).toByte()
        }
        return b
    }

    @Test
    fun zerosAreSilentAtTheDefaultThreshold() {
        assertTrue(SilenceDetector().isSilent(ByteArray(320)))
        assertTrue(SilenceDetector().isSilent(ByteArray(0)))
    }

    @Test
    fun anyNonZeroSampleIsSoundAtThreshold0() {
        val d = SilenceDetector(0)
        assertFalse(d.isSilent(pcm(0, 0, 1, 0)))
        assertFalse(d.isSilent(pcm(0, -1)))
        assertFalse(d.isSilent(pcm(-32768)))
        assertFalse(d.isSilent(pcm(32767)))
    }

    @Test
    fun thresholdIsInclusiveOnBothSigns() {
        val d = SilenceDetector(4)
        assertTrue(d.isSilent(pcm(4, -4, 0, 3, -3)))
        assertFalse(d.isSilent(pcm(4, 5)))
        assertFalse(d.isSilent(pcm(-5)))
    }

    @Test
    fun highByteMatters() {
        // 256 is 0x0100: low byte zero.
        assertFalse(SilenceDetector(0).isSilent(pcm(256)))
        assertFalse(SilenceDetector(255).isSilent(pcm(256)))
        assertTrue(SilenceDetector(256).isSilent(pcm(256, -256)))
    }

    @Test
    fun onlyTheGivenLengthCounts() {
        val b = pcm(0, 0, 1000)
        assertTrue(SilenceDetector().isSilent(b, 4))
        assertFalse(SilenceDetector().isSilent(b, 6))
        // A trailing odd byte is not a sample.
        assertTrue(SilenceDetector().isSilent(b, 5))
    }

    @Test(expected = IllegalArgumentException::class)
    fun thresholdMustFit16Bits() {
        SilenceDetector(32768)
    }
}
