package com.autom8ed.lr2.audio

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class VolumeLevelTest {

    @Test
    fun clampKeepsValuesInRange() {
        assertEquals(0f, VolumeLevel.clamp(0f))
        assertEquals(0.5f, VolumeLevel.clamp(0.5f))
        assertEquals(1f, VolumeLevel.clamp(1f))
    }

    @Test
    fun clampLimitsValuesOutOfRange() {
        assertEquals(0f, VolumeLevel.clamp(-0.2f))
        assertEquals(1f, VolumeLevel.clamp(1.7f))
        assertEquals(0f, VolumeLevel.clamp(Float.NEGATIVE_INFINITY))
        assertEquals(1f, VolumeLevel.clamp(Float.POSITIVE_INFINITY))
    }

    @Test
    fun nanIsIgnored() {
        assertNull(VolumeLevel.clamp(Float.NaN))
    }

    @Test
    fun fractionMapsToTheRoundedIndex() {
        // STREAM_MUSIC has 15 steps on stock Android 5.1.
        assertEquals(0, VolumeLevel.toIndex(0f, 15))
        assertEquals(15, VolumeLevel.toIndex(1f, 15))
        assertEquals(8, VolumeLevel.toIndex(0.5f, 15)) // 7.5 rounds up
        assertEquals(5, VolumeLevel.toIndex(0.3f, 15)) // 4.5 rounds up
        assertEquals(4, VolumeLevel.toIndex(0.29f, 15)) // 4.35
        assertEquals(1, VolumeLevel.toIndex(0.04f, 15)) // 0.6
        assertEquals(0, VolumeLevel.toIndex(0.03f, 15)) // 0.45
    }

    @Test
    fun indexStaysWithinTheStream() {
        assertEquals(0, VolumeLevel.toIndex(-1f, 15))
        assertEquals(15, VolumeLevel.toIndex(2f, 15))
        assertEquals(0, VolumeLevel.toIndex(0.7f, 0))
    }

    @Test
    fun readingGivesTheFraction() {
        val r = VolumeLevel.Reading(index = 8, max = 15)
        assertEquals(8.0 / 15, r.fraction, 1e-9)
        assertEquals("0.53", r.fractionText())
        assertEquals(0.0, VolumeLevel.Reading(3, 0).fraction, 0.0)
    }
}
