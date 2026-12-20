package com.autom8ed.lr2.audio

import org.junit.Assert.assertEquals
import org.junit.Test

private const val S = 1_000_000_000L

class AudioCountersTest {

    @Test
    fun windowCounterGivesTheIncreaseOverTheWindow() {
        val w = WindowCounter(10 * S)
        assertEquals(0L, w.update(0, 5))
        assertEquals(3L, w.update(1 * S, 8))
        assertEquals(5L, w.update(10 * S, 10))
        // At 11 s the reading at 1 s is the baseline: 12 - 8.
        assertEquals(4L, w.update(11 * S, 12))
        // Nothing new for a whole window: 0.
        assertEquals(0L, w.update(30 * S, 12))
        assertEquals(19 * S, w.spanNs(30 * S))
    }

    @Test
    fun windowCounterAtOneHertz() {
        val w = WindowCounter(10 * S)
        var last = 0L
        for (t in 0..30) last = w.update(t * S, t.toLong() * 2)
        assertEquals(20L, last)
    }

    @Test
    fun captureMeterMeasuresTheRate() {
        val m = CaptureMeter()
        m.reset(0)
        repeat(10) { m.add(1024) }
        m.add(512)
        val w = m.take(S / 2)
        assertEquals(11L, w.callbacks)
        assertEquals(10752L, w.bytes)
        assertEquals(512, w.minSize)
        assertEquals(1024, w.maxSize)
        assertEquals(21504.0, w.bytesPerSecond, 1e-6)
        assertEquals(10752L, m.totalBytes())
        // take() starts a new window.
        val empty = m.take(S)
        assertEquals(0L, empty.callbacks)
        assertEquals(0, empty.minSize)
        assertEquals(10752L, m.totalBytes())
    }
}
