package com.autom8ed.lr2.audio

import com.autom8ed.lr2.audio.PlaybackGate.State
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

private const val MS = 1_000_000L

class PlaybackGateTest {

    // 16 kHz mono: 100 ms is 3200 bytes, a 32 ms chunk 1024 bytes.
    private val gate = PlaybackGate(prebufferBytes = 3200)
    private val chunkNs = 32 * MS

    @Test
    fun startsOnceThePrebufferIsQueued() {
        assertFalse(gate.shouldStart(0, 0))
        assertFalse(gate.shouldStart(1024, 0))
        assertFalse(gate.shouldStart(2048, 32 * MS))
        assertTrue(gate.shouldStart(3200, 64 * MS))
    }

    @Test
    fun aShortSoundStartsAfterThePrebufferTime() {
        assertFalse(gate.shouldStart(1024, 1000 * MS))
        assertFalse(gate.shouldStart(1024, 1099 * MS))
        assertTrue(gate.shouldStart(1024, 1100 * MS))
    }

    @Test
    fun theWaitRestartsWhenTheQueueEmpties() {
        assertFalse(gate.shouldStart(1024, 0))
        assertFalse(gate.shouldStart(0, 50 * MS))
        assertFalse(gate.shouldStart(1024, 120 * MS))
        assertTrue(gate.shouldStart(1024, 220 * MS))
    }

    @Test
    fun aSteadyStreamHasNoUnderrun() {
        gate.onStarted(0)
        assertEquals(State.PLAYING, gate.state)
        // The prebuffer written at once, then one chunk every 32 ms.
        repeat(3) { assertFalse(gate.onWritten(chunkNs, 0)) }
        for (i in 1..100) {
            assertFalse(gate.onWritten(chunkNs, i * chunkNs))
            assertFalse(gate.shouldStop(i * chunkNs))
        }
        assertEquals(0L, gate.underruns)
    }

    @Test
    fun aGapInsideAStreamIsAnUnderrun() {
        gate.onStarted(0)
        gate.onWritten(chunkNs, 0) // audio until 32 ms
        // Next chunk 100 ms later: the track ran dry from 32 ms to 100 ms.
        assertTrue(gate.onWritten(chunkNs, 100 * MS))
        assertEquals(1L, gate.underruns)
        // Within the tolerance is not one.
        assertFalse(gate.onWritten(chunkNs, 140 * MS)) // end was 132 ms, 8 ms late
        assertEquals(1L, gate.underruns)
    }

    @Test
    fun stopsIdleAfterTheAudioRanOut() {
        gate.onStarted(0)
        gate.onWritten(chunkNs, 0)
        assertFalse(gate.shouldStop(chunkNs + 299 * MS))
        assertTrue(gate.shouldStop(chunkNs + 300 * MS))
        gate.onStopped()
        assertEquals(State.IDLE, gate.state)
        assertFalse(gate.shouldStop(10_000 * MS))
        // The end of a sound is not an underrun.
        assertEquals(0L, gate.underruns)
    }

    @Test
    fun aNewSoundAfterAStopIsNotAnUnderrun() {
        gate.onStarted(0)
        gate.onWritten(chunkNs, 0)
        gate.onStopped()
        gate.onStarted(5000 * MS)
        assertFalse(gate.onWritten(chunkNs, 5000 * MS))
        assertEquals(0L, gate.underruns)
        assertEquals(2L, gate.starts)
    }

    @Test
    fun aheadCountsWrittenAudioStillToPlay() {
        gate.onStarted(0)
        repeat(4) { gate.onWritten(chunkNs, 0) }
        assertEquals(128 * MS, gate.aheadNs(0))
        assertEquals(28 * MS, gate.aheadNs(100 * MS))
        assertEquals(0L, gate.aheadNs(200 * MS))
    }
}
