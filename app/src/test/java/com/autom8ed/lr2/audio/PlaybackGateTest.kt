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

    /** Holds a chunk while IDLE as the writer does; returns the bytes held after it. */
    private fun hold(held: Int, size: Int, silent: Boolean, nowNs: Long): Int =
        if (gate.keepWhileIdle(silent, held, nowNs)) held + size else held

    @Test
    fun startsOnceThePrebufferIsHeld() {
        assertFalse(gate.shouldStart(0, 0))
        var held = hold(0, 1024, false, 0)
        assertFalse(gate.shouldStart(held, 0))
        held = hold(held, 1024, false, 32 * MS)
        assertFalse(gate.shouldStart(held, 32 * MS))
        held = hold(held, 1152, false, 64 * MS)
        assertTrue(gate.shouldStart(held, 64 * MS))
    }

    @Test
    fun aShortSoundStartsAfterThePrebufferTime() {
        val held = hold(0, 1024, false, 1000 * MS)
        assertFalse(gate.shouldStart(held, 1099 * MS))
        assertTrue(gate.shouldStart(held, 1100 * MS))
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

class PlaybackGateSilenceTest {

    // audio_capture on the loopback: 10 ms chunks (320 bytes at 16 kHz mono), ~100 Hz, zeros
    // while nothing plays.
    private val gate = PlaybackGate(prebufferBytes = PcmFormat.DEFAULT.bytesFor(100))
    private val chunk = 320
    private val chunkNs = 10 * MS

    /** One 10 ms chunk at tick [i] through the writer's logic; returns the bytes held after it. */
    private fun feedIdle(held: Int, silent: Boolean, i: Int): Int =
        if (gate.keepWhileIdle(silent, held, i * chunkNs)) held + chunk else held

    @Test
    fun silenceWhilePausedIsDroppedAndNeverStarts() {
        var held = 0
        for (i in 0 until 1000) {
            assertTrue(gate.dropAtProducer(true))
            held = feedIdle(held, true, i)
            assertFalse(gate.shouldStart(held, i * chunkNs))
        }
        assertEquals(0, held)
        assertEquals(PlaybackGate.State.IDLE, gate.state)
        assertFalse(gate.dropAtProducer(false))
    }

    @Test
    fun theFirstSoundStartsAfterTenChunksOfPrebuffer() {
        var held = 0
        var started = -1
        for (i in 0 until 20) {
            held = feedIdle(held, false, i)
            if (gate.shouldStart(held, i * chunkNs)) { started = i; break }
        }
        // 3200 bytes = ten 320-byte chunks: started on the tenth (index 9).
        assertEquals(9, started)
        assertEquals(3200, held)
    }

    @Test
    fun silenceAfterSoundIsHeldAsPartOfIt() {
        var held = feedIdle(0, false, 0)
        // Once sound is held, the producer queues silence too, and the writer keeps it.
        assertFalse(gate.dropAtProducer(true))
        held = feedIdle(held, true, 1)
        assertEquals(640, held)
    }

    @Test
    fun pausesAfter300MsOfSilenceWhileDataFlows() {
        gate.onStarted(0)
        var t = 0L
        repeat(50) { gate.onWritten(chunkNs, t, silent = false); t += chunkNs }
        // Zeros keep coming at the real-time rate: no gap, so only the silence can stop it.
        var stoppedAfter = -1
        for (i in 1..100) {
            gate.onWritten(chunkNs, t, silent = true)
            t += chunkNs
            if (gate.shouldStop(t)) { stoppedAfter = i; break }
        }
        assertEquals(30, stoppedAfter)
        gate.onStopped()
        assertEquals(PlaybackGate.State.IDLE, gate.state)
        assertEquals(1L, gate.silenceStops)
        assertEquals(0L, gate.underruns)
        // Paused: the zeros that follow are dropped at the producer.
        assertTrue(gate.dropAtProducer(true))
    }

    @Test
    fun aShortPauseInsideSoundDoesNotStop() {
        gate.onStarted(0)
        var t = 0L
        for (i in 0 until 200) {
            // 290 ms of silence every 500 ms: never 300 ms in a row.
            val silent = i % 50 >= 21
            gate.onWritten(chunkNs, t, silent)
            t += chunkNs
            assertFalse("tick $i", gate.shouldStop(t))
        }
    }

    @Test
    fun soundAfterAPauseResumesWithThePrebuffer() {
        gate.onStarted(0)
        gate.onWritten(chunkNs, 0, silent = false)
        var t = chunkNs
        repeat(30) { gate.onWritten(chunkNs, t, silent = true); t += chunkNs }
        assertTrue(gate.shouldStop(t))
        gate.onStopped()
        var held = 0
        held = feedIdle(held, true, 100)
        assertEquals(0, held)
        var started = -1
        for (i in 101..120) {
            held = feedIdle(held, false, i)
            if (gate.shouldStart(held, i * chunkNs)) { started = i; break }
        }
        assertEquals(110, started)
        gate.onStarted(started * chunkNs)
        assertEquals(2L, gate.starts)
    }

    @Test
    fun noDataStillStops() {
        gate.onStarted(0)
        gate.onWritten(chunkNs, 0, silent = false)
        assertFalse(gate.shouldStop(chunkNs + 299 * MS))
        assertTrue(gate.shouldStop(chunkNs + 300 * MS))
        gate.onStopped()
        assertEquals(0L, gate.silenceStops)
    }
}
