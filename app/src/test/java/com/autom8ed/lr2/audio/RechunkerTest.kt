package com.autom8ed.lr2.audio

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class RechunkerTest {

    // 16 kHz mono, 512-sample chunks: 1024 bytes, 32 ms.
    private val fmt = PcmFormat(16000, 1)
    private val r = Rechunker(fmt, 1024)

    @Test
    fun oneCallbackOneChunk() {
        val data = ByteArray(1024) { it.toByte() }
        val out = r.push(data, 1024, 1_000_000L)
        assertEquals(1, out.size)
        assertArrayEquals(data, out[0].data)
        // The last sample arrived at 1 s; the first was captured 32 ms earlier.
        assertEquals(1_000_000L - 32_000L, out[0].firstSampleUs)
        assertEquals(0, r.pendingBytes)
    }

    @Test
    fun smallCallbacksAreJoined() {
        // 640-byte callbacks (20 ms) every 20 ms.
        val cb = ByteArray(640)
        assertTrue(r.push(cb, 640, 20_000L).isEmpty())
        val out = r.push(cb, 640, 40_000L)
        assertEquals(1, out.size)
        // First sample of the chunk: the start of the first callback, 40 ms before 40 ms.
        assertEquals(0L, out[0].firstSampleUs)
        assertEquals(256, r.pendingBytes)
        assertTrue(r.push(cb, 640, 60_000L).isEmpty())
        assertEquals(896, r.pendingBytes)
        val out2 = r.push(cb, 640, 80_000L)
        assertEquals(1, out2.size)
        // It starts 1024 bytes (32 ms) after the first chunk.
        assertEquals(32_000L, out2[0].firstSampleUs)
    }

    @Test
    fun aLargeCallbackGivesSeveralChunksInOrder() {
        val data = ByteArray(3000) { (it / 1024).toByte() }
        val out = r.push(data, 3000, 100_000L)
        assertEquals(2, out.size)
        assertEquals(0.toByte(), out[0].data[0])
        assertEquals(1.toByte(), out[1].data[0])
        // 3000 bytes = 93.75 ms before 100 ms.
        assertEquals(100_000L - fmt.durationUs(3000), out[0].firstSampleUs)
        assertEquals(out[0].firstSampleUs + 32_000L, out[1].firstSampleUs)
        assertEquals(3000 - 2048, r.pendingBytes)
    }

    @Test
    fun lengthBeyondTheArrayIsClamped() {
        assertTrue(r.push(ByteArray(10), 9999, 0).isEmpty())
        assertEquals(10, r.pendingBytes)
        assertTrue(r.push(ByteArray(10), -1, 0).isEmpty())
        assertEquals(10, r.pendingBytes)
        r.reset()
        assertEquals(0, r.pendingBytes)
    }

    @Test
    fun arrayAndMonoChunksOfTheSameFramesHaveTheSameStamps() {
        // As MicStream: the 6-channel frames and one channel of them, 512 frames per chunk.
        val arrayFmt = PcmFormat(16000, 6)
        val array = Rechunker(arrayFmt, 512 * arrayFmt.frameBytes)
        val mono = Rechunker(fmt, 512 * fmt.frameBytes)
        // Buffers of 200 frames, one every 12.5 ms.
        val arrayStamps = mutableListOf<Long>()
        val monoStamps = mutableListOf<Long>()
        for (i in 1..20) {
            val arrivalUs = 5_000_000L + i * 12_500L
            for (c in array.push(ByteArray(200 * arrayFmt.frameBytes), 200 * arrayFmt.frameBytes, arrivalUs)) {
                assertEquals(512 * 12, c.data.size)
                arrayStamps.add(c.firstSampleUs)
            }
            for (c in mono.push(ByteArray(200 * fmt.frameBytes), 200 * fmt.frameBytes, arrivalUs)) {
                monoStamps.add(c.firstSampleUs)
            }
        }
        assertEquals(7, arrayStamps.size)
        assertEquals(monoStamps, arrayStamps)
        // 32 ms apart, the first one at the start of the first buffer.
        assertEquals(5_000_000L, arrayStamps[0])
        for (k in 1 until arrayStamps.size) assertEquals(32_000L, arrayStamps[k] - arrayStamps[k - 1])
    }

    @Test(expected = IllegalArgumentException::class)
    fun chunkMustBeWholeFrames() {
        Rechunker(PcmFormat(16000, 2), 1022)
    }
}
