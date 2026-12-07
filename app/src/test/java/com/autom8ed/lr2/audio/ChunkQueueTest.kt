package com.autom8ed.lr2.audio

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ChunkQueueTest {

    private fun chunk(size: Int, value: Int) = ByteArray(size) { value.toByte() }

    @Test
    fun fifoWithinCapacity() {
        val q = ChunkQueue(100)
        assertEquals(0, q.offer(chunk(40, 1)))
        assertEquals(0, q.offer(chunk(40, 2)))
        assertEquals(80, q.queuedBytes())
        assertEquals(1.toByte(), q.poll(0)!![0])
        assertEquals(2.toByte(), q.poll(0)!![0])
        assertNull(q.poll(0))
        assertEquals(0, q.queuedBytes())
    }

    @Test
    fun overflowDropsTheOldest() {
        val q = ChunkQueue(100)
        q.offer(chunk(40, 1))
        q.offer(chunk(40, 2))
        // 40 more does not fit in 100: the oldest goes.
        assertEquals(1, q.offer(chunk(40, 3)))
        assertEquals(1L, q.droppedChunks())
        assertEquals(40L, q.droppedBytes())
        assertEquals(80, q.queuedBytes())
        assertEquals(2.toByte(), q.poll(0)!![0])
        assertEquals(3.toByte(), q.poll(0)!![0])
    }

    @Test
    fun overflowDropsAsManyAsNeeded() {
        val q = ChunkQueue(100)
        repeat(5) { q.offer(chunk(20, it)) }
        assertEquals(3, q.offer(chunk(60, 9)))
        assertEquals(100, q.queuedBytes())
        assertEquals(3.toByte(), q.poll(0)!![0])
        assertEquals(4.toByte(), q.poll(0)!![0])
        assertEquals(9.toByte(), q.poll(0)!![0])
    }

    @Test
    fun oversizedChunkKeepsItsNewestBytes() {
        val q = ChunkQueue(100, frameBytes = 2)
        q.offer(chunk(10, 1))
        val big = ByteArray(150) { it.toByte() }
        assertEquals(2, q.offer(big)) // the trimmed part and the old chunk
        val out = q.poll(0)!!
        assertEquals(100, out.size)
        assertArrayEquals(big.copyOfRange(50, 150), out)
        assertEquals(60L, q.droppedBytes())
    }

    @Test
    fun capacityIsWholeFrames() {
        assertEquals(100, ChunkQueue(101, frameBytes = 4).capacityBytes)
        assertEquals(16000, ChunkQueue(PcmFormat.DEFAULT.bytesFor(500), 2).capacityBytes)
    }

    @Test
    fun emptyChunksAreIgnored() {
        val q = ChunkQueue(100)
        assertEquals(0, q.offer(ByteArray(0)))
        assertEquals(0L, q.offeredChunks())
        assertNull(q.poll(0))
    }

    @Test
    fun clearIsNotCountedAsDropped() {
        val q = ChunkQueue(100)
        q.offer(chunk(30, 1))
        assertEquals(30, q.clear())
        assertEquals(0L, q.droppedChunks())
        assertEquals(0, q.queuedBytes())
    }

    @Test
    fun pollWaitsForAProducer() {
        val q = ChunkQueue(100)
        val t = Thread { Thread.sleep(50); q.offer(chunk(10, 7)) }
        t.start()
        val got = q.poll(2000)
        t.join()
        assertEquals(7.toByte(), got!![0])
    }

    @Test
    fun pollTimesOut() {
        val q = ChunkQueue(100)
        val t0 = System.nanoTime()
        assertNull(q.poll(30))
        assertTrue(System.nanoTime() - t0 >= 25_000_000L)
        assertTrue(!q.awaitData(10))
    }

    @Test
    fun holdsFiftyTenMsChunks() {
        // audio_capture's ~10 ms chunks at 16 kHz mono: 320 bytes. 500 ms is 50 of them.
        val q = ChunkQueue(PcmFormat.DEFAULT.bytesFor(500), PcmFormat.DEFAULT.frameBytes)
        repeat(50) { assertEquals(0, q.offer(chunk(320, it))) }
        assertEquals(16000, q.queuedBytes())
        assertEquals(1, q.offer(chunk(320, 50)))
        assertEquals(1.toByte(), q.poll(0)!![0])
    }
}
