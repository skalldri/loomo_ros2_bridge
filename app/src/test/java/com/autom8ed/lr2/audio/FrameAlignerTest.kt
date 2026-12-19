package com.autom8ed.lr2.audio

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Test

class FrameAlignerTest {

    private fun bytes(vararg v: Int) = ByteArray(v.size) { v[it].toByte() }

    @Test
    fun alignedChunkPassesThroughUncopied() {
        val a = FrameAligner(2)
        val c = bytes(1, 2, 3, 4)
        assertSame(c, a.align(c))
        assertEquals(0, a.pendingBytes)
    }

    @Test
    fun partialFrameIsCarriedToTheNextChunk() {
        val a = FrameAligner(4)
        assertArrayEquals(bytes(1, 2, 3, 4), a.align(bytes(1, 2, 3, 4, 5, 6)))
        assertEquals(2, a.pendingBytes)
        assertArrayEquals(bytes(5, 6, 7, 8), a.align(bytes(7, 8)))
        assertEquals(0, a.pendingBytes)
    }

    @Test
    fun lessThanAFrameWaits() {
        val a = FrameAligner(4)
        assertNull(a.align(bytes(1)))
        assertNull(a.align(bytes(2, 3)))
        assertArrayEquals(bytes(1, 2, 3, 4), a.align(bytes(4, 5)))
        assertEquals(1, a.pendingBytes)
        a.reset()
        assertEquals(0, a.pendingBytes)
    }
}
