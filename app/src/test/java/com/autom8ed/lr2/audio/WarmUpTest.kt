package com.autom8ed.lr2.audio

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class WarmUpTest {
    private val chunk = ByteArray(640)

    @Test
    fun stopsAsSoonAsTheOutputPlays() {
        var writes = 0
        val result = WarmUp.run(chunk, 50, { writes++; it.size }, { if (writes >= 6) 320 else 0 })
        assertEquals(WarmUp.Result(started = true, chunks = 6), result)
        assertEquals(6, writes)
    }

    @Test
    fun writesOnlySilence() {
        var writes = 0
        WarmUp.run(chunk, 5, { c -> assertTrue(c.all { it == 0.toByte() }); writes++; c.size }, { 0 })
        assertEquals(5, writes)
    }

    @Test
    fun givesUpWhenTheOutputNeverPlays() {
        assertEquals(WarmUp.Result(started = false, chunks = 50), WarmUp.run(chunk, 50, { it.size }, { 0 }))
    }

    @Test
    fun givesUpOnAFailedOrShortWrite() {
        assertEquals(WarmUp.Result(started = false, chunks = 0), WarmUp.run(chunk, 50, { -3 }, { 0 }))
        assertEquals(WarmUp.Result(started = false, chunks = 0), WarmUp.run(chunk, 50, { 0 }, { 0 }))
    }
}
