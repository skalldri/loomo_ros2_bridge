package com.autom8ed.lr2.audio

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.ArrayDeque

class AecFramerTest {

    private val chunkFrames = MicStream.CHUNK_FRAMES
    private val block = 160

    /** S16LE sample of a 6-channel chunk: channel in the top bits, the absolute frame in the low 12. */
    private fun value(ch: Int, frame: Int): Short = ((ch shl 12) or (frame and 0xFFF)).toShort()

    /** Input chunk [k] (frames k*512 ..), samples from [sample]. */
    private fun chunk(k: Int, sample: (ch: Int, frame: Int) -> Short = ::value): ByteArray {
        val out = ByteArray(chunkFrames * 6 * 2)
        for (f in 0 until chunkFrames) {
            for (ch in 0 until 6) {
                val v = sample(ch, k * chunkFrames + f).toInt()
                val at = (f * 6 + ch) * 2
                out[at] = v.toByte()
                out[at + 1] = (v shr 8).toByte()
            }
        }
        return out
    }

    private fun s16(b: ByteArray, at: Int): Short = ((b[at].toInt() and 0xFF) or (b[at + 1].toInt() shl 8)).toShort()

    private class Recorder : AecFramer.BlockProcessor {
        val captures = ArrayList<ShortArray>()
        val renders = ArrayList<ShortArray>()
        override fun process(capture: ShortArray, render: ShortArray, out: ShortArray) {
            captures += capture.copyOf()
            renders += render.copyOf()
            System.arraycopy(capture, 0, out, 0, capture.size)
        }
    }

    @Test
    fun theReferenceIsChannel5AndTheMicsAre0To4InOrder() {
        val rec = Recorder()
        val framer = AecFramer<Int>(rec)
        framer.push(chunk(0), 0)
        // 512 frames: three whole blocks, 32 frames waiting.
        assertEquals(3, rec.captures.size)
        assertEquals(32, framer.pendingFrames)
        rec.renders.forEachIndexed { b, r ->
            assertEquals(block, r.size)
            for (i in 0 until block) assertEquals(value(5, b * block + i), r[i])
        }
        rec.captures.forEachIndexed { b, c ->
            assertEquals(block * 5, c.size)
            for (i in 0 until block) for (m in 0 until 5) assertEquals(value(m, b * block + i), c[i * 5 + m])
        }
    }

    @Test
    fun outputChunkKComesWithChunkKPlus1AndCarriesTagK() {
        val framer = AecFramer<String>(Recorder())
        assertNull(framer.push(chunk(0), "t0"))
        for (k in 1 until 25) {
            val out = framer.push(chunk(k), "t$k")
            assertNotNull("push $k returned nothing", out)
            out!!
            assertEquals("t${k - 1}", out.tag)
            assertEquals(chunkFrames * 5 * 2, out.data.size)
            // The identity canceller returns chunk k-1's microphones, ch0..ch4, sample for sample.
            for (f in 0 until chunkFrames) for (m in 0 until 5) {
                assertEquals(value(m, (k - 1) * chunkFrames + f), s16(out.data, (f * 5 + m) * 2))
            }
        }
    }

    @Test
    fun everyBlockIs10Ms() {
        val rec = Recorder()
        val framer = AecFramer<Int>(rec)
        for (k in 0 until 10) framer.push(chunk(k), k)
        assertEquals(10 * chunkFrames / block, rec.captures.size)
        assertEquals(10 * chunkFrames % block, framer.pendingFrames)
        // The blocks are contiguous: block b starts at frame b * 160.
        rec.renders.forEachIndexed { b, r -> assertEquals(value(5, b * block), r[0]) }
    }

    @Test
    fun theCancellersOutputIsWhatIsReturned() {
        val negate = AecFramer.BlockProcessor { capture, _, out ->
            for (i in capture.indices) out[i] = (-capture[i]).toShort()
        }
        val framer = AecFramer<Int>(negate)
        framer.push(chunk(0), 0)
        val out = framer.push(chunk(1), 1)!!
        for (f in 0 until chunkFrames) for (m in 0 until 5) {
            assertEquals((-value(m, f)).toShort(), s16(out.data, (f * 5 + m) * 2))
        }
    }

    @Test
    fun extremeSamplesSurviveTheRoundTrip() {
        val extremes = shortArrayOf(Short.MIN_VALUE, -1, 0, 1, Short.MAX_VALUE, -256)
        val pick = { ch: Int, frame: Int -> extremes[(ch + frame) % extremes.size] }
        val framer = AecFramer<Int>(Recorder())
        framer.push(chunk(0, pick), 0)
        val out = framer.push(chunk(1, pick), 1)!!
        for (f in 0 until chunkFrames) for (m in 0 until 5) assertEquals(pick(m, f), s16(out.data, (f * 5 + m) * 2))
    }

    @Test
    fun resetStartsAfresh() {
        val framer = AecFramer<Int>(Recorder())
        framer.push(chunk(0), 0)
        framer.push(chunk(1), 1)
        framer.reset()
        assertEquals(0, framer.pendingFrames)
        // After a gap, chunk 7 is the new first chunk: nothing back, then chunk 7 itself.
        assertNull(framer.push(chunk(7), 7))
        val out = framer.push(chunk(8), 8)!!
        assertEquals(7, out.tag)
        assertEquals(value(0, 7 * chunkFrames), s16(out.data, 0))
    }

    /** A canceller whose output lags its input by [delay] frames (as AEC3's does, by 128). */
    private class Delay(val delay: Int) : AecFramer.BlockProcessor {
        private val history = ArrayDeque<Short>()
        init {
            repeat(delay * 5) { history.addLast(0) }
        }
        override fun process(capture: ShortArray, render: ShortArray, out: ShortArray) {
            for (s in capture) history.addLast(s)
            for (i in out.indices) out[i] = history.removeFirst()
        }
    }

    @Test
    fun theCancellersDelayIsTakenOutSoChunksStayAligned() {
        for (delay in listOf(0, 1, 128, 159, 353)) {
            val framer = AecFramer<Int>(Delay(delay), delayFrames = delay)
            assertNull(framer.push(chunk(0), 0))
            for (k in 1 until 12) {
                val out = framer.push(chunk(k), k)
                assertNotNull("delay $delay, push $k", out)
                assertEquals(k - 1, out!!.tag)
                for (f in 0 until chunkFrames) for (m in 0 until 5) {
                    assertEquals("delay $delay chunk ${k - 1} frame $f mic $m",
                        value(m, (k - 1) * chunkFrames + f), s16(out.data, (f * 5 + m) * 2))
                }
            }
        }
    }

    @Test
    fun afterAResetTheDelayIsTakenOutAgain() {
        val p = Delay(128)
        val framer = AecFramer<Int>(p, delayFrames = 128)
        framer.push(chunk(0), 0)
        framer.push(chunk(1), 1)
        framer.reset()
        // The canceller itself keeps running (and still holds 128 old frames): they are dropped.
        assertNull(framer.push(chunk(5), 5))
        val out = framer.push(chunk(6), 6)!!
        assertEquals(5, out.tag)
        for (f in 0 until chunkFrames) assertEquals(value(2, 5 * chunkFrames + f), s16(out.data, (f * 5 + 2) * 2))
    }

    @Test(expected = IllegalArgumentException::class)
    fun aDelayLongerThanTheFramingAllowsIsRefused() {
        AecFramer<Int>(Recorder(), delayFrames = 354)
    }

    @Test(expected = IllegalArgumentException::class)
    fun aChunkOfAnotherSizeIsRefused() {
        AecFramer<Int>(Recorder()).push(ByteArray(100 * 12), 0)
    }

    @Test
    fun outputFormatIsFiveChannels16k() {
        assertEquals(PcmFormat(16000, 5), AecFramer.OUTPUT_FORMAT)
        assertArrayEquals(intArrayOf(0, 1, 2, 3, 4), AecFramer.CAPTURE_CHANNELS)
        assertEquals(5, AecFramer.RENDER_CHANNEL)
        assertTrue(AecFramer.RENDER_CHANNEL !in AecFramer.CAPTURE_CHANNELS)
    }
}
