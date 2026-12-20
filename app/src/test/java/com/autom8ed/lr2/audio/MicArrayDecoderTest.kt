package com.autom8ed.lr2.audio

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.ByteArrayOutputStream

class MicArrayDecoderTest {

    /** A raw word: the 20-bit [sample] in bits 12..31, [tag] in bits 8..11, byte 0 zero. */
    private fun word(tag: Int, sample: Int): Int = (sample shl 12) or (tag shl 8)

    private fun bytes(words: List<Int>): ByteArray {
        val out = ByteArray(words.size * 4)
        for ((i, w) in words.withIndex()) {
            out[i * 4] = w.toByte()
            out[i * 4 + 1] = (w shr 8).toByte()
            out[i * 4 + 2] = (w shr 16).toByte()
            out[i * 4 + 3] = (w shr 24).toByte()
        }
        return out
    }

    /** Frame [f]: channel c holds the 20-bit sample (f * 6 + c) * 16, so its 16-bit value is f * 6 + c. */
    private fun frameWords(f: Int): List<Int> = (0 until 6).map { c -> word(c, (f * 6 + c) * 16) }

    private fun frames(range: IntRange): List<Int> = range.flatMap { frameWords(it) }

    /** The S16LE output expected for frames [range]. */
    private fun expected(range: IntRange): ByteArray {
        val out = ByteArrayOutputStream()
        for (f in range) for (c in 0 until 6) {
            val v = f * 6 + c
            out.write(v and 0xFF)
            out.write((v shr 8) and 0xFF)
        }
        return out.toByteArray()
    }

    private fun s16(b: ByteArray, i: Int): Int = ((b[2 * i + 1].toInt() shl 8) or (b[2 * i].toInt() and 0xFF)).toShort().toInt()

    @Test
    fun locksAfterTwoFramesAndOutputsThem() {
        val d = MicArrayDecoder()
        val a = bytes(frameWords(0))
        assertEquals(0, d.decode(a, a.size).size)
        assertFalse(d.locked)
        val b = bytes(frames(1..3))
        assertArrayEquals(expected(0..3), d.decode(b, b.size))
        assertTrue(d.locked)
        assertEquals(4L, d.frames)
        assertEquals(0L, d.resyncs)
        assertEquals(0L, d.skippedWords)
    }

    @Test
    fun twentyBitSamplesBecomeTheirTopSixteenBits() {
        val samples = listOf(0x12345, -1, -(1 shl 19), (1 shl 19) - 1, 0, 15)
        val words = samples.mapIndexed { c, s -> word(c, s) }
        val d = MicArrayDecoder(lockFrames = 1)
        val out = d.decode(bytes(words), 24)
        assertEquals(12, out.size)
        assertEquals(0x1234, s16(out, 0))
        assertEquals(-1, s16(out, 1))
        assertEquals(-32768, s16(out, 2))
        assertEquals(32767, s16(out, 3))
        assertEquals(0, s16(out, 4))
        assertEquals(0, s16(out, 5)) // 15 >> 4
        for ((c, s) in samples.withIndex()) assertEquals(s, MicArrayDecoder.sample20(words[c]))
    }

    @Test
    fun startUpJunkIsSkippedWithoutAResync() {
        val junk = List(3744) { if (it % 3 == 0) 0x40404040 else 0 }
        val all = bytes(junk + frames(0..9))
        val d = MicArrayDecoder()
        assertArrayEquals(expected(0..9), d.decode(all, all.size))
        assertEquals(0L, d.resyncs)
        assertEquals(3744L, d.skippedWords)
    }

    @Test
    fun zerosNeverLock() {
        val zeros = ByteArray(4 * 6 * 1000)
        val d = MicArrayDecoder()
        assertEquals(0, d.decode(zeros, zeros.size).size)
        assertFalse(d.locked)
        // Each zero (tag 0) starts a frame that the next zero breaks; the last one is still held.
        assertEquals(5999L, d.skippedWords)
    }

    @Test
    fun wordsSplitAcrossBuffersDecodeTheSame() {
        val all = bytes(frames(0..19))
        val d = MicArrayDecoder()
        val out = ByteArrayOutputStream()
        var i = 0
        var step = 1
        while (i < all.size) {
            val n = minOf(step, all.size - i)
            out.write(d.decode(all.copyOfRange(i, i + n), n))
            i += n
            step = step % 7 + 1 // 1..7 bytes: every split position
        }
        assertArrayEquals(expected(0..19), out.toByteArray())
        assertEquals(0L, d.resyncs)
    }

    @Test
    fun lengthBelowTheArraySizeIsHonoured() {
        val all = bytes(frames(0..3))
        val d = MicArrayDecoder()
        assertArrayEquals(expected(0..1), d.decode(all, 48))
    }

    @Test
    fun aMissingWordResyncsAndRelocks() {
        val words = frames(0..9).toMutableList()
        words.removeAt(4 * 6 + 2) // frame 4 loses channel 2
        val all = bytes(words)
        val d = MicArrayDecoder()
        val out = d.decode(all, all.size)
        assertEquals(1L, d.resyncs)
        assertTrue(d.locked)
        // Frames 0-3 come out; frame 4 is lost; the decoder relocks on frames 5 and 6.
        assertArrayEquals(expected(0..3) + expected(5..9), out)
        // Frame 4's channels 0, 1 (dropped at the break), 3, 4, 5 (no tag 0 to start on).
        assertEquals(5L, d.skippedWords)
    }

    @Test
    fun aNonZeroLowByteBreaksTheLock() {
        val words = frames(0..5).toMutableList()
        words[3 * 6 + 1] = words[3 * 6 + 1] or 0x40
        val all = bytes(words)
        val d = MicArrayDecoder()
        val out = d.decode(all, all.size)
        assertEquals(1L, d.resyncs)
        // Frames 0-2 out; frame 3 broken; frames 4 and 5 relock and come out.
        assertArrayEquals(expected(0..2) + expected(4..5), out)
    }

    @Test
    fun resetForgetsTheLockWithoutCountingAResync() {
        val d = MicArrayDecoder()
        val a = bytes(frames(0..2) + frameWords(3).take(3))
        d.decode(a, a.size)
        assertTrue(d.locked)
        d.reset()
        assertFalse(d.locked)
        assertEquals(3L, d.skippedWords)
        val b = bytes(frames(10..11))
        assertArrayEquals(expected(10..11), d.decode(b, b.size))
        assertEquals(0L, d.resyncs)
    }

    @Test
    fun aMeasuredSizeBufferGivesWholeFrames() {
        // 9216-byte buffers as the voice service sends them: 384 frames each.
        val d = MicArrayDecoder()
        val all = bytes(frames(0 until 768))
        val first = d.decode(all.copyOfRange(0, 9216), 9216)
        val second = d.decode(all.copyOfRange(9216, 18432), 9216)
        assertEquals(384 * 12, first.size)
        assertEquals(384 * 12, second.size)
    }

    @Test
    fun channelExtraction() {
        val frames = expected(0..3)
        val ch3 = MicArrayDecoder.channel(frames, 3)
        assertEquals(8, ch3.size)
        for (f in 0..3) assertEquals(f * 6 + 3, s16(ch3, f))
        val ch0 = MicArrayDecoder.channel(frames, 0)
        for (f in 0..3) assertEquals(f * 6, s16(ch0, f))
    }

    @Test(expected = IllegalArgumentException::class)
    fun channelOutOfRange() {
        MicArrayDecoder.channel(ByteArray(12), 6)
    }

    @Test
    fun rawRateConstant() {
        assertEquals(384000, MicArrayDecoder.RAW_BYTES_PER_SECOND)
        assertEquals(192000, MicArrayDecoder.FORMAT.bytesPerSecond)
        assertEquals(1_536_000, MicArrayDecoder.FORMAT.bitrate)
    }
}
