package com.autom8ed.lr2.audio

/**
 * Decodes the voice service's raw microphone-array stream (IRecognizer.startMicArrayRecording,
 * through the mic-array helper) into interleaved S16LE frames of [CHANNELS] channels.
 *
 * The stream, as measured on the robot (2026-12-17): little-endian 32-bit words, [CHANNELS] per
 * frame, 16 kHz. In each word byte 0 is 0x00, the low nibble of byte 1 is the channel tag (0 to 5,
 * in order) and bits 12 to 31 are a signed 20-bit sample. The first few thousand words after a
 * start are junk (zeros, 0x40 bytes), and the stream could lose words, so the decoder:
 *  - locks only after [lockFrames] whole frames with the tags 0..5 in order (a zero word has tag
 *    0, but zeros never make the sequence 0, 1, 2, ...);
 *  - while locked, checks every word's tag and low byte; on a mismatch it drops the partial frame,
 *    counts a [resyncs], and locks again the same way;
 *  - converts each sample to 16 bits by dropping its 4 lowest bits (`word >> 16`): the 20-bit
 *    value's top 16 bits are bytes 2 and 3 of the word, already little-endian.
 *
 * Words may be split across buffers. Plain Kotlin (no Android, no ROS), unit-tested on the JVM.
 * Not thread-safe: one caller at a time.
 */
class MicArrayDecoder(val lockFrames: Int = LOCK_FRAMES) {
    init {
        require(lockFrames >= 1) { "lockFrames must be at least 1, not $lockFrames" }
    }

    /** True while the tag sequence is followed. */
    var locked = false
        private set

    /** Times a lock was lost (not counting the first lock after a start or [reset]). */
    var resyncs = 0L
        private set

    /** Words dropped because they were not part of a whole, in-order frame. */
    var skippedWords = 0L
        private set

    /** Frames output. */
    var frames = 0L
        private set

    private val carry = ByteArray(WORD_BYTES)
    private var carryLen = 0

    /** S16LE samples of the words since the last whole frame (or, unlocked, since the lock began). */
    private val staging = ByteArray(lockFrames * CHANNELS * OUT_BYTES)
    private var stagingWords = 0

    /** Decodes [length] bytes of [data]; returns the whole frames completed, S16LE interleaved. */
    fun decode(data: ByteArray, length: Int): ByteArray {
        val n = length.coerceIn(0, data.size)
        val out = ByteArray(((carryLen + n) / WORD_BYTES + stagingWords) * OUT_BYTES)
        var outLen = 0
        var i = 0
        if (carryLen > 0) {
            while (carryLen < WORD_BYTES && i < n) carry[carryLen++] = data[i++]
            if (carryLen < WORD_BYTES) return EMPTY
            outLen = word(carry[0], carry[1], carry[2], carry[3], out, outLen)
            carryLen = 0
        }
        while (i + WORD_BYTES <= n) {
            outLen = word(data[i], data[i + 1], data[i + 2], data[i + 3], out, outLen)
            i += WORD_BYTES
        }
        while (i < n) carry[carryLen++] = data[i++]
        return if (outLen == out.size) out else out.copyOf(outLen)
    }

    /** Forgets any partial word or frame and the lock (after a gap in the stream). */
    fun reset() {
        carryLen = 0
        skippedWords += stagingWords
        stagingWords = 0
        locked = false
    }

    private fun word(b0: Byte, b1: Byte, b2: Byte, b3: Byte, out: ByteArray, outLen: Int): Int {
        val tag = tagOf(b0, b1)
        if (tag != stagingWords % CHANNELS) {
            skippedWords += stagingWords
            stagingWords = 0
            if (locked) {
                resyncs++
                locked = false
            }
            if (tag != 0) {
                skippedWords++
                return outLen
            }
        }
        staging[stagingWords * OUT_BYTES] = b2
        staging[stagingWords * OUT_BYTES + 1] = b3
        stagingWords++
        if (stagingWords % CHANNELS != 0) return outLen
        if (!locked && stagingWords < lockFrames * CHANNELS) return outLen
        val bytes = stagingWords * OUT_BYTES
        System.arraycopy(staging, 0, out, outLen, bytes)
        frames += stagingWords / CHANNELS
        stagingWords = 0
        locked = true
        return outLen + bytes
    }

    companion object {
        const val CHANNELS = 6
        const val SAMPLE_RATE = 16000
        const val WORD_BYTES = 4
        private const val OUT_BYTES = 2

        /** Whole frames in tag order before the decoder locks. */
        const val LOCK_FRAMES = 2

        /** The raw stream's byte rate: 16 kHz x 6 words of 4 bytes = 384000 B/s. */
        const val RAW_BYTES_PER_SECOND = SAMPLE_RATE * CHANNELS * WORD_BYTES

        /** The decoded format. */
        val FORMAT = PcmFormat(SAMPLE_RATE, CHANNELS)

        private val EMPTY = ByteArray(0)

        /** The channel tag of a word from its two low bytes, or -1 when byte 0 is not zero. */
        fun tagOf(b0: Byte, b1: Byte): Int = if (b0.toInt() != 0) -1 else b1.toInt() and 0x0F

        /** The signed 20-bit sample of a raw word (read as a little-endian int). */
        fun sample20(word: Int): Int = word shr SAMPLE_SHIFT

        private const val SAMPLE_SHIFT = 12

        /**
         * One channel of S16LE frames of [channels] channels: [channel]'s samples, S16LE mono.
         */
        fun channel(frames: ByteArray, channel: Int, channels: Int = CHANNELS): ByteArray {
            require(channel in 0 until channels) { "channel $channel is not in 0..${channels - 1}" }
            val frameBytes = channels * OUT_BYTES
            val count = frames.size / frameBytes
            val out = ByteArray(count * OUT_BYTES)
            var src = channel * OUT_BYTES
            var dst = 0
            for (f in 0 until count) {
                out[dst] = frames[src]
                out[dst + 1] = frames[src + 1]
                src += frameBytes
                dst += OUT_BYTES
            }
            return out
        }
    }
}
