package com.autom8ed.lr2.audio

/**
 * Cuts a byte stream into whole frames: the bytes of a partial frame at the end of one chunk are
 * kept and put in front of the next. AudioTrack refuses a write that is not a whole number of
 * frames, and a sender may split a chunk anywhere. Not thread-safe: one per consumer.
 */
class FrameAligner(val frameBytes: Int) {
    init {
        require(frameBytes > 0) { "frameBytes must be positive, not $frameBytes" }
    }

    private var carry = ByteArray(0)

    /** Bytes held back from the last chunk, less than one frame. */
    val pendingBytes: Int get() = carry.size

    /** Returns the whole frames of [carry] + [chunk]; null when they make no whole frame yet. */
    fun align(chunk: ByteArray): ByteArray? {
        val total = carry.size + chunk.size
        val whole = total / frameBytes * frameBytes
        if (whole == 0) {
            carry = carry + chunk
            return null
        }
        if (carry.isEmpty() && whole == chunk.size) return chunk
        val all = if (carry.isEmpty()) chunk else carry + chunk
        val out = all.copyOfRange(0, whole)
        carry = all.copyOfRange(whole, total)
        return out
    }

    fun reset() {
        carry = ByteArray(0)
    }
}
