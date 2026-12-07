package com.autom8ed.lr2.audio

/**
 * Cuts the microphone's callback data, whatever its sizes, into chunks of exactly [chunkBytes],
 * each with the capture time of its first sample.
 *
 * The time comes from the arrival: the last byte received arrived at `arrivalUs`, so a sample
 * `n` bytes before the end of what has arrived was captured `format.durationUs(n)` earlier. This
 * is the plan's "arrival time minus the chunk duration", carried over chunk boundaries. Any delay
 * between capture and the callback (the voice service's own buffering) is not known and not
 * subtracted. Not thread-safe: the SDK delivers callbacks on one thread at a time.
 */
class Rechunker(val format: PcmFormat, val chunkBytes: Int) {
    init {
        require(chunkBytes > 0 && chunkBytes % format.frameBytes == 0) {
            "chunkBytes ($chunkBytes) must be a positive multiple of the frame size (${format.frameBytes})"
        }
    }

    class Chunk(val data: ByteArray, val firstSampleUs: Long)

    private val buf = ByteArray(chunkBytes)
    private var fill = 0

    /** Bytes waiting for the next chunk. */
    val pendingBytes: Int get() = fill

    /** Adds [length] bytes of [data] that arrived at [arrivalUs]; returns the chunks completed. */
    fun push(data: ByteArray, length: Int, arrivalUs: Long): List<Chunk> {
        val n = length.coerceIn(0, data.size)
        if (n == 0) return emptyList()
        var out: MutableList<Chunk>? = null
        // Bytes still to come after the current chunk's first byte, counting what arrives now.
        var afterStart = fill + n
        var off = 0
        while (off < n) {
            val take = minOf(chunkBytes - fill, n - off)
            System.arraycopy(data, off, buf, fill, take)
            fill += take
            off += take
            if (fill == chunkBytes) {
                if (out == null) out = ArrayList(2)
                out.add(Chunk(buf.copyOf(), arrivalUs - format.durationUs(afterStart)))
                afterStart -= chunkBytes
                fill = 0
            }
        }
        return out ?: emptyList()
    }

    fun reset() {
        fill = 0
    }
}
