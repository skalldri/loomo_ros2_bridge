package com.autom8ed.lr2.audio

import java.util.ArrayDeque

/**
 * Feeds chunks of the microphone array to an echo canceller that works on fixed blocks (WebRTC's
 * 10 ms frames), and gives the cleaned microphones back in chunks of the same size.
 *
 * Input: chunks of exactly [chunkFrames] frames of [INPUT_CHANNELS] interleaved S16LE channels,
 * the array's tag order 0..5. Each block of [blockFrames] frames is split into the capture
 * (near end): the microphones [CAPTURE_CHANNELS] = ch0, ch1, ch2, ch3, ch4, interleaved in that
 * order; and the render (far end): [RENDER_CHANNEL] = ch5, the speaker's echo reference.
 *
 * Output: chunks of exactly [chunkFrames] frames of the processed capture, [CAPTURE_CHANNELS.size]
 * interleaved S16LE channels in the order above. The canceller's output lags its input by
 * [delayFrames] (AEC3: 128 frames, 8 ms at 16 kHz, from its internal framing); those first frames
 * after a start or a [reset] are dropped, so output chunk k holds exactly the instants of input
 * chunk k and is returned with input chunk k's [tag] (its stamp, unchanged).
 *
 * Latency: [chunkFrames] is not a multiple of [blockFrames] (512 frames = 3.2 blocks), so up to
 * `blockFrames - 1` frames wait in the input block, and [delayFrames] more in the canceller.
 * Output chunk k is returned by the [push] of input chunk k + 1, always: one chunk per push, a
 * fixed delay of one chunk (32 ms at 16 kHz) between a chunk's arrival and its cleaned copy. The
 * first push returns nothing.
 *
 * Plain Kotlin and not thread-safe (one caller), so the framing and the channel mapping are
 * unit-tested on the JVM with a fake [BlockProcessor].
 */
class AecFramer<T>(
    private val processor: BlockProcessor,
    val chunkFrames: Int = MicStream.CHUNK_FRAMES,
    val blockFrames: Int = MicArrayDecoder.SAMPLE_RATE / 100,
    /** Frames the processor's output lags its input. */
    val delayFrames: Int = 0,
) {
    /** The canceller: one block in, one block out. */
    fun interface BlockProcessor {
        /**
         * Processes one block: [capture] holds `blockFrames * CAPTURE_CHANNELS.size` interleaved
         * samples, [render] `blockFrames` samples; writes the cleaned capture into [out] (same
         * layout as [capture]).
         */
        fun process(capture: ShortArray, render: ShortArray, out: ShortArray)
    }

    class Chunk<T>(val data: ByteArray, val tag: T)

    init {
        require(blockFrames in 1..chunkFrames) { "blockFrames ($blockFrames) must be in 1..chunkFrames ($chunkFrames)" }
        // Chunk k must be out once chunk k + 1 is in: 2 chunks - (block - 1) - delay >= 1 chunk.
        require(delayFrames in 0..chunkFrames - blockFrames + 1) {
            "delayFrames ($delayFrames) must be in 0..${chunkFrames - blockFrames + 1}"
        }
    }

    private val captureChannels = CAPTURE_CHANNELS.size
    private val inFrameBytes = INPUT_CHANNELS * BYTES
    private val outFrameBytes = captureChannels * BYTES
    private val outChunkBytes = chunkFrames * outFrameBytes

    /** Bytes of one input chunk. */
    val inputChunkBytes = chunkFrames * inFrameBytes

    private val capture = ShortArray(blockFrames * captureChannels)
    private val render = ShortArray(blockFrames)
    private val cleaned = ShortArray(blockFrames * captureChannels)
    private var blockFill = 0

    // Processed frames waiting to be returned: at most two chunks plus a block.
    private val outBuf = ByteArray(2 * outChunkBytes + blockFrames * outFrameBytes)
    private var outFill = 0
    /** Output frames still to drop: the canceller's delay, after a start or a reset. */
    private var skipFrames = delayFrames
    private val tags = ArrayDeque<T>()

    /** Frames waiting in the input block. */
    val pendingFrames: Int get() = blockFill

    /**
     * Adds one input chunk ([inputChunkBytes] bytes) with its [tag]; returns the output chunk of
     * the previous input chunk, or null after the first push (or a [reset]).
     */
    fun push(data: ByteArray, tag: T): Chunk<T>? {
        require(data.size == inputChunkBytes) { "chunk of ${data.size} bytes, expected $inputChunkBytes" }
        tags.addLast(tag)
        var off = 0
        for (f in 0 until chunkFrames) {
            val c0 = blockFill * captureChannels
            for (i in 0 until captureChannels) capture[c0 + i] = s16(data, off + CAPTURE_CHANNELS[i] * BYTES)
            render[blockFill] = s16(data, off + RENDER_CHANNEL * BYTES)
            off += inFrameBytes
            if (++blockFill == blockFrames) {
                processor.process(capture, render, cleaned)
                val skip = minOf(skipFrames, blockFrames)
                skipFrames -= skip
                var o = outFill
                for (i in skip * captureChannels until cleaned.size) {
                    val s = cleaned[i].toInt()
                    outBuf[o] = s.toByte()
                    outBuf[o + 1] = (s shr 8).toByte()
                    o += BYTES
                }
                outFill = o
                blockFill = 0
            }
        }
        // Chunk k leaves once chunk k + 1 is in: by then at least 512 (k + 2) - 159 frames are
        // done, 512 (k + 2) - 159 - delay of them out.
        if (tags.size < 2) return null
        check(outFill >= outChunkBytes) { "only $outFill bytes processed for a chunk of $outChunkBytes" }
        val out = outBuf.copyOf(outChunkBytes)
        System.arraycopy(outBuf, outChunkBytes, outBuf, 0, outFill - outChunkBytes)
        outFill -= outChunkBytes
        return Chunk(out, tags.pollFirst()!!)
    }

    /** Drops everything waiting: the next chunk starts afresh (after a gap in the input). */
    fun reset() {
        blockFill = 0
        outFill = 0
        skipFrames = delayFrames
        tags.clear()
    }

    companion object {
        private const val BYTES = PcmFormat.BYTES_PER_SAMPLE

        /** Channels of the array's chunks. */
        const val INPUT_CHANNELS = MicArrayDecoder.CHANNELS

        /** The array channels fed to the canceller as microphones, in output order. */
        val CAPTURE_CHANNELS = intArrayOf(0, 1, 2, 3, 4)

        /** The array channel fed to the canceller as the far end: the speaker's echo reference. */
        const val RENDER_CHANNEL = 5

        /** The cleaned output: the five microphones, 16 kHz S16LE. */
        val OUTPUT_FORMAT = PcmFormat(MicArrayDecoder.SAMPLE_RATE, CAPTURE_CHANNELS.size)

        private fun s16(b: ByteArray, at: Int): Short = ((b[at].toInt() and 0xFF) or (b[at + 1].toInt() shl 8)).toShort()
    }
}
