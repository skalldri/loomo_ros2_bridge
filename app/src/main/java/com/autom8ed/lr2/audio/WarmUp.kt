package com.autom8ed.lr2.audio

/**
 * Starts an audio output by writing silence until it has played some. The first playback after a
 * boot of the Loomo stalls for over a second inside Android; this takes that stall before there is
 * a sound to lose. Plain Kotlin, so it is unit-tested on the JVM.
 *
 * The writes block while the output's buffer is full, so a stalled output holds the caller here,
 * and no more silence than the buffer (plus one chunk) is written before it starts.
 */
object WarmUp {
    /** Whether the output played anything, and how many chunks were written. */
    data class Result(val started: Boolean, val chunks: Int)

    /**
     * Writes [chunk] with [write] (which returns the bytes written, or an error below zero) until
     * [framesPlayed] is above zero. Gives up after [maxChunks] or a short or failed write.
     */
    fun run(chunk: ByteArray, maxChunks: Int, write: (ByteArray) -> Int, framesPlayed: () -> Int): Result {
        var chunks = 0
        while (chunks < maxChunks && write(chunk) == chunk.size) {
            chunks++
            if (framesPlayed() > 0) return Result(true, chunks)
        }
        return Result(framesPlayed() > 0, chunks)
    }
}
