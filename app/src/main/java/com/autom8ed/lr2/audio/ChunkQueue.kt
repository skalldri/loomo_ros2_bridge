package com.autom8ed.lr2.audio

import java.util.ArrayDeque
import java.util.concurrent.TimeUnit
import java.util.concurrent.locks.ReentrantLock
import kotlin.concurrent.withLock

/**
 * A bounded queue of audio chunks, bounded in bytes. The newest audio wins: when a chunk does not
 * fit, the oldest chunks are dropped until it does, and counted. A chunk larger than the whole
 * capacity keeps only its newest [capacityBytes] (rounded down to whole frames of [frameBytes]).
 *
 * One producer (the ROS subscription) and one consumer (the speaker's writer thread). Plain
 * Kotlin, so the drop policy is unit-tested on the JVM.
 */
class ChunkQueue(capacityBytes: Int, private val frameBytes: Int = 1) {

    private val lock = ReentrantLock()
    private val notEmpty = lock.newCondition()
    private val chunks = ArrayDeque<ByteArray>()

    /** The bound in bytes, whole frames. */
    val capacityBytes: Int = maxOf(frameBytes, capacityBytes / frameBytes * frameBytes)

    private var queued = 0
    private var droppedChunks = 0L
    private var droppedBytes = 0L
    private var offered = 0L

    /** Bytes waiting now. */
    fun queuedBytes(): Int = lock.withLock { queued }

    /** Chunks dropped since construction (never reset). */
    fun droppedChunks(): Long = lock.withLock { droppedChunks }

    /** Bytes dropped since construction (never reset). */
    fun droppedBytes(): Long = lock.withLock { droppedBytes }

    /** Chunks offered since construction (never reset). */
    fun offeredChunks(): Long = lock.withLock { offered }

    /**
     * Adds [chunk] at the tail. Returns the number of chunks dropped to make room (a trimmed
     * oversized chunk counts as one dropped). An empty chunk is ignored.
     */
    fun offer(chunk: ByteArray): Int = lock.withLock {
        if (chunk.isEmpty()) return 0
        offered++
        var dropped = 0
        var c = chunk
        if (c.size > capacityBytes) {
            droppedBytes += (c.size - capacityBytes).toLong()
            c = c.copyOfRange(c.size - capacityBytes, c.size)
            dropped++
        }
        while (queued + c.size > capacityBytes) {
            val old = chunks.pollFirst() ?: break
            queued -= old.size
            droppedBytes += old.size.toLong()
            dropped++
        }
        chunks.addLast(c)
        queued += c.size
        droppedChunks += dropped
        notEmpty.signal()
        dropped
    }

    /** Takes the oldest chunk, waiting up to [timeoutMs] for one; null if none came. */
    fun poll(timeoutMs: Long): ByteArray? = lock.withLock {
        var waitNs = TimeUnit.MILLISECONDS.toNanos(timeoutMs)
        while (chunks.isEmpty()) {
            if (waitNs <= 0) return null
            waitNs = notEmpty.awaitNanos(waitNs)
        }
        val c = chunks.pollFirst()!!
        queued -= c.size
        c
    }

    /** Takes every chunk waiting now, oldest first, without waiting. */
    fun drain(): List<ByteArray> = lock.withLock {
        val out = ArrayList<ByteArray>(chunks)
        chunks.clear()
        queued = 0
        out
    }

    /** Waits up to [timeoutMs] until a chunk is queued; true if one is. Takes nothing. */
    fun awaitData(timeoutMs: Long): Boolean = lock.withLock {
        var waitNs = TimeUnit.MILLISECONDS.toNanos(timeoutMs)
        while (chunks.isEmpty()) {
            if (waitNs <= 0) return false
            waitNs = notEmpty.awaitNanos(waitNs)
        }
        true
    }

    /** Drops everything queued, without counting it as dropped (a format change or a stop). */
    fun clear(): Int = lock.withLock {
        val n = queued
        chunks.clear()
        queued = 0
        n
    }
}
