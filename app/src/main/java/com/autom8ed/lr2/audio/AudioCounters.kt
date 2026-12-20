package com.autom8ed.lr2.audio

import java.util.ArrayDeque

/**
 * The change of a cumulative counter over the last [windowNs], from readings taken at any rate
 * (the diagnostics read once a second). Not thread-safe: one reader.
 */
class WindowCounter(val windowNs: Long) {
    private class Reading(val atNs: Long, val value: Long)

    private val readings = ArrayDeque<Reading>()

    /** Records [value] read at [nowNs] and returns its increase over the window. */
    fun update(nowNs: Long, value: Long): Long {
        readings.addLast(Reading(nowNs, value))
        // Keep one reading at or before the window's start as the baseline.
        while (readings.size > 1) {
            val second = readings.elementAt(1)
            if (second.atNs <= nowNs - windowNs) readings.pollFirst() else break
        }
        return value - readings.peekFirst()!!.value
    }

    /** The span the last [update] covered, in ns (less than the window right after a start). */
    fun spanNs(nowNs: Long): Long = readings.peekFirst()?.let { nowNs - it.atNs } ?: 0L
}

/**
 * Microphone callback accounting: callbacks, bytes and callback sizes, to confirm the voice
 * service's format on the robot. Written on the SDK's callback thread, read by the reporter.
 */
class CaptureMeter {
    class Window(
        val callbacks: Long,
        val bytes: Long,
        val minSize: Int,
        val maxSize: Int,
        val spanNs: Long,
    ) {
        /** Bytes per second over the window; 0 for an empty span. */
        val bytesPerSecond: Double get() = if (spanNs > 0) bytes * 1e9 / spanNs else 0.0
    }

    private var callbacks = 0L
    private var bytes = 0L
    private var minSize = Int.MAX_VALUE
    private var maxSize = 0
    private var startNs = 0L
    private var totalBytes = 0L

    /** Starts a fresh window at [nowNs] (also on a switch into streaming). */
    @Synchronized
    fun reset(nowNs: Long) {
        callbacks = 0
        bytes = 0
        minSize = Int.MAX_VALUE
        maxSize = 0
        startNs = nowNs
    }

    @Synchronized
    fun add(size: Int) {
        callbacks++
        bytes += size
        totalBytes += size
        if (size < minSize) minSize = size
        if (size > maxSize) maxSize = size
    }

    /** Bytes since construction (never reset). */
    @Synchronized
    fun totalBytes(): Long = totalBytes

    /** The window since the last reset, at [nowNs]; then starts a new one. */
    @Synchronized
    fun take(nowNs: Long): Window {
        val w = Window(callbacks, bytes, if (callbacks == 0L) 0 else minSize, maxSize, nowNs - startNs)
        reset(nowNs)
        return w
    }
}

/**
 * The echo canceller's processing time per chunk, over a window: written by the canceller's
 * thread, read by the reporter.
 */
class ProcessingMeter {
    class Window(
        val chunks: Long,
        /** Summed processing time, ns. */
        val totalNs: Long,
        val maxNs: Long,
        val spanNs: Long,
    ) {
        /** Mean processing time per chunk, ms; 0 without chunks. */
        val meanMs: Double get() = if (chunks > 0) totalNs / 1e6 / chunks else 0.0
        val maxMs: Double get() = maxNs / 1e6

        /** Processing time as a share of the window, in % of one core. */
        val percentOfCore: Double get() = if (spanNs > 0) 100.0 * totalNs / spanNs else 0.0
    }

    private var chunks = 0L
    private var totalNs = 0L
    private var maxNs = 0L
    private var startNs = 0L

    @Synchronized
    fun reset(nowNs: Long) {
        chunks = 0
        totalNs = 0
        maxNs = 0
        startNs = nowNs
    }

    @Synchronized
    fun add(ns: Long) {
        chunks++
        totalNs += ns
        if (ns > maxNs) maxNs = ns
    }

    /** The window since the last reset, at [nowNs]; then starts a new one. */
    @Synchronized
    fun take(nowNs: Long): Window {
        val w = Window(chunks, totalNs, maxNs, nowNs - startNs)
        reset(nowNs)
        return w
    }
}
