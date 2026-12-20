package com.autom8ed.lr2.audio

import java.io.Closeable

/**
 * WebRTC's acoustic echo canceller (AEC3, from webrtc-audio-processing 2.1) in the native library
 * libloomo_aec.so (app/src/main/cpp). One render (far end) channel and [captureChannels] capture
 * (near end) channels, processed together, in blocks of 10 ms ([blockFrames] frames).
 *
 * Configuration: echo canceller on (AEC3, not the mobile AECM), multi-channel capture, the
 * high-pass filter on; noise suppression and both gain controllers off, so the output keeps the
 * microphones' level. The stream delay is set to 0 ms: on the Loomo the reference (array channel 5)
 * leads the microphones' echo by about 1 ms, and AEC3 finds the rest of the echo path itself.
 *
 * Load the library once with [load] before [create]. One thread at a time; [close] frees the
 * native state (a closed canceller passes the capture through).
 */
class EchoCanceller private constructor(
    private var handle: Long,
    val sampleRate: Int,
    val captureChannels: Int,
) : AecFramer.BlockProcessor, Closeable {

    /** Samples per channel in one 10 ms block. */
    val blockFrames: Int = sampleRate / 100

    /** Frames the output lags the input: [OUTPUT_DELAY_MS] (AEC3's internal framing). */
    val delayFrames: Int = sampleRate * OUTPUT_DELAY_MS / 1000

    /** Blocks the canceller refused (its error code); their capture was passed through as is. */
    var errors = 0L
        private set

    /** The last error code from the canceller, 0 if none. */
    var lastError = 0
        private set

    /** AEC3's own estimates; NaN when it has none yet. */
    data class Stats(
        /** Echo return loss: reference to echo in the microphones, dB. */
        val erlDb: Double,
        /** Echo return loss enhancement: the echo removed, dB. */
        val erleDb: Double,
        /** The delay AEC3 estimates between the reference and its echo, ms. */
        val delayMs: Double,
        /** Share of recent blocks where the adaptive filter diverged, 0..1. */
        val divergentFraction: Double,
    )

    override fun process(capture: ShortArray, render: ShortArray, out: ShortArray) {
        require(render.size == blockFrames && capture.size == blockFrames * captureChannels && out.size == capture.size) {
            "block sizes: render ${render.size}, capture ${capture.size}, out ${out.size}; " +
                "expected $blockFrames, ${blockFrames * captureChannels}, ${blockFrames * captureChannels}"
        }
        val rc = if (handle == 0L) -1 else nativeProcess(handle, capture, render, out)
        if (rc != 0) {
            errors++
            lastError = rc
            System.arraycopy(capture, 0, out, 0, capture.size)
        }
    }

    fun stats(): Stats {
        val v = DoubleArray(4) { Double.NaN }
        if (handle != 0L) nativeStats(handle, v)
        return Stats(v[0], v[1], v[2], v[3])
    }

    override fun close() {
        if (handle != 0L) {
            nativeDestroy(handle)
            handle = 0L
        }
    }

    companion object {
        const val LIBRARY = "loomo_aec"

        /**
         * The output lags the input by 8 ms: 128 frames at 16 kHz, by the cross-correlation of
         * input and output of white noise without a reference (host build of the same wrapper and
         * library, 2026-12-19). It comes from AEC3's framing of 10 ms frames into 4 ms blocks.
         */
        const val OUTPUT_DELAY_MS = 8

        @Volatile private var loaded = false

        /** Loads libloomo_aec.so; returns null when it is loaded, else why it is not. */
        @Synchronized
        fun load(): String? {
            if (loaded) return null
            return try {
                System.loadLibrary(LIBRARY)
                loaded = true
                null
            } catch (t: Throwable) {
                // UnsatisfiedLinkError (missing .so or ABI), SecurityException.
                "lib$LIBRARY.so not loaded: $t"
            }
        }

        /**
         * A canceller for [captureChannels] microphones at [sampleRate] Hz (a multiple of 100).
         * Throws IllegalStateException when the library is not loaded or the canceller refuses
         * the format.
         */
        fun create(sampleRate: Int = MicArrayDecoder.SAMPLE_RATE, captureChannels: Int = AecFramer.CAPTURE_CHANNELS.size): EchoCanceller {
            check(loaded) { "lib$LIBRARY.so is not loaded" }
            val h = nativeCreate(sampleRate, captureChannels)
            check(h != 0L) { "the echo canceller refused $sampleRate Hz with $captureChannels capture channels" }
            return EchoCanceller(h, sampleRate, captureChannels)
        }

        @JvmStatic private external fun nativeCreate(sampleRate: Int, captureChannels: Int): Long
        @JvmStatic private external fun nativeDestroy(handle: Long)
        @JvmStatic private external fun nativeProcess(handle: Long, capture: ShortArray, render: ShortArray, out: ShortArray): Int
        @JvmStatic private external fun nativeStats(handle: Long, out: DoubleArray)
    }
}
