package com.autom8ed.lr2.audio

/**
 * Tells silence from sound in S16LE PCM: a chunk is silent when every sample's absolute value is
 * at most [threshold] (0 = only exact digital zeros). The speaker's producer, audio_capture on an
 * ALSA loopback, publishes zeros all the time while nothing plays, so silence has to count as
 * "no data" for the speaker to pause.
 */
class SilenceDetector(val threshold: Int = 0) {
    init {
        require(threshold in 0..MAX_THRESHOLD) { "threshold must be in 0..$MAX_THRESHOLD, not $threshold" }
    }

    /** True when every whole 16-bit sample in the first [length] bytes of [data] is within the threshold. */
    fun isSilent(data: ByteArray, length: Int = data.size): Boolean {
        val n = length.coerceIn(0, data.size) and 1.inv()
        var i = 0
        while (i < n) {
            val sample = (data[i].toInt() and 0xFF) or (data[i + 1].toInt() shl 8)
            if (sample > threshold || sample < -threshold) return false
            i += 2
        }
        return true
    }

    companion object {
        const val MAX_THRESHOLD = 32767
    }
}
