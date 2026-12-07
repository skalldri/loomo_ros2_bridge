package com.autom8ed.lr2.audio

/**
 * Interleaved signed 16-bit little-endian PCM, the only format the app plays or publishes.
 * audio_common_msgs/AudioInfo calls it coding_format "wave" with sample_format "S16LE", as
 * audio_capture publishes it with `format:=wave`.
 *
 * Plain Kotlin (no Android, no ROS), so the format logic is unit-tested on the JVM.
 */
data class PcmFormat(val sampleRate: Int, val channels: Int) {

    init {
        require(sampleRate > 0) { "sampleRate must be positive, not $sampleRate" }
        require(channels > 0) { "channels must be positive, not $channels" }
    }

    /** Bytes per frame (one sample of every channel). */
    val frameBytes: Int get() = BYTES_PER_SAMPLE * channels

    val bytesPerSecond: Int get() = sampleRate * frameBytes

    /** AudioInfo.bitrate, in bits per second. */
    val bitrate: Int get() = sampleRate * BITS_PER_SAMPLE * channels

    /** Bytes in [ms] milliseconds of audio, rounded down to whole frames, at least one frame. */
    fun bytesFor(ms: Int): Int = maxOf(1, (sampleRate.toLong() * ms / 1000).toInt()) * frameBytes

    /** Duration of [bytes] of audio, in nanoseconds (partial frames count proportionally). */
    fun durationNs(bytes: Int): Long = bytes.toLong() * 1_000_000_000L / bytesPerSecond

    /** Duration of [bytes] of audio, in microseconds. */
    fun durationUs(bytes: Int): Long = bytes.toLong() * 1_000_000L / bytesPerSecond

    override fun toString() = "$sampleRate Hz x $channels ch $SAMPLE_FORMAT"

    /** The outcome of checking an AudioInfo: a format to use, or why it is refused. */
    sealed class Parsed {
        data class Accepted(val format: PcmFormat) : Parsed()
        data class Refused(val reason: String) : Parsed()
    }

    companion object {
        const val CODING_FORMAT = "wave"
        const val SAMPLE_FORMAT = "S16LE"
        const val BYTES_PER_SAMPLE = 2
        const val BITS_PER_SAMPLE = 16
        const val MIN_RATE = 8000
        const val MAX_RATE = 48000

        /** What the speaker assumes before any audio_info arrives. */
        val DEFAULT = PcmFormat(16000, 1)

        /**
         * Checks the fields of an audio_common_msgs/AudioInfo. Accepts coding_format "wave"
         * (also "wav", any case; audio_capture's other choice is "mp3") with sample_format
         * "S16LE" (any case), a rate in [MIN_RATE]..[MAX_RATE] and 1..[maxChannels] channels.
         * [channels] is the message's uint8, already widened without sign (0..255).
         */
        fun parse(
            channels: Int,
            sampleRate: Int,
            sampleFormat: String?,
            codingFormat: String?,
            maxChannels: Int = 2,
        ): Parsed {
            val coding = codingFormat?.trim()?.lowercase() ?: ""
            if (coding != "wave" && coding != "wav") {
                return Parsed.Refused("coding_format \"$codingFormat\" (only \"$CODING_FORMAT\")")
            }
            val sample = sampleFormat?.trim()?.uppercase() ?: ""
            if (sample != SAMPLE_FORMAT) {
                return Parsed.Refused("sample_format \"$sampleFormat\" (only \"$SAMPLE_FORMAT\")")
            }
            if (sampleRate < MIN_RATE || sampleRate > MAX_RATE) {
                return Parsed.Refused("sample_rate $sampleRate Hz (only $MIN_RATE..$MAX_RATE Hz)")
            }
            if (channels < 1 || channels > maxChannels) {
                return Parsed.Refused("channels $channels (only 1..$maxChannels)")
            }
            return Parsed.Accepted(PcmFormat(sampleRate, channels))
        }
    }
}
