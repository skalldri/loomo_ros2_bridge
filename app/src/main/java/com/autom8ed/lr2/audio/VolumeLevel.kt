package com.autom8ed.lr2.audio

import java.util.Locale
import kotlin.math.roundToInt

/**
 * The speaker volume as plain values: a fraction 0.0 to 1.0 (/loomo/speaker/volume) and the
 * Android stream volume index it maps to (0 to the stream's maximum). See [SpeakerVolume].
 */
object VolumeLevel {

    /** [requested] limited to 0.0..1.0; null for NaN, which is ignored. Infinities clamp. */
    fun clamp(requested: Float): Float? = if (requested.isNaN()) null else requested.coerceIn(0f, 1f)

    /** The stream index for [fraction] (clamped to 0..1) of [max], rounded half up. */
    fun toIndex(fraction: Float, max: Int): Int {
        if (max <= 0) return 0
        return (fraction.coerceIn(0f, 1f) * max).roundToInt().coerceIn(0, max)
    }

    /** A stream's current volume, read back from Android. */
    data class Reading(val index: Int, val max: Int) {
        val fraction: Double get() = if (max <= 0) 0.0 else index.toDouble() / max

        /** "0.53" */
        fun fractionText(): String = String.format(Locale.ROOT, "%.2f", fraction)
    }
}
