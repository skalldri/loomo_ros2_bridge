package com.autom8ed.lr2.audio

import kotlin.math.cos
import kotlin.math.sin

/**
 * Turns the voice service's wake-up angle (WakeupResult.getAngle(), an int) into a unit vector in
 * the `loomo_mic` frame (REP-103: x forward, y left, z up).
 *
 * The SDK documents neither the unit nor the zero direction. Until a probe on the robot settles
 * them, the angle is taken as degrees with 0 straight ahead and positive counter-clockwise seen
 * from above (REP-103), corrected by [sign] (+1 or -1) and [offsetDeg]:
 * `yaw = sign * raw + offsetDeg`. Both come from BridgeConfig, so a probe result needs no build.
 */
class WakeDirection(val sign: Int = 1, val offsetDeg: Double = 0.0) {
    init {
        require(sign == 1 || sign == -1) { "sign must be 1 or -1, not $sign" }
    }

    /** The yaw in degrees, normalised to (-180, 180]. */
    fun yawDeg(rawAngle: Int): Double {
        var d = (sign * rawAngle + offsetDeg) % 360.0
        if (d <= -180.0) d += 360.0
        if (d > 180.0) d -= 360.0
        return d
    }

    /** The unit vector (x, y, z) for [rawAngle]; z is 0 (the service gives no elevation). */
    fun vector(rawAngle: Int): Triple<Double, Double, Double> {
        val rad = Math.toRadians(yawDeg(rawAngle))
        return Triple(cos(rad), sin(rad), 0.0)
    }
}
