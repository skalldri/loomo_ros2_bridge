package com.autom8ed.lr2.audio

import org.junit.Assert.assertEquals
import org.junit.Test

private const val EPS = 1e-9

class WakeDirectionTest {

    @Test
    fun zeroIsStraightAhead() {
        val (x, y, z) = WakeDirection().vector(0)
        assertEquals(1.0, x, EPS)
        assertEquals(0.0, y, EPS)
        assertEquals(0.0, z, EPS)
    }

    @Test
    fun positiveIsCounterClockwise() {
        // REP-103: +90 deg is to the left, +y.
        val (x, y, _) = WakeDirection().vector(90)
        assertEquals(0.0, x, EPS)
        assertEquals(1.0, y, EPS)
    }

    @Test
    fun signFlipsLeftAndRight() {
        val (_, y, _) = WakeDirection(sign = -1).vector(90)
        assertEquals(-1.0, y, EPS)
    }

    @Test
    fun offsetIsAdded() {
        val w = WakeDirection(sign = 1, offsetDeg = -90.0)
        assertEquals(0.0, w.yawDeg(90), EPS)
        val (x, y, _) = w.vector(180)
        assertEquals(0.0, x, EPS)
        assertEquals(1.0, y, EPS)
    }

    @Test
    fun yawIsNormalised() {
        val w = WakeDirection()
        assertEquals(180.0, w.yawDeg(180), EPS)
        assertEquals(-90.0, w.yawDeg(270), EPS)
        assertEquals(0.0, w.yawDeg(360), EPS)
        assertEquals(180.0, w.yawDeg(-180), EPS)
        assertEquals(10.0, w.yawDeg(730), EPS)
    }

    @Test
    fun vectorIsUnitLength() {
        val w = WakeDirection(sign = -1, offsetDeg = 12.5)
        for (a in -400..400 step 7) {
            val (x, y, z) = w.vector(a)
            assertEquals(1.0, x * x + y * y + z * z, 1e-12)
        }
    }

    @Test(expected = IllegalArgumentException::class)
    fun signMustBeOneOrMinusOne() {
        WakeDirection(sign = 2)
    }
}
