package com.autom8ed.lr2

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.sqrt

class TiltSessionTest {
    /** What Segway's service puts in BASE_IMU's floatData for a controller count of 0.01 degree. */
    private fun sdkValue(counts: Int): Float = (counts * PI / 32767.0).toFloat()

    private val periodUs = 50_000L // the 20 Hz BASE_IMU rate

    /** Feeds [n] samples at 20 Hz from [startUs]; returns the summaries produced and the next timestamp. */
    private fun feed(
        s: TiltSession, startUs: Long, n: Int,
        rollCounts: (Int) -> Int = { 0 }, pitchCounts: (Int) -> Int = { 0 },
        x: Double = 0.0, y: Double = 0.0, theta: Double = 0.0,
    ): Pair<List<TiltSession.Summary>, Long> {
        val out = ArrayList<TiltSession.Summary>()
        var t = startUs
        for (i in 0 until n) {
            s.addSample(t, sdkValue(pitchCounts(i)), sdkValue(rollCounts(i)), x, y, theta)?.let { out.add(it) }
            t += periodUs
        }
        return Pair(out, t)
    }

    @Test
    fun runningStatsMatchesTheTextbook() {
        val r = RunningStats()
        assertTrue(r.mean.isNaN())
        assertTrue(r.std.isNaN())
        for (v in listOf(2.0, 4.0, 4.0, 4.0, 5.0, 5.0, 7.0, 9.0)) r.add(v)
        assertEquals(8, r.count)
        assertEquals(5.0, r.mean, 1e-12)
        assertEquals(sqrt(32.0 / 7.0), r.std, 1e-12) // sample standard deviation
        assertEquals(2.0, r.min, 0.0)
        assertEquals(9.0, r.max, 0.0)
    }

    @Test
    fun aSessionSettlesThenAveragesForTheWindow() {
        val s = TiltSession(settleUs = 1_000_000L, windowUs = 2_000_000L)
        // Roll of -89 counts in BASE_IMU is +0.89 degree in ROS terms; pitch of 25 counts is +0.25.
        val (summaries, _) = feed(s, 10_000_000L, 70, rollCounts = { -89 }, pitchCounts = { 25 })
        assertEquals(1, summaries.size)
        val sum = summaries[0]
        assertEquals(1, sum.index)
        assertEquals(0, sum.interruptions)
        assertEquals(0.89, sum.rollDeg.mean, 1e-4)
        assertEquals(0.25, sum.pitchDeg.mean, 1e-4)
        assertEquals(0.0, sum.rollDeg.std, 1e-9)
        assertEquals(2.0, sum.durationS, 1e-9)
        // 2 s at 20 Hz, both ends included.
        assertEquals(41, sum.samples)
        // The raw SDK means are kept too, for checking the correction later.
        assertEquals(sdkValue(-89).toDouble(), sum.sdkRollMean, 1e-7)
    }

    @Test
    fun theStatisticsSeeTheSway() {
        val s = TiltSession(settleUs = 500_000L, windowUs = 1_000_000L)
        // Alternate +1.00 and +2.00 degree of roll (BASE_IMU sign is opposite).
        val (summaries, _) = feed(s, 0L, 40, rollCounts = { i -> if (i % 2 == 0) -100 else -200 })
        val sum = summaries.first()
        assertEquals(1.5, sum.rollDeg.mean, 0.03)
        assertEquals(1.0, sum.rollDeg.min, 1e-4)
        assertEquals(2.0, sum.rollDeg.max, 1e-4)
        assertTrue(sum.rollDeg.std > 0.45)
    }

    @Test
    fun movingRestartsSettlingAndIsCounted() {
        val s = TiltSession(settleUs = 1_000_000L, windowUs = 1_000_000L)
        var (summaries, t) = feed(s, 0L, 30) // settled and collecting
        assertEquals(TiltSession.Phase.COLLECTING, s.phase)
        // A push of 10 cm: back to settling, nothing reported.
        val r = feed(s, t, 1, x = 0.10)
        assertTrue(r.first.isEmpty())
        assertEquals(TiltSession.Phase.SETTLING, s.phase)
        assertEquals(1, s.totalInterruptions)
        t = r.second
        // Staying at the new spot completes a session there, with the interruption recorded.
        val r2 = feed(s, t, 50, x = 0.10)
        assertEquals(1, r2.first.size)
        assertEquals(1, r2.first[0].interruptions)
        assertEquals(0.10, r2.first[0].poseX, 1e-9)
        assertTrue(summaries.isEmpty())
    }

    @Test
    fun turningOnTheSpotCountsAsMovingButBalanceSwayDoesNot() {
        val s = TiltSession(settleUs = 500_000L, windowUs = 500_000L)
        val (_, t) = feed(s, 0L, 15)
        assertEquals(TiltSession.Phase.COLLECTING, s.phase)
        // A few millimetres of sway and Pose2D quantisation stay inside the tolerance.
        val sway = feed(s, t, 3, x = 0.0045, theta = 0.0193)
        assertEquals(0, s.totalInterruptions)
        // A 180 degree turn is a move.
        feed(s, sway.second, 1, theta = PI)
        assertEquals(1, s.totalInterruptions)
        assertEquals(TiltSession.Phase.SETTLING, s.phase)
    }

    @Test
    fun sessionsRepeatWithoutAMove() {
        val s = TiltSession(settleUs = 500_000L, windowUs = 1_000_000L)
        val (summaries, _) = feed(s, 0L, 200)
        assertTrue(summaries.size >= 5)
        assertEquals((1..summaries.size).toList(), summaries.map { it.index })
        assertEquals(summaries.size, s.completed)
    }

    @Test
    fun aClockStepBackRestartsWithoutAnInterruption() {
        val s = TiltSession(settleUs = 500_000L, windowUs = 1_000_000L)
        val (_, t) = feed(s, 5_000_000L, 15)
        assertEquals(TiltSession.Phase.COLLECTING, s.phase)
        assertNull(s.addSample(t - 3_000_000L, 0f, 0f, 0.0, 0.0, 0.0))
        assertEquals(TiltSession.Phase.SETTLING, s.phase)
        assertEquals(0, s.totalInterruptions)
    }

    @Test
    fun jsonIsOneLineWithContextAndNumbers() {
        val s = TiltSession(settleUs = 500_000L, windowUs = 500_000L)
        val sum = feed(s, 0L, 30, rollCounts = { -89 }).first.first()
        val json = sum.toJson(linkedMapOf("boot_id" to "ab\"c", "uptime_s" to 12.5, "flag" to true, "none" to null))
        assertNotNull(json)
        assertTrue(json.startsWith("{\"boot_id\":\"ab\\\"c\",\"uptime_s\":12.5,\"flag\":true,\"none\":null,"))
        assertTrue(json.contains("\"index\":1"))
        assertTrue(json.contains("\"roll_deg_mean\":0.890000"))
        assertTrue(json.endsWith("}"))
        assertTrue(!json.contains("\n"))
        assertTrue(sum.toLogLine().startsWith("tilt_session index=1 "))
    }
}
