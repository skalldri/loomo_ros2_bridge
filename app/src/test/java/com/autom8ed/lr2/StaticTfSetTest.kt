package com.autom8ed.lr2

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class StaticTfSetTest {
    private val ir = doubleArrayOf(0.1, 0.025, 0.405, 0.0, 0.0, 0.087, 0.996)

    @Test
    fun aNewMountChangesTheSetAndARepeatDoesNot() {
        val s = StaticTfSet()
        assertTrue(s.put("base_link", "loomo_ir_left", ir))
        assertFalse(s.put("base_link", "loomo_ir_left", ir.copyOf()))
        assertEquals(1, s.size)
        assertEquals(0L, s.changes)
        assertTrue(s.contains("loomo_ir_left"))
        assertFalse(s.contains("loomo_ir_right"))
    }

    @Test
    fun theNegatedQuaternionIsTheSameMount() {
        val s = StaticTfSet()
        s.put("base_link", "loomo_ir_left", ir)
        val negated = doubleArrayOf(0.1, 0.025, 0.405, -0.0, -0.0, -0.087, -0.996)
        assertFalse(s.put("base_link", "loomo_ir_left", negated))
    }

    @Test
    fun aMovedMountOrANewParentIsAChange() {
        val s = StaticTfSet()
        s.put("base_link", "loomo_ir_left", ir)
        val moved = ir.copyOf().also { it[0] += 1e-3 }
        assertTrue(s.put("base_link", "loomo_ir_left", moved))
        assertEquals(1L, s.changes)
        assertTrue(s.put("other_link", "loomo_ir_left", moved))
        assertEquals(2L, s.changes)
        // Below the tolerance: no change.
        val jitter = moved.copyOf().also { it[6] += 1e-9 }
        assertFalse(s.put("other_link", "loomo_ir_left", jitter))
        assertEquals(1, s.size)
    }

    @Test
    fun theStoredValuesAreACopy() {
        val s = StaticTfSet()
        val v = ir.copyOf()
        s.put("base_link", "loomo_ir_left", v)
        v[0] = 5.0 // the caller reuses its array
        assertFalse(s.put("base_link", "loomo_ir_left", ir))
    }
}
