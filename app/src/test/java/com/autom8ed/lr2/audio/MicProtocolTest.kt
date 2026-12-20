package com.autom8ed.lr2.audio

import com.autom8ed.lr2.mic.IMicArray
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class MicProtocolTest {

    @Test
    fun theBridgeSpeaksTheSharedVersion() {
        assertEquals(IMicArray.PROTOCOL_VERSION, MicProtocol.BRIDGE)
        assertTrue(MicProtocol.BRIDGE >= 1)
    }

    @Test
    fun sameVersionIsCompatible() {
        val h = MicProtocol.check(1, bridge = 1)
        assertTrue(h.compatible)
        assertEquals(1, h.helperProtocol)
        assertNull(h.unknownWhy)
    }

    @Test
    fun newerOrOlderHelperIsAMismatch() {
        for (v in listOf(2, 7)) {
            val h = MicProtocol.check(v, bridge = 1)
            assertFalse(h.compatible)
            assertEquals("Mic helper protocol $v, the bridge needs 1", h.describe())
        }
        val older = MicProtocol.check(1, bridge = 2)
        assertFalse(older.compatible)
        assertEquals("Mic helper protocol 1, the bridge needs 2", older.describe())
    }

    @Test
    fun zeroOrLessMeansTheHelperHasNoProtocolVersion() {
        for (v in listOf(0, -1)) {
            val h = MicProtocol.check(v, bridge = 1)
            assertFalse(h.compatible)
            assertNull(h.helperProtocol)
            assertEquals("Mic helper protocol unknown (no protocolVersion), the bridge needs 1", h.describe())
        }
    }

    @Test
    fun aFailedCallIsAMismatchOfUnknownVersion() {
        val h = MicProtocol.failed(SecurityException("uid 10050 may not use the mic array"), bridge = 1)
        assertFalse(h.compatible)
        assertNull(h.helperProtocol)
        assertEquals(
            "Mic helper protocol unknown (protocolVersion failed: SecurityException: uid 10050 may not use the mic array), " +
                "the bridge needs 1",
            h.describe()
        )
        assertEquals(
            "Mic helper protocol unknown (protocolVersion failed: IllegalStateException), the bridge needs 1",
            MicProtocol.failed(IllegalStateException(), bridge = 1).describe()
        )
    }
}
