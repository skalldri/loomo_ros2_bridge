package com.autom8ed.lr2.audio

import com.autom8ed.lr2.mic.IMicArray

/**
 * The protocol check between the bridge and the mic-array helper, as plain values. The bridge
 * calls IMicArray.protocolVersion() right after binding and registers only when the helper
 * speaks [BRIDGE]. The apps' own versions do not matter: the helper is updated only when it
 * changes (see IMicArray.aidl for the rules).
 */
object MicProtocol {
    /** The protocol this bridge speaks, from the AIDL both modules share. */
    const val BRIDGE: Int = IMicArray.PROTOCOL_VERSION

    /** How long to wait before asking a mismatched helper again, unless its package changes. */
    const val MISMATCH_RETRY_MS = 30_000L

    /** The outcome of one check. */
    data class Handshake(
        /** The helper's protocol; null when unknown. */
        val helperProtocol: Int?,
        /** Why [helperProtocol] is unknown, for example "no protocolVersion". */
        val unknownWhy: String?,
        val bridgeProtocol: Int,
    ) {
        val compatible: Boolean get() = helperProtocol == bridgeProtocol

        /** "Mic helper protocol 2, the bridge needs 1", or "... protocol unknown (why), ...". */
        fun describe(): String {
            val helper = helperProtocol?.toString() ?: "unknown ($unknownWhy)"
            return if (compatible) {
                "Mic helper protocol $helper, as the bridge needs"
            } else {
                "Mic helper protocol $helper, the bridge needs $bridgeProtocol"
            }
        }
    }

    /**
     * Judges the helper's reply to protocolVersion(). Versions start at 1: a helper without the
     * method answers the unknown transaction with an empty reply, which reads as 0.
     */
    fun check(reply: Int, bridge: Int = BRIDGE): Handshake =
        if (reply <= 0) Handshake(null, "no protocolVersion", bridge) else Handshake(reply, null, bridge)

    /** The call itself failed (refused, or the method misbehaved): a mismatch of unknown version. */
    fun failed(e: Throwable, bridge: Int = BRIDGE): Handshake =
        Handshake(null, "protocolVersion failed: ${e.javaClass.simpleName}" + (e.message?.let { ": $it" } ?: ""), bridge)
}
