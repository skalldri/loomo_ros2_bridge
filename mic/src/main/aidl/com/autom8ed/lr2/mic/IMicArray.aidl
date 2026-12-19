package com.autom8ed.lr2.mic;

import com.autom8ed.lr2.mic.IMicArrayListener;

/**
 * The mic-array helper (package com.autom8ed.lr2.mic, MicArrayService). It records the array
 * while at least one listener is registered. Only the bridge app (com.autom8ed.lr2) may register.
 *
 * Versioning. The helper and the bridge app are separate APKs, updated separately, so the
 * interface carries a protocol version rather than relying on the apps' own versions:
 *  - The client calls protocolVersion() first and uses the helper only when it returns the
 *    client's own PROTOCOL_VERSION.
 *  - protocolVersion() is the FIRST method and must stay first: AIDL numbers transactions by
 *    method order, so it keeps transaction code 1 (FIRST_CALL_TRANSACTION) in every version and
 *    any client can ask any helper. Never reorder, remove or change the signature of a method.
 *  - Bump PROTOCOL_VERSION only for an incompatible change: a method's meaning or signature, or
 *    the data format of IMicArrayListener.onRawFrames. Both apps then need the new version.
 *  - New methods go at the END of the interface; adding one is compatible and needs no bump.
 *  - Versions start at 1. A reply of 0 means the helper does not know protocolVersion() (an
 *    unknown transaction returns an empty reply, which reads as 0).
 */
interface IMicArray {
    /** The protocol version this helper speaks. Keep this method first (see above). */
    int protocolVersion();

    /** The protocol version these sources define; shared by the helper and the bridge app. */
    const int PROTOCOL_VERSION = 1;

    /** Adds [listener]; recording starts with the first one. Registering twice is harmless. */
    void register(IMicArrayListener listener);

    /** Removes [listener]; recording stops with the last one. A client that dies is removed. */
    void unregister(IMicArrayListener listener);

    /** The helper's state in a few words, for the client's diagnostics. */
    String status();

    // New methods go here, at the end.
}
