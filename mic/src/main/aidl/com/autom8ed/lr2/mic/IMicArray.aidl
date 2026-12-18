package com.autom8ed.lr2.mic;

import com.autom8ed.lr2.mic.IMicArrayListener;

/**
 * The mic-array helper (package com.autom8ed.lr2.mic, MicArrayService). It records the array
 * while at least one listener is registered. Only the bridge app (com.autom8ed.lr2) may call it.
 */
interface IMicArray {
    /** Adds [listener]; recording starts with the first one. Registering twice is harmless. */
    void register(IMicArrayListener listener);

    /** Removes [listener]; recording stops with the last one. A client that dies is removed. */
    void unregister(IMicArrayListener listener);

    /** The helper's state in a few words, for the client's diagnostics. */
    String status();
}
