package com.autom8ed.lr2.mic;

/**
 * Receives the Loomo's raw microphone-array stream from the mic-array helper.
 *
 * oneway: the helper never waits for the client. Calls to one listener arrive in order, one at
 * a time.
 */
oneway interface IMicArrayListener {
    /**
     * One buffer from the voice service, as it came: [length] bytes of [data], little-endian
     * 32-bit words, 6 words per frame at 16 kHz (see the bridge app's MicArrayDecoder).
     * [elapsedRealtimeNanos] is SystemClock.elapsedRealtimeNanos() when the helper received it.
     * [sequence] counts buffers from 0 since the helper started, so a gap means lost buffers.
     */
    void onRawFrames(in byte[] data, int length, long elapsedRealtimeNanos, long sequence);
}
