package com.autom8ed.lr2.mic

import android.app.Service
import android.content.ComponentName
import android.content.Intent
import android.content.ServiceConnection
import android.os.Binder
import android.os.Handler
import android.os.HandlerThread
import android.os.IBinder
import android.os.Process
import android.os.RemoteCallbackList
import android.os.RemoteException
import android.os.SystemClock
import android.util.Log
import com.segway.robot.sdk.voice.IRecognizer
import com.segway.robot.sdk.voice.audiodata.IRawDataListener
import java.util.concurrent.atomic.AtomicLong

/**
 * Records the Loomo's raw microphone array for the bridge app.
 *
 * Segway's voice service lets only the system user call IRecognizer.startMicArrayRecording, so
 * this helper runs as the system user (manifest) and passes the raw buffers on, undecoded, to
 * the listeners the bridge app registers ([IMicArray]). It binds the voice service directly by
 * its component, as the speech SDK's RecognizerManager does, but without the SDK's foreground
 * bind controller, so it works from a service.
 *
 * Recording runs while at least one listener is registered. All state changes run on one
 * thread ([handler]). When the voice service dies the helper binds it again after [REBIND_MS]
 * and restarts the recording; when the recording stalls for [STALL_NS] it is restarted.
 */
class MicArrayService : Service() {

    private lateinit var thread: HandlerThread
    private lateinit var handler: Handler

    private val listeners = object : RemoteCallbackList<IMicArrayListener>() {
        override fun onCallbackDied(callback: IMicArrayListener) {
            Log.i(TAG, "a client died")
            handler.post { update() }
        }
    }

    // Handler thread only.
    private var recognizer: IRecognizer? = null
    private var recognizerBinder: IBinder? = null
    private var bound = false
    private var recording = false
    private var running = false

    @Volatile private var state = "starting"
    @Volatile private var lastDataNs = 0L
    private val sequence = AtomicLong()
    private val deliveryFailures = AtomicLong()
    private val restarts = AtomicLong()

    private val voiceIntent: Intent
        get() = Intent().setComponent(ComponentName(VOICE_PACKAGE, VOICE_CLASS))

    private val connection = object : ServiceConnection {
        override fun onServiceConnected(name: ComponentName, service: IBinder) {
            handler.post { onVoiceConnected(service) }
        }

        override fun onServiceDisconnected(name: ComponentName) {
            handler.post { onVoiceLost("disconnected") }
        }
    }

    private val death = IBinder.DeathRecipient { handler.post { onVoiceLost("died") } }

    private val rawListener = object : IRawDataListener.Stub() {
        override fun onRawData(data: ByteArray?, length: Int) {
            if (data == null) return
            val now = SystemClock.elapsedRealtimeNanos()
            lastDataNs = now
            val seq = sequence.getAndIncrement()
            val n = length.coerceIn(0, data.size)
            // beginBroadcast may not be nested: one broadcast at a time.
            synchronized(listeners) {
                val count = listeners.beginBroadcast()
                try {
                    for (i in 0 until count) {
                        try {
                            listeners.getBroadcastItem(i).onRawFrames(data, n, now, seq)
                        } catch (e: RemoteException) {
                            if (deliveryFailures.getAndIncrement() == 0L) Log.w(TAG, "delivery failed", e)
                        }
                    }
                } finally {
                    listeners.finishBroadcast()
                }
            }
        }
    }

    private val binder = object : IMicArray.Stub() {
        // Open to any caller: it reveals nothing, and a client must be able to ask before anything else.
        override fun protocolVersion(): Int = IMicArray.PROTOCOL_VERSION

        override fun register(listener: IMicArrayListener?) {
            checkCaller()
            if (listener == null) return
            listeners.register(listener)
            Log.i(TAG, "client registered (uid ${Binder.getCallingUid()})")
            handler.post { update() }
        }

        override fun unregister(listener: IMicArrayListener?) {
            checkCaller()
            if (listener == null) return
            listeners.unregister(listener)
            Log.i(TAG, "client unregistered")
            handler.post { update() }
        }

        override fun status(): String {
            checkCaller()
            return "$state; buffers ${sequence.get()}, restarts ${restarts.get()}, " +
                "delivery failures ${deliveryFailures.get()}"
        }
    }

    override fun onCreate() {
        super.onCreate()
        thread = HandlerThread("mic-array").apply { start() }
        handler = Handler(thread.looper)
        running = true
        Log.i(TAG, "mic-array helper started as uid ${Process.myUid()}")
        handler.post { bindVoice() }
        handler.postDelayed(object : Runnable {
            override fun run() {
                if (!running) return
                check()
                handler.postDelayed(this, CHECK_MS)
            }
        }, CHECK_MS)
    }

    override fun onBind(intent: Intent?): IBinder = binder

    override fun onDestroy() {
        Log.i(TAG, "mic-array helper stopping")
        val done = Object()
        handler.post {
            running = false
            stopRecording()
            unbindVoice()
            synchronized(done) { done.notifyAll() }
        }
        synchronized(done) {
            try {
                done.wait(STOP_WAIT_MS)
            } catch (e: InterruptedException) {
                // Leaving anyway.
            }
        }
        listeners.kill()
        thread.quitSafely()
        super.onDestroy()
    }

    /** Only the bridge app (and the system user itself) may use the array. */
    private fun checkCaller() {
        val uid = Binder.getCallingUid()
        if (uid == Process.myUid()) return
        val packages = packageManager.getPackagesForUid(uid) ?: emptyArray()
        if (CLIENT_PACKAGE !in packages) {
            Log.w(TAG, "refused uid $uid (${packages.joinToString()})")
            throw SecurityException("uid $uid (${packages.joinToString()}) may not use the mic array")
        }
    }

    // ---- Handler thread only below. ----

    private fun bindVoice() {
        if (!running || bound) return
        try {
            // As RecognizerManager: start it, so it outlives our binding, then bind.
            startService(voiceIntent)
            bound = bindService(voiceIntent, connection, BIND_AUTO_CREATE)
        } catch (e: Exception) {
            Log.e(TAG, "binding the voice service failed", e)
            bound = false
        }
        if (bound) {
            state = "binding the voice service"
        } else {
            state = "voice service $VOICE_PACKAGE not found or refused the binding"
            Log.e(TAG, "$state; retrying in $REBIND_MS ms")
        }
    }

    private fun unbindVoice() {
        recognizerBinder?.let {
            try {
                it.unlinkToDeath(death, 0)
            } catch (e: Exception) {
                // Already dead.
            }
        }
        recognizer?.let {
            try {
                it.unregisterWatcher(packageName)
            } catch (e: Exception) {
                // Dead or refused; nothing to undo.
            }
        }
        recognizer = null
        recognizerBinder = null
        recording = false
        if (bound) {
            try {
                unbindService(connection)
            } catch (e: Exception) {
                Log.w(TAG, "unbinding the voice service failed", e)
            }
        }
        bound = false
    }

    private fun onVoiceConnected(service: IBinder) {
        if (!running) return
        val r = IRecognizer.Stub.asInterface(service)
        try {
            service.linkToDeath(death, 0)
            // As RecognizerManager: lets the voice service clean up after us if we die.
            r.registerWatcher(Binder(), packageName)
        } catch (e: RemoteException) {
            onVoiceLost("failed while connecting: $e")
            return
        }
        recognizer = r
        recognizerBinder = service
        recording = false
        state = "voice service bound"
        Log.i(TAG, "bound to the voice service")
        update()
    }

    private fun onVoiceLost(how: String) {
        if (recognizer == null && !bound) return
        Log.w(TAG, "voice service $how; binding it again in $REBIND_MS ms")
        unbindVoice()
        state = "voice service $how, rebinding"
        handler.postDelayed({ bindVoice() }, REBIND_MS)
    }

    /** Starts or stops the recording to match the clients. */
    private fun update() {
        if (!running) return
        val wanted = listeners.registeredCallbackCount > 0
        if (wanted && !recording) startRecording()
        if (!wanted && recording) stopRecording()
    }

    private fun startRecording() {
        val r = recognizer ?: return
        try {
            lastDataNs = SystemClock.elapsedRealtimeNanos()
            try {
                r.startMicArrayRecording(rawListener)
            } catch (e: IllegalStateException) {
                // "There is a recording process at work!": the voice service still holds a
                // recording whose listener died with an earlier helper process (killed, crashed,
                // or uninstalled and reinstalled; measured 2026-12-18). Stop it, then start ours.
                Log.w(TAG, "a stale array recording is running ($e); stopping it and starting again")
                r.stopMicArrayRecording()
                r.startMicArrayRecording(rawListener)
            }
            recording = true
            state = "recording"
            Log.i(TAG, "array recording started")
        } catch (e: Exception) {
            // A SecurityException here means we are not running as the system user.
            state = "startMicArrayRecording failed: $e"
            Log.e(TAG, state)
        }
    }

    private fun stopRecording() {
        if (!recording) return
        recording = false
        try {
            recognizer?.stopMicArrayRecording()
        } catch (e: Exception) {
            Log.w(TAG, "stopMicArrayRecording failed", e)
        }
        state = if (recognizer != null) "voice service bound, idle" else state
        Log.i(TAG, "array recording stopped")
    }

    /** Every [CHECK_MS]: rebind, retry a failed start, restart a stalled recording. */
    private fun check() {
        if (!bound) {
            bindVoice()
            return
        }
        if (recording && SystemClock.elapsedRealtimeNanos() - lastDataNs > STALL_NS) {
            restarts.incrementAndGet()
            Log.w(TAG, "no array data for ${STALL_NS / 1_000_000} ms; restarting the recording")
            stopRecording()
        }
        update()
    }

    companion object {
        const val TAG = "MicArray"
        const val CLIENT_PACKAGE = "com.autom8ed.lr2"
        // From the speech SDK's RecognizerManager.
        const val VOICE_PACKAGE = "com.segway.robot.coreservice.voiceservice"
        const val VOICE_CLASS = "com.segway.robot.coreservice.voiceservice.RecognitionService"
        const val CHECK_MS = 2000L
        const val REBIND_MS = 2000L
        const val STALL_NS = 3_000_000_000L
        const val STOP_WAIT_MS = 1000L
    }
}
