package com.autom8ed.lr2.audio

import android.content.Context
import android.util.Log
import com.autom8ed.lr2.LoomoStatus
import com.autom8ed.lr2.RosNode
import com.autom8ed.lr2.vision.reliableKeepLast
import com.segway.robot.sdk.base.bind.ServiceBinder
import com.segway.robot.sdk.voice.Speaker
import com.segway.robot.sdk.voice.tts.TtsListener
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicLong

/**
 * The robot's own text to speech: Segway's Speaker (speech SDK) says what arrives on [TOPIC_SAY]
 * (std_msgs/String). An empty string stops the current speech. The SDK's speech goes through
 * Android's mixer, so it plays over the speaker stream.
 *
 * The topic is an input of the app: it makes the robot emit sound, and only the user or a node
 * acting for the user publishes it. The SDK calls are binder calls to Segway's speech service, so
 * they run on their own thread, not on the ROS executor.
 */
class SdkTts(ctx: Context, node: RosNode) {
    private val mSpeaker: Speaker = Speaker.getInstance()
    @Volatile private var mBound = false
    @Volatile private var mRunning = true
    @Volatile private var mLastError: String? = null

    private val mSaid = AtomicLong()
    private val mErrors = AtomicLong()
    private val mErrorWindow = WindowCounter(AudioStatus.WINDOW_S * 1_000_000_000L)

    private val mExecutor = Executors.newSingleThreadExecutor { r ->
        Thread(r, "tts").apply { isDaemon = true }
    }

    private val mListener = object : TtsListener {
        override fun onSpeechStarted(word: String?) {
            Log.d(TAG, "speech started: \"$word\"")
        }

        override fun onSpeechFinished(word: String?) {
            Log.d(TAG, "speech finished: \"$word\"")
        }

        override fun onSpeechError(word: String?, reason: String?) {
            error("speech error for \"$word\": $reason")
        }
    }

    init {
        val bindListener = object : ServiceBinder.BindStateListener {
            override fun onBind() {
                mBound = true
                Log.i(TAG, "bound to Segway's speech service")
            }

            override fun onUnbind(reason: String?) {
                mBound = false
                Log.w(TAG, "unbound from Segway's speech service: $reason")
            }
        }
        if (!mSpeaker.bindService(ctx, bindListener)) {
            Log.e(TAG, "Speaker.bindService refused (the app is not in the foreground?)")
        }
        node.node.createSubscription(
            std_msgs.msg.String::class.java, TOPIC_SAY,
            { msg: std_msgs.msg.String -> onSay(msg.data ?: "") },
            reliableKeepLast(SAY_HISTORY)
        )
    }

    private fun onSay(text: String) {
        if (!mRunning) return
        if (text.isEmpty()) {
            // Not queued behind a speak() that may still be running: Speaker.speak is
            // synchronized and the SDK does not say whether it returns before the speech ends.
            // stopSpeak is not synchronized.
            stopSpeaking()
            return
        }
        mExecutor.execute {
            if (!mBound) {
                error("not bound to the speech service; dropped \"${text.take(LOG_TEXT_CHARS)}\"")
                return@execute
            }
            try {
                Log.i(TAG, "say \"${text.take(LOG_TEXT_CHARS)}\"")
                mSpeaker.speak(text, mListener)
                mSaid.incrementAndGet()
            } catch (e: Exception) {
                error("speak failed: $e")
            }
        }
    }

    private fun stopSpeaking() {
        if (!mBound) {
            error("not bound to the speech service; cannot stop speaking")
            return
        }
        try {
            Log.i(TAG, "stop speaking (empty string)")
            mSpeaker.stopSpeak()
        } catch (e: Exception) {
            error("stopSpeak failed: $e")
        }
    }

    private fun error(what: String) {
        mErrors.incrementAndGet()
        mLastError = what
        Log.e(TAG, what)
    }

    fun stop() {
        mRunning = false
        mExecutor.shutdownNow()
        try {
            mSpeaker.unbindService()
        } catch (t: Throwable) {
            Log.w(TAG, "Speaker.unbindService failed", t)
        }
    }

    /** The TTS status for /diagnostics. Call from one thread (the diagnostics tick). */
    fun statuses(): List<LoomoStatus.Status> = listOf(
        AudioStatus.tts(
            AudioStatus.TtsHealth(
                bound = mBound,
                said = mSaid.get(),
                errors = mErrorWindow.update(System.nanoTime(), mErrors.get()),
                lastError = mLastError,
            )
        )
    )

    companion object {
        private const val TAG = "Audio"
        const val TOPIC_SAY = "/loomo/speaker/say"
        private const val SAY_HISTORY = 10
        private const val LOG_TEXT_CHARS = 80
    }
}
