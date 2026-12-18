package com.autom8ed.lr2

import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.util.Log
import com.segway.robot.sdk.base.action.RobotAction

/**
 * Shows the bridge again when the Loomo switches to robot mode (the Segway system broadcasts
 * RobotAction.TransformEvent.ROBOT_MODE, declared in the manifest as TO_ROBOT).
 *
 * MainActivity is singleTask, so this resumes the running instance rather than starting a
 * second one. A receiver has no activity of its own, so the intent needs FLAG_ACTIVITY_NEW_TASK.
 * The intent may be null and startActivity may throw; neither must crash the app.
 */
class IntentReceiver : BroadcastReceiver() {
    override fun onReceive(context: Context, intent: Intent?) {
        val action = intent?.action ?: return
        if (action != RobotAction.TransformEvent.ROBOT_MODE) return

        val show = Intent(context, MainActivity::class.java).setFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
        runCatching { context.startActivity(show) }
            .onFailure { Log.e("IntentReceiver", "Could not show MainActivity after $action", it) }
    }
}
