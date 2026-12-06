package com.autom8ed.lr2

import kotlin.math.abs

/**
 * The robot's fixed mounts for /tf_static, keyed by child frame, with tf2's static broadcaster
 * semantics: every publish carries the whole set, so a keep-last-1, transient-local writer hands a
 * late joiner every mount at once.
 *
 * [put] says whether the set changed (a new child frame, a new parent, or a value that moved by
 * more than [tolerance]), so the caller publishes only then. Some mounts come from SDK lookups
 * that are repeated every frame; a lookup that moves after the first one is counted in [changes]
 * (and republished), which would mean the mount is not fixed after all.
 *
 * Values are tx, ty, tz, qx, qy, qz, qw; q and -q are the same rotation.
 */
class StaticTfSet(private val tolerance: Double = 1e-6) {
    private class Mount(val parent: String, val values: DoubleArray)

    private val mounts = LinkedHashMap<String, Mount>()

    /** Updates of a child frame that was already in the set, since start. */
    var changes = 0L
        private set

    val size: Int get() = mounts.size

    /** Adds or replaces [child]'s mount. True if the set changed. */
    fun put(parent: String, child: String, values: DoubleArray): Boolean {
        require(values.size == 7) { "values must be tx, ty, tz, qx, qy, qz, qw" }
        val old = mounts[child]
        if (old != null && old.parent == parent && same(old.values, values)) return false
        if (old != null) changes++
        mounts[child] = Mount(parent, values.copyOf())
        return true
    }

    fun contains(child: String): Boolean = mounts.containsKey(child)

    private fun same(a: DoubleArray, b: DoubleArray): Boolean {
        for (i in 0 until 3) if (abs(a[i] - b[i]) > tolerance) return false
        var plus = true
        var minus = true
        for (i in 3 until 7) {
            if (abs(a[i] - b[i]) > tolerance) plus = false
            if (abs(a[i] + b[i]) > tolerance) minus = false
        }
        return plus || minus
    }
}
