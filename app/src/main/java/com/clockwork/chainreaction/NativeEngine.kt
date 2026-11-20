package com.clockwork.chainreaction

object NativeEngine {
    init {
        System.loadLibrary("clockwork_engine")
    }

    external fun nativeStep(dt: Double, playing: Boolean, speed: Double): ByteArray
    external fun nativeSeek(t: Double): ByteArray
    external fun nativeGetMetaJson(): String
}
