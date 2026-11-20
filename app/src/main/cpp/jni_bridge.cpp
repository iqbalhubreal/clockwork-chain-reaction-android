#include <jni.h>
#include <array>
#include <sstream>
#include "engine.hpp"

namespace {
clockwork::ChainReactionEngine gEngine;
std::array<float, clockwork::kFrameFloatCount> gBuffer{};
}  // namespace

extern "C" {

JNIEXPORT jbyteArray JNICALL
Java_com_clockwork_chainreaction_NativeEngine_nativeStep(
        JNIEnv* env, jobject /*thiz*/, jdouble dt, jboolean playing, jdouble speed) {
    gEngine.step(dt, playing == JNI_TRUE, speed, gBuffer.data());
    const jsize byteSize = static_cast<jsize>(gBuffer.size() * sizeof(float));
    jbyteArray arr = env->NewByteArray(byteSize);
    env->SetByteArrayRegion(arr, 0, byteSize, reinterpret_cast<const jbyte*>(gBuffer.data()));
    return arr;
}

JNIEXPORT jbyteArray JNICALL
Java_com_clockwork_chainreaction_NativeEngine_nativeSeek(
        JNIEnv* env, jobject /*thiz*/, jdouble t) {
    gEngine.seek(t, gBuffer.data());
    const jsize byteSize = static_cast<jsize>(gBuffer.size() * sizeof(float));
    jbyteArray arr = env->NewByteArray(byteSize);
    env->SetByteArrayRegion(arr, 0, byteSize, reinterpret_cast<const jbyte*>(gBuffer.data()));
    return arr;
}

JNIEXPORT jstring JNICALL
Java_com_clockwork_chainreaction_NativeEngine_nativeGetMetaJson(
        JNIEnv* env, jobject /*thiz*/) {
    std::ostringstream ss;
    ss << "{\"tEnd\":" << gEngine.duration() << ",\"stages\":[";
    const int n = gEngine.stageCount();
    for (int i = 0; i < n; ++i) {
        if (i > 0) ss << ",";
        ss << "[" << gEngine.stageTime(i) << ",\"" << gEngine.stageName(i) << "\"]";
    }
    ss << "]}";
    return env->NewStringUTF(ss.str().c_str());
}

}  // extern "C"
