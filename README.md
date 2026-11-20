# Clockwork Chain Reaction (Android C++ NDK + Three.js)

An Android port of **Clockwork Chain Reaction** that keeps the Three.js 3D visual design while shifting the 14-step deterministic physics, timeline, camera tracking, confetti simulation, and audio event scheduling into a native **C++17 (Android NDK)** engine.

## Architecture
- **C++17 Native Engine (`app/src/main/cpp/engine.cpp`)**: Runs all analytic trajectories (`flight`, `roll`, `bounceSim`), catapult/pulley/domino/gear/curtain/trophy kinematics, 170-piece confetti physics, bulb sequencing, and camera shot targets.
- **JNI Bridge (`app/src/main/cpp/jni_bridge.cpp`)**: Packs the frame state into a fixed-size IEEE-754 float buffer (~4.7 KB) with zero per-frame heap allocations.
- **Android Host (`app/src/main/java/com/clockwork/chainreaction/MainActivity.kt`)**: Hosts the Three.js scene in a hardware-accelerated `WebView` via `WebViewAssetLoader` and bridges the C++ engine frames over `@JavascriptInterface`.
- **Three.js Renderer (`app/src/main/assets/index.html`)**: Preserves the original 3D scene, lighting, procedural textures, Web Audio synthesizer, and HUD controls, driven by the C++ engine state.

## Building
Push to `main` or `master` (or trigger **Build Android APK** manually in the **Actions** tab) to build the debug APK (`app-debug.apk`) via GitHub Actions.
