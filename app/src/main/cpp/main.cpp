// NativeActivity entry point. Keep Android's lifecycle event pump alive before
// XR initialization and after any startup failure, until APP_CMD_DESTROY.
#include <android_native_app_glue.h>

#include <chrono>
#include <string>
#include <thread>

#include "Log.h"
#include "XrApp.h"

namespace {

using Clock = std::chrono::steady_clock;
constexpr auto kIdleSleep = std::chrono::milliseconds(5);
constexpr auto kHeartbeat = std::chrono::seconds(5);
constexpr auto kLifecycleTimeout = std::chrono::seconds(30);
constexpr auto kFirstFrameTimeout = std::chrono::seconds(30);

struct EngineState {
    XrApp xr;
    bool resumed = false;
    bool windowReady = false;
    bool initializationAttempted = false;
    bool initialized = false;
    bool closing = false;
};

void OnAppCommand(android_app* app, int32_t command) {
    auto* engine = static_cast<EngineState*>(app->userData);
    if (engine == nullptr) {
        return;
    }
    switch (command) {
        case APP_CMD_START:
            LOGI("Activity started");
            break;
        case APP_CMD_RESUME:
            engine->resumed = true;
            LOGI("Activity resumed");
            break;
        case APP_CMD_PAUSE:
            engine->resumed = false;
            LOGI("Activity paused");
            break;
        case APP_CMD_STOP:
            engine->resumed = false;
            LOGI("Activity stopped");
            break;
        case APP_CMD_INIT_WINDOW:
            engine->windowReady = (app->window != nullptr);
            LOGI("Native window ready: %s", engine->windowReady ? "yes" : "no");
            break;
        case APP_CMD_TERM_WINDOW:
            engine->windowReady = false;
            LOGI("Native window gone");
            break;
        case APP_CMD_GAINED_FOCUS:
            LOGI("Gained focus");
            break;
        case APP_CMD_LOST_FOCUS:
            LOGI("Lost focus");
            break;
        case APP_CMD_DESTROY:
            LOGI("Activity destroy requested");
            break;
        default:
            break;
    }
}

void DrainAndroidEvents(android_app* app) {
    while (app->destroyRequested == 0) {
        int events = 0;
        android_poll_source* source = nullptr;
        const int ident =
            ALooper_pollOnce(0, nullptr, &events, reinterpret_cast<void**>(&source));
        if (ident == ALOOPER_POLL_TIMEOUT || ident == ALOOPER_POLL_ERROR) {
            return;
        }
        if (source != nullptr) {
            source->process(app, source);
        }
        // A wake or callback can be followed by more lifecycle commands.
    }
}

void RequestClose(android_app* app, EngineState& engine, const char* reason) {
    if (engine.closing) {
        return;
    }
    engine.closing = true;
    LOGW("Closing VR activity: %s", reason);
    if (app->activity != nullptr) {
        ANativeActivity_finish(app->activity);
    }
    // ANativeActivity_finish is asynchronous. Returning from android_main here
    // would strand Android's onStart/onPause/onStop condition-variable waits.
}

}  // namespace

void android_main(android_app* app) {
    EngineState engine;
    app->userData = &engine;
    app->onAppCmd = OnAppCommand;

    // MainActivity.getFilesDir() reads exactly the same internal log path.
    // No dependency on scoped external-storage access.
    if (app->activity != nullptr && app->activity->internalDataPath != nullptr) {
        const std::string logPath =
            std::string(app->activity->internalDataPath) + "/neon.log";
        DebugLogSetFilePath(logPath.c_str());
    }

    LOGI("Neon Room 0.14.1: android_main entered; waiting for Android lifecycle");
    const auto launchTime = Clock::now();
    auto xrStartTime = launchTime;
    auto lastHeartbeat = launchTime;

    while (app->destroyRequested == 0) {
        DrainAndroidEvents(app);
        if (app->destroyRequested != 0) {
            break;
        }

        // Allow the NDK glue to acknowledge onStart/onResume and window
        // creation before the first potentially blocking XR operation.
        if (!engine.closing && !engine.initializationAttempted &&
            engine.resumed && engine.windowReady && app->window != nullptr) {
            engine.initializationAttempted = true;
            LOGI("Android lifecycle ready; initializing OpenXR");
            engine.initialized = engine.xr.initialize(app);
            xrStartTime = Clock::now();
            lastHeartbeat = xrStartTime;
            if (!engine.initialized) {
                LOGE("OpenXR initialization failed; returning to launcher");
                RequestClose(app, engine, "OpenXR initialization failed");
            }
        }

        if (engine.closing) {
            std::this_thread::sleep_for(kIdleSleep);
            continue;  // Pump lifecycle commands until the real APP_CMD_DESTROY.
        }

        bool ranFrame = false;
        if (engine.initialized) {
            engine.xr.pollEvents();
            if (engine.xr.exitRequested()) {
                RequestClose(app, engine, "OpenXR requested exit");
                continue;
            }
            // The frame loop starts immediately after xrBeginSession. Actual
            // drawing is controlled by XrFrameState::shouldRender.
            if (engine.xr.shouldRunFrameLoop()) {
                engine.xr.renderFrame();
                ranFrame = true;
            }
        }

        const auto now = Clock::now();
        if (!engine.initializationAttempted && now - launchTime > kLifecycleTimeout) {
            LOGE("Timed out waiting for activity resume/native window");
            RequestClose(app, engine, "Android lifecycle timeout");
        } else if (engine.initialized && !engine.xr.hasSubmittedFrame() &&
                   now - xrStartTime > kFirstFrameTimeout) {
            LOGE("No submitted XR frame after 30 seconds (state: %s)", engine.xr.status());
            RequestClose(app, engine, "XR first frame timeout");
        }

        if (now - lastHeartbeat > kHeartbeat) {
            lastHeartbeat = now;
            if (!engine.initializationAttempted) {
                LOGI("Waiting for lifecycle: resumed=%d windowReady=%d",
                     static_cast<int>(engine.resumed), static_cast<int>(engine.windowReady));
            } else if (engine.initialized && !engine.xr.hasSubmittedFrame()) {
                LOGI("Waiting for first XR frame: state=%s", engine.xr.status());
            }
        }

        if (!ranFrame) {
            std::this_thread::sleep_for(kIdleSleep);
        }
    }

    // Only the Android glue owns destroyRequested. It has now received the
    // actual destroy command. Destroy partially initialized XR resources too.
    LOGI("Android destroy received; shutting down XR");
    if (engine.initializationAttempted) {
        engine.xr.shutdown();
    }
    LOGI("Native activity finished");
    app->onAppCmd = nullptr;
    app->userData = nullptr;
}

