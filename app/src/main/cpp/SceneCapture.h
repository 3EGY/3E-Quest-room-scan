#pragma once

#include <openxr/openxr.h>

// The system, not the app, shows the scan UI and saves the Scene Model.
class SceneCapture {
public:
    enum class Completion { Ignored, Success, Failed };

    bool initialize(XrInstance instance, XrSession session, bool extensionSupported);
    bool request();
    Completion handleComplete(const XrEventDataSceneCaptureCompleteFB& event);

    // Manual reload can recover if a runtime returns to the app without
    // delivering a completion event. It does not cancel a system-level scan.
    void abandonPending();
    void shutdown();
    bool available() const { return requestCapture_ != nullptr; }
    bool pending() const { return pending_; }

private:
    PFN_xrRequestSceneCaptureFB requestCapture_ = nullptr;
    XrSession session_ = XR_NULL_HANDLE;
    XrAsyncRequestIdFB requestId_ = 0;
    bool pending_ = false;
};
