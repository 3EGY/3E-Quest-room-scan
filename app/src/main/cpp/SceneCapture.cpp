#include "SceneCapture.h"

#include "Log.h"

bool SceneCapture::initialize(XrInstance instance, XrSession session, bool extensionSupported) {
    session_ = session;
    if (!extensionSupported) {
        LOGW("Scene capture extension unavailable. Use system Space Setup, then Y to reload.");
        return false;
    }
    const XrResult result = xrGetInstanceProcAddr(instance, "xrRequestSceneCaptureFB",
        reinterpret_cast<PFN_xrVoidFunction*>(&requestCapture_));
    if (XR_FAILED(result) || !requestCapture_) {
        LOGW("xrRequestSceneCaptureFB unavailable: %d", (int)result);
        requestCapture_ = nullptr;
        return false;
    }
    LOGI("Scene capture ready: B = system scan, Y = reload saved room");
    return true;
}

bool SceneCapture::request() {
    if (!requestCapture_ || session_ == XR_NULL_HANDLE) {
        LOGW("Cannot launch scan: use system Space Setup, then press Y");
        return false;
    }
    if (pending_) {
        LOGW("Scene capture is already pending; complete the system flow, or press Y after returning");
        return false;
    }
    // A default request invokes Meta's full system-managed capture flow.
    XrSceneCaptureRequestInfoFB info{XR_TYPE_SCENE_CAPTURE_REQUEST_INFO_FB};
    info.requestByteCount = 0;
    info.request = nullptr;
    requestId_ = 0;
    const XrResult result = requestCapture_(session_, &info, &requestId_);
    LOGI("Scene capture request: id=%llu result=%d", (unsigned long long)requestId_, (int)result);
    if (result != XR_SUCCESS) {
        LOGW("Scene capture did not start; previous mesh retained. Try system Space Setup if needed.");
        return false;
    }
    pending_ = true;
    return true;
}

SceneCapture::Completion SceneCapture::handleComplete(const XrEventDataSceneCaptureCompleteFB& event) {
    if (!pending_ || event.requestId != requestId_) {
        LOGI("Ignoring unrelated or abandoned scene capture event: id=%llu",
             (unsigned long long)event.requestId);
        return Completion::Ignored;
    }
    pending_ = false;
    LOGI("Scene capture complete: id=%llu result=%d",
         (unsigned long long)event.requestId, (int)event.result);
    if (event.result == XR_SUCCESS) return Completion::Success;
    LOGW("Scene capture canceled or failed; keeping previous room mesh.");
    return Completion::Failed;
}

void SceneCapture::abandonPending() {
    if (pending_) LOGW("Manually ending capture wait; will query saved scene");
    pending_ = false;
}

void SceneCapture::shutdown() {
    pending_ = false;
    requestCapture_ = nullptr;
    session_ = XR_NULL_HANDLE;
}
