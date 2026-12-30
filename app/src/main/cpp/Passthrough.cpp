#include "Passthrough.h"

#include "Log.h"

bool Passthrough::initialize(XrInstance instance, XrSystemId systemId, XrSession session) {
    session_ = session;
    XrSystemPassthroughProperties2FB caps{XR_TYPE_SYSTEM_PASSTHROUGH_PROPERTIES2_FB};
    XrSystemProperties properties{XR_TYPE_SYSTEM_PROPERTIES, &caps};
    XrResult result = xrGetSystemProperties(instance, systemId, &properties);
    bool supported = XR_SUCCEEDED(result) &&
                     (caps.capabilities & XR_PASSTHROUGH_CAPABILITY_BIT_FB) != 0;
    if (!supported) {
        // Older implementations expose only the original boolean property.
        XrSystemPassthroughPropertiesFB legacy{XR_TYPE_SYSTEM_PASSTHROUGH_PROPERTIES_FB};
        properties.next = &legacy;
        result = xrGetSystemProperties(instance, systemId, &properties);
        supported = XR_SUCCEEDED(result) && legacy.supportsPassthrough == XR_TRUE;
    }
    LOGI("Passthrough system support: %s, capabilities=0x%llx",
         supported ? "yes" : "no", (unsigned long long)caps.capabilities);
    if (!supported) return false;

    auto load = [instance](const char* name, PFN_xrVoidFunction* out) {
        const XrResult lookup = xrGetInstanceProcAddr(instance, name, out);
        if (XR_FAILED(lookup) || *out == nullptr) {
            LOGW("Passthrough function unavailable: %s (%d)", name, (int)lookup);
            return false;
        }
        return true;
    };
    available_ =
        load("xrCreatePassthroughFB", reinterpret_cast<PFN_xrVoidFunction*>(&create_)) &&
        load("xrDestroyPassthroughFB", reinterpret_cast<PFN_xrVoidFunction*>(&destroy_)) &&
        load("xrPassthroughStartFB", reinterpret_cast<PFN_xrVoidFunction*>(&start_)) &&
        load("xrPassthroughPauseFB", reinterpret_cast<PFN_xrVoidFunction*>(&pause_)) &&
        load("xrCreatePassthroughLayerFB", reinterpret_cast<PFN_xrVoidFunction*>(&createLayer_)) &&
        load("xrDestroyPassthroughLayerFB", reinterpret_cast<PFN_xrVoidFunction*>(&destroyLayer_)) &&
        load("xrPassthroughLayerResumeFB", reinterpret_cast<PFN_xrVoidFunction*>(&resumeLayer_)) &&
        load("xrPassthroughLayerPauseFB", reinterpret_cast<PFN_xrVoidFunction*>(&pauseLayer_));
    return available_;
}

void Passthrough::destroyHandles() {
    active_ = false;
    if (layer_ != XR_NULL_HANDLE && destroyLayer_) {
        const XrResult result = destroyLayer_(layer_);
        if (XR_FAILED(result)) LOGW("Destroy passthrough layer failed: %d", (int)result);
        layer_ = XR_NULL_HANDLE;
    }
    if (feature_ != XR_NULL_HANDLE && destroy_) {
        const XrResult result = destroy_(feature_);
        if (XR_FAILED(result)) LOGW("Destroy passthrough feature failed: %d", (int)result);
        feature_ = XR_NULL_HANDLE;
    }
}

bool Passthrough::setEnabled(bool enabled) {
    if (!enabled) {
        if (!active_) return true;
        // Pause BOTH objects so the camera resources are not kept running in VR.
        const XrResult layerResult = pauseLayer_(layer_);
        const XrResult featureResult = pause_(feature_);
        active_ = false;
        if (XR_FAILED(layerResult) || XR_FAILED(featureResult)) {
            LOGW("Passthrough pause failed: layer=%d feature=%d; destroying handles",
                 (int)layerResult, (int)featureResult);
            destroyHandles();
        }
        LOGI("Passthrough stopped (VR mode)");
        return true;
    }
    if (active_) return true;
    if (!available_ || session_ == XR_NULL_HANDLE) return false;

    // Create lazily only after the app reaches focused frames. All work here is
    // optional; on any failure the app simply uses its original VR projection.
    XrResult result;
    if (feature_ == XR_NULL_HANDLE) {
        XrPassthroughCreateInfoFB featureInfo{XR_TYPE_PASSTHROUGH_CREATE_INFO_FB};
        featureInfo.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
        result = create_(session_, &featureInfo, &feature_);
        if (XR_FAILED(result)) {
            LOGW("Create passthrough failed: %d", (int)result);
            destroyHandles();
            return false;
        }
        XrPassthroughLayerCreateInfoFB layerInfo{XR_TYPE_PASSTHROUGH_LAYER_CREATE_INFO_FB};
        layerInfo.passthrough = feature_;
        layerInfo.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
        layerInfo.purpose = XR_PASSTHROUGH_LAYER_PURPOSE_RECONSTRUCTION_FB;
        result = createLayer_(session_, &layerInfo, &layer_);
        if (XR_FAILED(result)) {
            LOGW("Create passthrough layer failed: %d", (int)result);
            destroyHandles();
            return false;
        }
    } else {
        result = start_(feature_);
        if (XR_FAILED(result)) {
            LOGW("Restart passthrough failed: %d", (int)result);
            destroyHandles();
            return false;
        }
        result = resumeLayer_(layer_);
        if (XR_FAILED(result)) {
            LOGW("Resume passthrough layer failed: %d", (int)result);
            destroyHandles();
            return false;
        }
    }
    active_ = true;
    LOGI("Passthrough running (MR mode)");
    return true;
}

void Passthrough::handleStateChange(XrPassthroughStateChangedFlagsFB flags) {
    LOGI("Passthrough state change: 0x%llx", (unsigned long long)flags);
    if ((flags & XR_PASSTHROUGH_STATE_CHANGED_NON_RECOVERABLE_ERROR_BIT_FB) != 0) {
        destroyHandles();
        available_ = false;
    } else if ((flags & (XR_PASSTHROUGH_STATE_CHANGED_REINIT_REQUIRED_BIT_FB |
                         XR_PASSTHROUGH_STATE_CHANGED_RECOVERABLE_ERROR_BIT_FB)) != 0) {
        // Do not spin on automatic recreation. A can retry from a normal frame.
        destroyHandles();
    }
}

void Passthrough::shutdown() {
    destroyHandles();
    available_ = false;
    session_ = XR_NULL_HANDLE;
}
