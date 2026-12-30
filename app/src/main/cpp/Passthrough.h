#pragma once

#include <openxr/openxr.h>

// Optional XR_FB_passthrough background. It owns its feature and layer and
// never makes the ordinary VR session depend on successfully starting cameras.
class Passthrough {
public:
    Passthrough() = default;
    Passthrough(const Passthrough&) = delete;
    Passthrough& operator=(const Passthrough&) = delete;

    bool initialize(XrInstance instance, XrSystemId systemId, XrSession session);
    bool setEnabled(bool enabled);
    void handleStateChange(XrPassthroughStateChangedFlagsFB flags);
    void shutdown();

    bool available() const { return available_; }
    bool active() const { return active_; }
    XrPassthroughLayerFB layer() const { return layer_; }

private:
    void destroyHandles();

    XrSession session_ = XR_NULL_HANDLE;
    XrPassthroughFB feature_ = XR_NULL_HANDLE;
    XrPassthroughLayerFB layer_ = XR_NULL_HANDLE;
    bool available_ = false;
    bool active_ = false;

    PFN_xrCreatePassthroughFB create_ = nullptr;
    PFN_xrDestroyPassthroughFB destroy_ = nullptr;
    PFN_xrPassthroughStartFB start_ = nullptr;
    PFN_xrPassthroughPauseFB pause_ = nullptr;
    PFN_xrCreatePassthroughLayerFB createLayer_ = nullptr;
    PFN_xrDestroyPassthroughLayerFB destroyLayer_ = nullptr;
    PFN_xrPassthroughLayerResumeFB resumeLayer_ = nullptr;
    PFN_xrPassthroughLayerPauseFB pauseLayer_ = nullptr;
};
