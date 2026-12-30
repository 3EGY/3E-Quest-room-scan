#pragma once

#include <openxr/openxr.h>
#include "Math3D.h"
#include "Log.h"

// Owns a single non-persistent spatial anchor for one live scan. The cloud is
// stored in anchor coordinates; the changing tracking space is only for rendering.
// Never append observations or display stale geometry while localization is lost.
// This first milestone is a local anchor, not a multi-anchor mapping system.
class ScanWorldLock {
public:
    void initialize(XrInstance instance, XrSystemId system, XrSession session, bool enabled) {
        session_ = session;
        if (enabled) {
            XrSystemSpatialEntityPropertiesFB caps{XR_TYPE_SYSTEM_SPATIAL_ENTITY_PROPERTIES_FB};
            XrSystemProperties props{XR_TYPE_SYSTEM_PROPERTIES};
            props.next = &caps;
            PFN_xrVoidFunction fn = nullptr;
            if (xrGetSystemProperties(instance, system, &props) == XR_SUCCESS &&
                caps.supportsSpatialEntity == XR_TRUE &&
                xrGetInstanceProcAddr(instance, "xrCreateSpatialAnchorFB", &fn) == XR_SUCCESS && fn)
                create_ = reinterpret_cast<PFN_xrCreateSpatialAnchorFB>(fn);
        }
        LOGI("LIVE SCAN world anchor support=%d", create_ != nullptr);
    }

    // True when the current cloud can safely use the original reference space
    // (the fallback when anchors initially fail or are unsupported).
    bool referenceFallback() const { return fallback_; }
    bool pending() const { return pending_; }
    bool anchored() const { return anchor_ != XR_NULL_HANDLE; }
    bool located() const { return anchored() && located_; }
    bool usable() const { return fallback_ || located(); }
    const Mat4& referenceFromAnchor() const { return referenceFromAnchor_; }
    const Mat4& anchorFromReference() const { return anchorFromReference_; }

    // Call only for an empty cloud before its first sample. Once the frame is
    // selected it cannot change until the user deliberately clears the scan.
    void begin(XrSpace reference, XrTime time, XrVector3f headPosition) {
        if (selected_) return;
        selected_ = true;
        if (pending_) {
            useFallback("previous cancelled anchor request still pending");
            return;
        }
        if (!create_) {
            useFallback("anchor API unavailable");
            return;
        }
        XrSpatialAnchorCreateInfoFB info{XR_TYPE_SPATIAL_ANCHOR_CREATE_INFO_FB};
        info.space = reference;
        info.poseInSpace = XrPoseIdentity();
        info.poseInSpace.position = headPosition;
        info.time = time;
        const auto result = create_(session_, &info, &request_);
        if (result != XR_SUCCESS) {
            LOGW("LIVE SCAN anchor request failed: %d", (int)result);
            useFallback("anchor request failed");
            return;
        }
        pending_ = true;
        startedAt_ = time;
        LOGI("LIVE SCAN anchor creation pending");
    }

    void handle(const XrEventDataSpatialAnchorCreateCompleteFB& event) {
        if (!pending_ || event.requestId != request_) return;
        pending_ = false;
        if (discardPending_) {
            if (XR_SUCCEEDED(event.result) && event.space != XR_NULL_HANDLE)
                xrDestroySpace(event.space);
            discardPending_ = false;
            return;
        }
        if (XR_FAILED(event.result) || event.space == XR_NULL_HANDLE) {
            LOGW("LIVE SCAN anchor creation failed: %d", (int)event.result);
            useFallback("anchor creation failed");
            return;
        }
        anchor_ = event.space;
        LOGI("LIVE SCAN spatial anchor created");
    }

    void locate(XrSpace reference, XrTime time) {
        // A timed-out create request may still finish; destroy that late handle
        // instead of switching the coordinate system after points have been added.
        if (pending_ && !discardPending_ && time - startedAt_ >= 10000000000LL) {
            discardPending_ = true;
            useFallback("anchor creation timed out");
        }
        if (!anchored()) {
            located_ = false;
            return;
        }
        XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
        const auto r = xrLocateSpace(anchor_, reference, time, &location);
        constexpr XrSpaceLocationFlags valid =
            XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
        const bool wasLocated = located_;
        located_ = r == XR_SUCCESS && (location.locationFlags & valid) == valid;
        if (located_) {
            everLocated_ = true;
            anchorFromReference_ = Mat4ViewFromPose(location.pose);
            // Inverse of the rigid view transform. Rotation is transposed and
            // translation is the original anchor position in the reference.
            referenceFromAnchor_ = Mat4Identity();
            for (int col = 0; col < 3; ++col)
                for (int row = 0; row < 3; ++row)
                    referenceFromAnchor_.m[col*4+row] = anchorFromReference_.m[row*4+col];
            referenceFromAnchor_.m[12] = location.pose.position.x;
            referenceFromAnchor_.m[13] = location.pose.position.y;
            referenceFromAnchor_.m[14] = location.pose.position.z;
        }
        if (!located_ && !everLocated_ && time - startedAt_ >= 15000000000LL) {
            xrDestroySpace(anchor_);
            anchor_ = XR_NULL_HANDLE;
            useFallback("initial anchor localization timed out");
            return;
        }
        if (located_ != wasLocated) {
            if (located_) LOGI("LIVE SCAN anchor localized; world lock active");
            else LOGW("LIVE SCAN anchor temporarily not locatable; hiding points and suspending samples");
        }
    }

    void reset() {
        if (anchored()) xrDestroySpace(anchor_);
        anchor_ = XR_NULL_HANDLE;
        if (pending_) discardPending_ = true;
        selected_ = fallback_ = located_ = everLocated_ = false;
        anchorFromReference_ = referenceFromAnchor_ = Mat4Identity();
    }

private:
    void useFallback(const char* why) {
        fallback_ = true;
        LOGW("LIVE SCAN using reference-space fallback (%s); boundary remains enabled", why);
    }
    XrSession session_ = XR_NULL_HANDLE;
    PFN_xrCreateSpatialAnchorFB create_ = nullptr;
    XrSpace anchor_ = XR_NULL_HANDLE;
    XrAsyncRequestIdFB request_ = 0;
    XrTime startedAt_ = 0;
    bool selected_ = false;
    bool pending_ = false;
    bool discardPending_ = false;
    bool fallback_ = false;
    bool located_ = false;
    bool everLocated_ = false;
    Mat4 referenceFromAnchor_ = Mat4Identity();
    Mat4 anchorFromReference_ = Mat4Identity();
};
