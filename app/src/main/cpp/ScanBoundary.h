#pragma once
#include <openxr/openxr.h>
#include "Log.h"

// Contextual boundary visibility only; never disable the system safety feature
// globally. Ask only after passthrough has been successfully composited in the
// live scan, and relinquish immediately when those conditions no longer hold.
class ScanBoundary {
public:
    void initialize(XrInstance instance, XrSystemId system, XrSession session, bool enabled) {
        session_ = session;
        if (enabled) {
            XrSystemBoundaryVisibilityPropertiesMETA caps{XR_TYPE_SYSTEM_BOUNDARY_VISIBILITY_PROPERTIES_META};
            XrSystemProperties props{XR_TYPE_SYSTEM_PROPERTIES};
            props.next = &caps;
            PFN_xrVoidFunction fn = nullptr;
            if (xrGetSystemProperties(instance, system, &props) == XR_SUCCESS &&
                caps.supportsBoundaryVisibility == XR_TRUE &&
                xrGetInstanceProcAddr(instance, "xrRequestBoundaryVisibilityMETA", &fn) == XR_SUCCESS && fn)
                request_ = reinterpret_cast<PFN_xrRequestBoundaryVisibilityMETA>(fn);
        }
        LOGI("LIVE SCAN contextual boundary support=%d", request_ != nullptr);
    }

    void update(bool eligible, XrTime time) {
        if (!request_) return;
        if (!eligible) {
            restore();
            // A transient failure (for example loss of focus) may need a
            // later retry, but never flood the runtime every frame.
            if (restorePending_ && time >= retryRestoreAt_) {
                retryRestoreAt_ = time + 2000000000LL;
                requestRestore();
            }
            return;
        }
        if (restorePending_) {
            if (time >= retryRestoreAt_) {
                retryRestoreAt_ = time + 2000000000LL;
                requestRestore();
            }
            return;
        }
        if (attempted_) return;
        if (eligibleSince_ == 0) eligibleSince_ = time;
        // Wait for stable passthrough composition rather than requesting
        // suppression in the same frame as the layer first appears.
        if (time - eligibleSince_ < 500000000LL) return;
        attempted_ = true;
        const XrResult result = request_(session_, XR_BOUNDARY_VISIBILITY_SUPPRESSED_META);
        if (result == XR_SUCCESS)
            LOGI("LIVE SCAN boundary suppression request accepted (runtime controls visibility)");
        else
            LOGW("LIVE SCAN boundary suppression not accepted: %d (normal safety boundary retained)", (int)result);
    }

    void restore() {
        if (request_ && (attempted_ || suppressed_)) {
            requestRestore();
            suppressed_ = false;
        }
        attempted_ = false;
        eligibleSince_ = 0;
    }

    void handle(const XrEventDataBoundaryVisibilityChangedMETA& e) {
        suppressed_ = e.boundaryVisibility == XR_BOUNDARY_VISIBILITY_SUPPRESSED_META;
        if (!suppressed_) restorePending_ = false;
        LOGI("LIVE SCAN system boundary visibility=%s", suppressed_ ? "SUPPRESSED" : "NOT_SUPPRESSED");
    }
private:
    void requestRestore() {
        const XrResult r = request_(session_, XR_BOUNDARY_VISIBILITY_NOT_SUPPRESSED_META);
        restorePending_ = r != XR_SUCCESS;
        if (restorePending_)
            LOGW("LIVE SCAN boundary restore request returned %d; system manages boundary", (int)r);
        else
            LOGI("LIVE SCAN boundary restore requested");
    }
    XrSession session_ = XR_NULL_HANDLE;
    PFN_xrRequestBoundaryVisibilityMETA request_ = nullptr;
    bool attempted_ = false;
    bool suppressed_ = false;
    bool restorePending_ = false;
    XrTime eligibleSince_ = 0;
    XrTime retryRestoreAt_ = 0;
};
