#pragma once

// Owns the OpenXR instance, session, spaces and the stereo swapchains, and runs
// the frame loop. Rendering, room mesh loading and player state are delegated to
// Renderer, RoomMeshLoader and Player so each concern can grow on its own.

#include <android_native_app_glue.h>

// EGL and GLES headers must come before openxr_platform.h: that header uses
// EGLDisplay / EGLConfig / EGLContext and the GL types without including them.
#include <EGL/egl.h>
#include <GLES3/gl3.h>

#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <cstdint>
#include <string>
#include <vector>

#include "Player.h"
#include "Passthrough.h"
#include "SceneCapture.h"
#include "LiveDepthScanner.h"
#include "ScanWorldLock.h"
#include "ScanBoundary.h"
#include "Renderer.h"
#include "RoomMeshLoader.h"

class XrApp {
public:
    XrApp() = default;
    ~XrApp() = default;

    XrApp(const XrApp&) = delete;
    XrApp& operator=(const XrApp&) = delete;

    // Brings up EGL/GLES3, OpenXR, the session, spaces and swapchains.
    bool initialize(android_app* app);
    void shutdown();

    // Drains OpenXR events (session state, scene query results).
    void pollEvents();

    // Waits for, renders and submits one stereo frame.
    void renderFrame();

    bool isRunning() const { return sessionRunning_; }

    // Frame synchronization must start as soon as xrBeginSession succeeds.
    bool shouldRunFrameLoop() const;
    bool hasSubmittedFrame() const { return hasSubmittedFrame_; }
    bool exitRequested() const { return exitRequested_; }

    // Short text for the session state, used in log lines.
    const char* status() const;

private:
    struct Swapchain {
        XrSwapchain handle = XR_NULL_HANDLE;
        int32_t width = 0;
        int32_t height = 0;
        std::vector<GLuint> textures;
    };

    bool initializeLoader();
    bool createInstance();
    bool createSystem();
    bool createSession();
    bool createReferenceSpace();
    bool createSwapchains();
    void destroySwapchains();

    void handleSessionStateChanged(const XrEventDataSessionStateChanged& stateChanged);
    void updateSceneMesh(XrTime displayTime);
    void updateDisplayMode();
    void updateSceneCapture(XrTime displayTime);
    void updateLiveScan(XrTime displayTime);
    void updateLiveSurface(XrTime displayTime);
    void applyScanSpaceChanges(XrTime displayTime);

    android_app* app_ = nullptr;

    XrInstance instance_ = XR_NULL_HANDLE;
    XrSystemId systemId_ = XR_NULL_SYSTEM_ID;
    XrSession session_ = XR_NULL_HANDLE;
    XrSpace referenceSpace_ = XR_NULL_HANDLE;
    XrReferenceSpaceType referenceSpaceType_ = XR_REFERENCE_SPACE_TYPE_STAGE;
    XrSessionState sessionState_ = XR_SESSION_STATE_UNKNOWN;
    XrTime lastDisplayTime_ = 0;

    bool sessionRunning_ = false;
    bool hasSubmittedFrame_ = false;
    bool exitRequested_ = false;
    bool usingFallback_ = true;
    bool sceneMeshDirty_ = true;

    // Enabled extension names. The strings must outlive the XrInstance call.
    std::vector<std::string> enabledExtensionNames_;
    std::vector<const char*> enabledExtensionPointers_;

    // Which of the optional scene extensions the runtime granted.
    bool spatialEntityExtension_ = false;
    bool anchorStorageExtension_=false;
    bool sceneQueryExtension_ = false;
    bool sceneDiscoveryExtension_ = false;
    bool sceneExtension_ = false;
    bool triangleMeshExtension_ = false;
    bool roomMeshExtension_ = false;
    bool passthroughExtension_ = false;
    bool sceneCaptureExtension_ = false;
    bool depthExtension_ = false;
    bool boundaryVisibilityExtension_ = false;
    bool localFloorExtension_ = false;
    bool showLiveScan_ = false;
    bool rightTriggerLatched_ = false;
    bool leftClearLatched_ = false;
    bool liveTrackingValid_ = true;
    XrTime leftTriggerSince_ = 0;
    XrTime bothTriggersSince_=0;
    bool requestLauncher_=false,exitSessionSent_=false;
    std::vector<XrEventDataReferenceSpaceChangePending> scanSpaceChanges_;
    bool captureLaunchRequested_ = false;
    bool refreshRequested_ = false;
    XrTime refreshAfter_ = 0;
    bool wantPassthrough_ = true;
    MeshDisplayMode meshDisplayMode_ = MeshDisplayMode::Wireframe;
    // X cycles the live surface independently from the saved Meta scene.
    enum class LiveView { Wireframe, Solid, Both, Points };
    LiveView liveView_ = LiveView::Wireframe;
    uint64_t uploadedSurfaceRevision_ = 0;
    XrTime nextSurfaceUpload_ = 0;

    uint32_t viewCount_ = 0;
    std::vector<XrViewConfigurationView> viewConfigs_;
    Swapchain eyes_[2];
    int64_t colorFormat_ = 0;
    int64_t depthFormat_ = 0;

    Renderer renderer_;
    Passthrough passthrough_;
    SceneCapture sceneCapture_;
    LiveDepthScanner liveScanner_;
    ScanWorldLock scanWorldLock_;
    ScanBoundary scanBoundary_;
    RoomMeshLoader roomMesh_;
    Player player_;
    GpuMesh sceneMesh_;
    GpuMesh livePoints_;
    GpuMesh liveSurface_;
};

