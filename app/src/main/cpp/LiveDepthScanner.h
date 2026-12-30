#pragma once

#include <jni.h>  // jobject used by openxr_platform.h on Android
#include <EGL/egl.h>
#include <GLES3/gl3.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
#include <vector>
#include "ScanPointCloud.h"
#include "SurfaceWorker.h"

// Independent LIVE point cloud; no Scene Capture or saved Meta room dependency.
class LiveDepthScanner {
public:
    LiveDepthScanner() = default;
    LiveDepthScanner(const LiveDepthScanner&) = delete;
    LiveDepthScanner& operator=(const LiveDepthScanner&) = delete;

    bool initialize(XrInstance instance, XrSystemId system, XrSession session, bool extensionEnabled);
    bool openArchive(const std::string& dir) {
        ScanArchive archive;const bool loaded=archive.load(dir);
        if(loaded){
            for(size_t i=0;i+5<archive.raw.size();i+=6)
                cloud_.indexFor({archive.raw[i],archive.raw[i+1],archive.raw[i+2]});
        }
        surfaceWorker_.configureArchive(dir,loaded?std::move(archive.mesh):RoomMeshData{},cloud_.vertices());
        surfaceWorker_.start();
        return loaded;
    }
    void checkpoint(){surfaceWorker_.checkpoint(cloud_.vertices());}
    bool start();
    void stop();
    void shutdown();
    bool available() const { return available_; }
    bool active() const { return running_; }
    bool full() const { return cloud_.full(); }
    const ScanPointCloud& cloud() const { return cloud_; }
    std::shared_ptr<const LiveSurfaceSnapshot> surfaceSnapshot() const { return surfaceWorker_.snapshot(); }
    void clear() { cloud_.clear(); surfaceWorker_.clear(); }
    void rebase(const XrPosef& pose) {
        cloud_.rebase(pose);
        surfaceWorker_.rebase(pose);
        checkpoint();
    }

    // Only call within xrBeginFrame / xrEndFrame. Captures at a modest rate.
    bool sample(XrSpace space, XrTime displayTime, const Mat4* cloudFromReference = nullptr);

private:
    bool prepareGpu();
    void destroyGpu();
    bool prepareProvider();
    void destroyProvider();
    bool readTexture(GLuint texture, int eye);

    XrSession session_ = XR_NULL_HANDLE;
    XrEnvironmentDepthProviderMETA provider_ = XR_NULL_HANDLE;
    XrEnvironmentDepthSwapchainMETA swapchain_ = XR_NULL_HANDLE;
    bool available_ = false;
    bool running_ = false;
    bool handRemoval_ = false;
    XrTime nextSample_ = 0;
    unsigned sampleCount_ = 0;
    XrTime nextCheckpoint_=0;
    unsigned failures_ = 0;
    std::vector<GLuint> textures_;
    GLuint packProgram_ = 0, packVao_ = 0, packTexture_ = 0, packFbo_ = 0, sampler_ = 0;
    GLint eyeLocation_ = -1;
    GLint depthLocation_ = -1;
    std::vector<uint8_t> packed_;
    ScanPointCloud cloud_;
    SurfaceWorker surfaceWorker_;
    std::vector<DepthGridSample> depthGrid_;

    PFN_xrCreateEnvironmentDepthProviderMETA createProvider_ = nullptr;
    PFN_xrDestroyEnvironmentDepthProviderMETA destroyProvider_ = nullptr;
    PFN_xrStartEnvironmentDepthProviderMETA startProvider_ = nullptr;
    PFN_xrStopEnvironmentDepthProviderMETA stopProvider_ = nullptr;
    PFN_xrCreateEnvironmentDepthSwapchainMETA createSwapchain_ = nullptr;
    PFN_xrDestroyEnvironmentDepthSwapchainMETA destroySwapchain_ = nullptr;
    PFN_xrEnumerateEnvironmentDepthSwapchainImagesMETA enumerate_ = nullptr;
    PFN_xrGetEnvironmentDepthSwapchainStateMETA getSwapchainState_ = nullptr;
    PFN_xrAcquireEnvironmentDepthImageMETA acquire_ = nullptr;
    PFN_xrSetEnvironmentDepthHandRemovalMETA removeHands_ = nullptr;
};
