#include "XrApp.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <cctype>
#include <sys/stat.h>

#include "Log.h"
#include "Math3D.h"

namespace {

bool HasExtension(const std::vector<XrExtensionProperties>& available, const char* name) {
    for (const auto& extension : available) {
        if (std::strcmp(extension.extensionName, name) == 0) {
            return true;
        }
    }
    return false;
}

}  // namespace

bool XrApp::initialize(android_app* app) {
    if (app == nullptr || app->activity == nullptr) {
        LOGE("android_app or activity is null");
        return false;
    }
    app_ = app;

    // Khronos Android loader needs a JavaVM and application context before
    // enumerating instance extensions or creating the instance.
    LOGI("Step 0/7: initializing the Android OpenXR loader");
    if (!initializeLoader()) {
        return false;
    }

    // Each step logs before it runs, so the log shows where startup stops.
    LOGI("Step 1/7: creating the OpenGL ES 3 context");
    if (!renderer_.initialize()) {
        LOGE("Renderer initialisation failed");
        return false;
    }

    LOGI("Step 2/7: creating the OpenXR instance");
    if (!createInstance()) {
        return false;
    }

    // Spatial data permission is requested on the Java launcher UI thread
    // before Start VR. Never request Android UI permissions from the XR thread.

    LOGI("Step 3/7: querying the headset");
    if (!createSystem()) {
        return false;
    }

    LOGI("Step 4/7: creating the OpenXR session");
    if (!createSession()) {
        return false;
    }

    LOGI("Step 5/7: creating the reference space");
    if (!createReferenceSpace()) {
        return false;
    }

    LOGI("Step 6/7: creating the eye swapchains");
    if (!createSwapchains()) {
        return false;
    }

    LOGI("Step 7/7: preparing the room loader and the controllers");
    roomMesh_.initialize(instance_, session_, roomMeshExtension_, triangleMeshExtension_,
                         sceneQueryExtension_, sceneDiscoveryExtension_);

    if (passthroughExtension_ && (colorFormat_ == GL_RGBA8 || colorFormat_ == GL_SRGB8_ALPHA8)) {
        if (!passthrough_.initialize(instance_, systemId_, session_)) {
            LOGW("Passthrough unavailable; normal VR stays active");
            wantPassthrough_ = false;
        }
    } else {
        LOGW("Passthrough extension or alpha-capable swapchain unavailable; using VR");
        wantPassthrough_ = false;
    }

    sceneCapture_.initialize(instance_, session_, sceneCaptureExtension_);
    liveScanner_.initialize(instance_, systemId_, session_, depthExtension_);
    std::string scanDir;
    if(app_->activity->internalDataPath){
        const std::string root=app_->activity->internalDataPath;
        std::ifstream selected(root+"/active_scan.txt");
        std::string id;selected>>id;
        if(!id.empty()&&id.size()<80&&std::all_of(id.begin(),id.end(),[](unsigned char c){return std::isalnum(c)||c=='-'||c=='_';})){
            scanDir=root+"/scans/"+id;
            std::ifstream checkpoint(scanDir+"/scan.bin",std::ios::binary);
            showLiveScan_=checkpoint.good(); // corrupt archive is also blocked, not overwritten
        }
    }
    bool loaded=liveScanner_.openArchive(scanDir);
    scanWorldLock_.initialize(instance_, systemId_, session_, spatialEntityExtension_,anchorStorageExtension_,sceneQueryExtension_,scanDir,showLiveScan_);
    if(loaded)renderer_.uploadPointCloud(liveScanner_.cloud().vertices(),livePoints_);
    scanBoundary_.initialize(instance_, systemId_, session_, boundaryVisibilityExtension_);

    // Input is optional: the scene still renders without controllers.
    if (!player_.initialize(instance_, session_, referenceSpace_)) {
        LOGW("Controller input unavailable; continuing without it.");
    }

    sceneMeshDirty_ = true;
    LOGI("OpenXR application initialised");
    return true;
}

void XrApp::shutdown() {
    // Order matters: destroy GL objects while the context is current, then the
    // session objects, then the instance, then the EGL context.
    if (session_ != XR_NULL_HANDLE) {
        scanBoundary_.restore();
        scanWorldLock_.reset();
        liveScanner_.shutdown();
        sceneCapture_.shutdown();
        passthrough_.shutdown();
        roomMesh_.shutdown();
        player_.shutdown();

        if (sessionRunning_ && sessionState_ == XR_SESSION_STATE_STOPPING) {
            xrEndSession(session_);
        }
        sessionRunning_ = false;

        renderer_.destroyMesh(sceneMesh_);
        renderer_.destroyMesh(livePoints_);
        renderer_.destroyMesh(liveSurface_);
        destroySwapchains();

        if (referenceSpace_ != XR_NULL_HANDLE) {
            xrDestroySpace(referenceSpace_);
            referenceSpace_ = XR_NULL_HANDLE;
        }

        xrDestroySession(session_);
        session_ = XR_NULL_HANDLE;
    }

    if (instance_ != XR_NULL_HANDLE) {
        xrDestroyInstance(instance_);
        instance_ = XR_NULL_HANDLE;
    }

    renderer_.shutdown();
}

bool XrApp::shouldRunFrameLoop() const {
    // READY -> SYNCHRONIZED -> VISIBLE requires application frame synchronization.
    // The runtime tells us whether to draw via XrFrameState::shouldRender.
    return sessionRunning_ && session_ != XR_NULL_HANDLE && !exitRequested_;
}

const char* XrApp::status() const {
    switch (sessionState_) {
        case XR_SESSION_STATE_IDLE:
            return "idle";
        case XR_SESSION_STATE_READY:
            return "ready";
        case XR_SESSION_STATE_SYNCHRONIZED:
            return "synchronized, not visible yet";
        case XR_SESSION_STATE_VISIBLE:
            return "visible";
        case XR_SESSION_STATE_FOCUSED:
            return "focused";
        case XR_SESSION_STATE_STOPPING:
            return "stopping";
        case XR_SESSION_STATE_EXITING:
            return "exiting";
        case XR_SESSION_STATE_LOSS_PENDING:
            return "loss pending";
        default:
            return "unknown";
    }
}

bool XrApp::initializeLoader() {
    PFN_xrInitializeLoaderKHR initializeLoader = nullptr;
    const XrResult lookup = xrGetInstanceProcAddr(
        XR_NULL_HANDLE, "xrInitializeLoaderKHR",
        reinterpret_cast<PFN_xrVoidFunction*>(&initializeLoader));
    if (XR_FAILED(lookup) || initializeLoader == nullptr) {
        LOGE("xrInitializeLoaderKHR lookup failed: %d", static_cast<int>(lookup));
        return false;
    }

    XrLoaderInitInfoAndroidKHR loaderInfo{XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR};
    loaderInfo.applicationVM = app_->activity->vm;
    loaderInfo.applicationContext = app_->activity->clazz;
    const XrResult result = initializeLoader(
        reinterpret_cast<const XrLoaderInitInfoBaseHeaderKHR*>(&loaderInfo));
    if (XR_FAILED(result)) {
        LOGE("xrInitializeLoaderKHR failed: %d", static_cast<int>(result));
        return false;
    }
    LOGI("Android OpenXR loader initialized");
    return true;
}

bool XrApp::createInstance() {
    uint32_t extensionCount = 0;
    XrResult enumerateResult =
        xrEnumerateInstanceExtensionProperties(nullptr, 0, &extensionCount, nullptr);
    if (XR_FAILED(enumerateResult)) {
        LOGE("xrEnumerateInstanceExtensionProperties(count) failed: %d",
             static_cast<int>(enumerateResult));
        return false;
    }
    std::vector<XrExtensionProperties> available(extensionCount, {XR_TYPE_EXTENSION_PROPERTIES});
    enumerateResult = xrEnumerateInstanceExtensionProperties(
        nullptr, extensionCount, &extensionCount, available.data());
    if (XR_FAILED(enumerateResult)) {
        LOGE("xrEnumerateInstanceExtensionProperties(list) failed: %d",
             static_cast<int>(enumerateResult));
        return false;
    }

    enabledExtensionNames_.clear();

    // Required.
    const char* const requiredExtensions[] = {
        XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME,
        XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME,
    };
    for (const char* name : requiredExtensions) {
        if (!HasExtension(available, name)) {
            LOGE("Required OpenXR extension missing: %s", name);
            return false;
        }
        enabledExtensionNames_.emplace_back(name);
    }
    LOGI("Runtime offers %u instance extensions", extensionCount);

    // Optional scene understanding extensions. Each one is enabled only when the
    // runtime offers it, so the app still runs on older system software.
    struct OptionalExtension {
        const char* name;
        bool* present;
    };
    const OptionalExtension optionalExtensions[] = {
        {XR_FB_PASSTHROUGH_EXTENSION_NAME, &passthroughExtension_},
        {XR_FB_SCENE_CAPTURE_EXTENSION_NAME, &sceneCaptureExtension_},
        {XR_META_ENVIRONMENT_DEPTH_EXTENSION_NAME, &depthExtension_},
        {XR_META_BOUNDARY_VISIBILITY_EXTENSION_NAME, &boundaryVisibilityExtension_},
        {XR_EXT_LOCAL_FLOOR_EXTENSION_NAME, &localFloorExtension_},
        {XR_FB_SPATIAL_ENTITY_EXTENSION_NAME, &spatialEntityExtension_},
        {XR_FB_SPATIAL_ENTITY_STORAGE_EXTENSION_NAME,&anchorStorageExtension_},
        {XR_FB_SPATIAL_ENTITY_QUERY_EXTENSION_NAME, &sceneQueryExtension_},
        {XR_META_SPATIAL_ENTITY_DISCOVERY_EXTENSION_NAME, &sceneDiscoveryExtension_},
        {XR_FB_SCENE_EXTENSION_NAME, &sceneExtension_},
        {XR_META_SPATIAL_ENTITY_MESH_EXTENSION_NAME, &triangleMeshExtension_},
        {XR_META_SPATIAL_ENTITY_ROOM_MESH_EXTENSION_NAME, &roomMeshExtension_},
    };
    for (const auto& optional : optionalExtensions) {
        *optional.present = HasExtension(available, optional.name);
        if (*optional.present) {
            enabledExtensionNames_.emplace_back(optional.name);
            LOGI("Scene extension enabled: %s", optional.name);
        } else {
            LOGW("Scene extension not available: %s", optional.name);
        }
    }

    enabledExtensionPointers_.clear();
    for (const std::string& name : enabledExtensionNames_) {
        enabledExtensionPointers_.push_back(name.c_str());
    }

    XrInstanceCreateInfoAndroidKHR androidInfo{XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR};
    androidInfo.applicationVM = app_->activity->vm;
    androidInfo.applicationActivity = app_->activity->clazz;

    XrInstanceCreateInfo createInfo{XR_TYPE_INSTANCE_CREATE_INFO};
    createInfo.next = &androidInfo;
    std::strncpy(createInfo.applicationInfo.applicationName, "NeonRoom",
                 XR_MAX_APPLICATION_NAME_SIZE - 1);
    createInfo.applicationInfo.applicationVersion = 1;
    std::strncpy(createInfo.applicationInfo.engineName, "NeonRoom",
                 XR_MAX_ENGINE_NAME_SIZE - 1);
    createInfo.applicationInfo.engineVersion = 1;
    createInfo.applicationInfo.apiVersion = XR_API_VERSION_1_0;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensionPointers_.size());
    createInfo.enabledExtensionNames = enabledExtensionPointers_.data();

    XrResult result = xrCreateInstance(&createInfo, &instance_);
    if (XR_FAILED(result) && anchorStorageExtension_) {
        anchorStorageExtension_=false;instance_=XR_NULL_HANDLE;
        enabledExtensionNames_.erase(std::remove(enabledExtensionNames_.begin(),enabledExtensionNames_.end(),XR_FB_SPATIAL_ENTITY_STORAGE_EXTENSION_NAME),enabledExtensionNames_.end());
        enabledExtensionPointers_.clear();for(const auto& name:enabledExtensionNames_)enabledExtensionPointers_.push_back(name.c_str());
        createInfo.enabledExtensionCount=uint32_t(enabledExtensionPointers_.size());createInfo.enabledExtensionNames=enabledExtensionPointers_.data();
        result=xrCreateInstance(&createInfo,&instance_);
    }
    if (XR_FAILED(result) && (boundaryVisibilityExtension_ || localFloorExtension_)) {
        LOGW("xrCreateInstance with wide-area extensions failed: %d; retry without them", (int)result);
        boundaryVisibilityExtension_ = false;
        localFloorExtension_ = false;
        instance_ = XR_NULL_HANDLE;
        enabledExtensionNames_.erase(
            std::remove(enabledExtensionNames_.begin(), enabledExtensionNames_.end(),
                        XR_META_BOUNDARY_VISIBILITY_EXTENSION_NAME), enabledExtensionNames_.end());
        enabledExtensionNames_.erase(
            std::remove(enabledExtensionNames_.begin(), enabledExtensionNames_.end(),
                        XR_EXT_LOCAL_FLOOR_EXTENSION_NAME), enabledExtensionNames_.end());
        enabledExtensionPointers_.clear();
        for (const auto& name : enabledExtensionNames_)
            enabledExtensionPointers_.push_back(name.c_str());
        createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensionPointers_.size());
        createInfo.enabledExtensionNames = enabledExtensionPointers_.data();
        result = xrCreateInstance(&createInfo, &instance_);
    }
    if (XR_FAILED(result) && depthExtension_) {
        LOGW("xrCreateInstance with live depth failed: %d; retry V0.13 extensions", (int)result);
        depthExtension_ = false;
        instance_ = XR_NULL_HANDLE;
        enabledExtensionNames_.erase(
            std::remove(enabledExtensionNames_.begin(), enabledExtensionNames_.end(),
                        XR_META_ENVIRONMENT_DEPTH_EXTENSION_NAME), enabledExtensionNames_.end());
        enabledExtensionPointers_.clear();
        for (const auto& name : enabledExtensionNames_)
            enabledExtensionPointers_.push_back(name.c_str());
        createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensionPointers_.size());
        createInfo.enabledExtensionNames = enabledExtensionPointers_.data();
        result = xrCreateInstance(&createInfo, &instance_);
    }
    if (XR_FAILED(result) && sceneCaptureExtension_) {
        LOGW("xrCreateInstance with scene capture failed: %d; retry V0.12 extensions", (int)result);
        sceneCaptureExtension_ = false;
        instance_ = XR_NULL_HANDLE;
        enabledExtensionNames_.erase(
            std::remove(enabledExtensionNames_.begin(), enabledExtensionNames_.end(),
                        XR_FB_SCENE_CAPTURE_EXTENSION_NAME), enabledExtensionNames_.end());
        enabledExtensionPointers_.clear();
        for (const auto& name : enabledExtensionNames_)
            enabledExtensionPointers_.push_back(name.c_str());
        createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensionPointers_.size());
        createInfo.enabledExtensionNames = enabledExtensionPointers_.data();
        result = xrCreateInstance(&createInfo, &instance_);
    }
    if (XR_FAILED(result) && passthroughExtension_) {
        // A runtime may advertise an optional feature but reject its use. Retry
        // with precisely the proven scene extensions, without passthrough.
        LOGW("xrCreateInstance with passthrough failed: %d; retrying normal VR", (int)result);
        passthroughExtension_ = false;
        instance_ = XR_NULL_HANDLE;
        enabledExtensionNames_.erase(
            std::remove(enabledExtensionNames_.begin(), enabledExtensionNames_.end(),
                        XR_FB_PASSTHROUGH_EXTENSION_NAME), enabledExtensionNames_.end());
        enabledExtensionPointers_.clear();
        for (const auto& name : enabledExtensionNames_)
            enabledExtensionPointers_.push_back(name.c_str());
        createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensionPointers_.size());
        createInfo.enabledExtensionNames = enabledExtensionPointers_.data();
        result = xrCreateInstance(&createInfo, &instance_);
    }
    if (XR_FAILED(result)) {
        LOGE("xrCreateInstance failed: %d", static_cast<int>(result));
        return false;
    }

    XrInstanceProperties properties{XR_TYPE_INSTANCE_PROPERTIES};
    if (XR_SUCCEEDED(xrGetInstanceProperties(instance_, &properties))) {
        LOGI("OpenXR runtime: %s %u.%u.%u", properties.runtimeName,
             XR_VERSION_MAJOR(properties.runtimeVersion),
             XR_VERSION_MINOR(properties.runtimeVersion),
             XR_VERSION_PATCH(properties.runtimeVersion));
    }
    return true;
}

bool XrApp::createSystem() {
    XrSystemGetInfo systemInfo{XR_TYPE_SYSTEM_GET_INFO};
    systemInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    const XrResult result = xrGetSystem(instance_, &systemInfo, &systemId_);
    if (XR_FAILED(result)) {
        LOGE("xrGetSystem failed: %d (is a headset connected?)", static_cast<int>(result));
        return false;
    }

    PFN_xrGetOpenGLESGraphicsRequirementsKHR getGraphicsRequirements = nullptr;
    if (XR_FAILED(xrGetInstanceProcAddr(
            instance_, "xrGetOpenGLESGraphicsRequirementsKHR",
            reinterpret_cast<PFN_xrVoidFunction*>(&getGraphicsRequirements))) ||
        getGraphicsRequirements == nullptr) {
        LOGE("xrGetOpenGLESGraphicsRequirementsKHR not available");
        return false;
    }

    XrGraphicsRequirementsOpenGLESKHR requirements{XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_ES_KHR};
    if (XR_FAILED(getGraphicsRequirements(instance_, systemId_, &requirements))) {
        LOGE("Could not query the OpenGL ES graphics requirements");
        return false;
    }
    LOGI("OpenGL ES requirements: %u.%u - %u.%u",
         XR_VERSION_MAJOR(requirements.minApiVersionSupported),
         XR_VERSION_MINOR(requirements.minApiVersionSupported),
         XR_VERSION_MAJOR(requirements.maxApiVersionSupported),
         XR_VERSION_MINOR(requirements.maxApiVersionSupported));
    return true;
}

bool XrApp::createSession() {
    XrGraphicsBindingOpenGLESAndroidKHR binding{
        XR_TYPE_GRAPHICS_BINDING_OPENGL_ES_ANDROID_KHR};
    binding.display = renderer_.eglDisplay();
    binding.config = renderer_.eglConfig();
    binding.context = renderer_.eglContext();

    XrSessionCreateInfo createInfo{XR_TYPE_SESSION_CREATE_INFO};
    createInfo.next = &binding;
    createInfo.systemId = systemId_;

    const XrResult result = xrCreateSession(instance_, &createInfo, &session_);
    if (XR_FAILED(result)) {
        LOGE("xrCreateSession failed: %d", static_cast<int>(result));
        return false;
    }
    return true;
}

bool XrApp::createReferenceSpace() {
    // STAGE may become undefined when an MR user leaves the guardian. Prefer
    // LOCAL_FLOOR (when enabled) or LOCAL as the transient tracking base for
    // contextual boundary mode; the scan anchor provides durable world lock.
    auto trySpace = [&](XrReferenceSpaceType type, const char* name) {
        XrReferenceSpaceCreateInfo info{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
        info.poseInReferenceSpace = XrPoseIdentity();
        info.referenceSpaceType = type;
        XrSpace space = XR_NULL_HANDLE;
        const XrResult r = xrCreateReferenceSpace(session_, &info, &space);
        if (XR_FAILED(r)) {
            LOGW("Create %s reference space failed: %d", name, (int)r);
            return false;
        }
        referenceSpace_ = space;
        referenceSpaceType_ = type;
        LOGI("Using %s reference space", name);
        return true;
    };

    if (boundaryVisibilityExtension_) {
        if (localFloorExtension_ && trySpace(XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR_EXT, "LOCAL_FLOOR"))
            return true;
        if (trySpace(XR_REFERENCE_SPACE_TYPE_LOCAL, "LOCAL")) return true;
        // If only STAGE is usable, preserve the old viewer and do not request
        // boundary suppression with a potentially undefined tracking base.
        boundaryVisibilityExtension_ = false;
    }
    return trySpace(XR_REFERENCE_SPACE_TYPE_STAGE, "STAGE") ||
           trySpace(XR_REFERENCE_SPACE_TYPE_LOCAL, "LOCAL");
}

bool XrApp::createSwapchains() {
    uint32_t viewCount = 0;
    if (XR_FAILED(xrEnumerateViewConfigurationViews(
            instance_, systemId_, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0, &viewCount,
            nullptr)) ||
        viewCount == 0) {
        LOGE("No view configuration views reported");
        return false;
    }

    viewCount_ = std::min(viewCount, 2u);
    viewConfigs_.assign(viewCount_, {XR_TYPE_VIEW_CONFIGURATION_VIEW});
    if (XR_FAILED(xrEnumerateViewConfigurationViews(
            instance_, systemId_, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, viewCount_,
            &viewCount, viewConfigs_.data()))) {
        LOGE("xrEnumerateViewConfigurationViews failed");
        return false;
    }
    viewCount_ = std::min(viewCount, 2u);

    uint32_t formatCount = 0;
    if (XR_FAILED(xrEnumerateSwapchainFormats(session_, 0, &formatCount, nullptr)) ||
        formatCount == 0) {
        LOGE("No swapchain formats reported");
        return false;
    }
    std::vector<int64_t> formats(formatCount);
    if (XR_FAILED(xrEnumerateSwapchainFormats(session_, formatCount, &formatCount,
                                              formats.data()))) {
        LOGE("xrEnumerateSwapchainFormats failed");
        return false;
    }

    auto pickFormat = [&formats](std::initializer_list<int64_t> preferred,
                                 int64_t lastResort) {
        for (const int64_t candidate : preferred) {
            if (std::find(formats.begin(), formats.end(), candidate) != formats.end()) {
                return candidate;
            }
        }
        return formats.empty() ? lastResort : formats.front();
    };

    colorFormat_ = pickFormat({GL_SRGB8_ALPHA8, GL_RGBA8}, GL_RGBA8);
    depthFormat_ = pickFormat({GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT16},
                              GL_DEPTH_COMPONENT16);
    LOGI("Swapchain formats: colour 0x%llx, depth 0x%llx", (long long)colorFormat_,
         (long long)depthFormat_);

    for (uint32_t eye = 0; eye < viewCount_; ++eye) {
        Swapchain& swapchain = eyes_[eye];
        swapchain.width = static_cast<int32_t>(viewConfigs_[eye].recommendedImageRectWidth);
        swapchain.height = static_cast<int32_t>(viewConfigs_[eye].recommendedImageRectHeight);

        XrSwapchainCreateInfo createInfo{XR_TYPE_SWAPCHAIN_CREATE_INFO};
        createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT;
        createInfo.format = colorFormat_;
        // No multisampling for now: swapchain MSAA needs a resolve step.
        createInfo.sampleCount = 1;
        createInfo.width = swapchain.width;
        createInfo.height = swapchain.height;
        createInfo.faceCount = 1;
        createInfo.arraySize = 1;
        createInfo.mipCount = 1;

        const XrResult result = xrCreateSwapchain(session_, &createInfo, &swapchain.handle);
        if (XR_FAILED(result)) {
            LOGE("xrCreateSwapchain (eye %u) failed: %d", eye, static_cast<int>(result));
            return false;
        }

        uint32_t imageCount = 0;
        if (XR_FAILED(xrEnumerateSwapchainImages(swapchain.handle, 0, &imageCount, nullptr)) ||
            imageCount == 0) {
            LOGE("Swapchain has no images");
            return false;
        }
        std::vector<XrSwapchainImageOpenGLESKHR> images(imageCount);
        for (auto& image : images) {
            image.type = XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_ES_KHR;
            image.next = nullptr;
            image.image = 0;
        }
        if (XR_FAILED(xrEnumerateSwapchainImages(
                swapchain.handle, imageCount, &imageCount,
                reinterpret_cast<XrSwapchainImageBaseHeader*>(images.data())))) {
            LOGE("xrEnumerateSwapchainImages failed");
            return false;
        }

        swapchain.textures.clear();
        for (const auto& image : images) {
            swapchain.textures.push_back(static_cast<GLuint>(image.image));
        }
        LOGI("Eye %u swapchain: %dx%d, %u images", eye, swapchain.width, swapchain.height,
             imageCount);
    }
    return true;
}

void XrApp::destroySwapchains() {
    for (Swapchain& swapchain : eyes_) {
        if (swapchain.handle != XR_NULL_HANDLE) {
            xrDestroySwapchain(swapchain.handle);
            swapchain.handle = XR_NULL_HANDLE;
        }
        swapchain.textures.clear();
    }
}

void XrApp::pollEvents() {
    for (;;) {
        XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
        const XrResult result = xrPollEvent(instance_, &event);
        if (result == XR_EVENT_UNAVAILABLE) {
            break;
        }
        if (XR_FAILED(result)) {
            LOGE("xrPollEvent failed: %d", static_cast<int>(result));
            break;
        }

        switch (event.type) {
            case XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED:
                handleSessionStateChanged(
                    *reinterpret_cast<const XrEventDataSessionStateChanged*>(&event));
                break;

            case XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING:
                LOGE("OpenXR instance loss pending; exiting");
                exitRequested_ = true;
                break;

            case XR_TYPE_EVENT_DATA_INTERACTION_PROFILE_CHANGED:
                LOGI("Interaction profile changed");
                break;

            case XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING: {
                const auto& change = *reinterpret_cast<const XrEventDataReferenceSpaceChangePending*>(&event);
                LOGI("Reference space change pending: type=%d poseValid=%d", (int)change.referenceSpaceType, (int)change.poseValid);
                if (change.session == session_ && change.referenceSpaceType == referenceSpaceType_)
                    scanSpaceChanges_.push_back(change);
                break;
            }

            case XR_TYPE_EVENT_DATA_SPATIAL_ANCHOR_CREATE_COMPLETE_FB:
                scanWorldLock_.handle(*reinterpret_cast<const XrEventDataSpatialAnchorCreateCompleteFB*>(&event));
                break;

            case XR_TYPE_EVENT_DATA_BOUNDARY_VISIBILITY_CHANGED_META:
                scanBoundary_.handle(*reinterpret_cast<const XrEventDataBoundaryVisibilityChangedMETA*>(&event));
                break;

            case XR_TYPE_EVENT_DATA_SCENE_CAPTURE_COMPLETE_FB: {
                const auto& completed = *reinterpret_cast<const XrEventDataSceneCaptureCompleteFB*>(&event);
                if (sceneCapture_.handleComplete(completed) == SceneCapture::Completion::Success) {
                    // Defer until the system scan UI returns input focus and
                    // the updated model has had a short time to settle.
                    refreshRequested_ = true;
                    refreshAfter_ = 0;
                    if (meshDisplayMode_ == MeshDisplayMode::Hidden)
                        meshDisplayMode_ = MeshDisplayMode::Wireframe;
                    LOGI("New scene saved; refreshing after return to focused state");
                }
                break;
            }

            case XR_TYPE_EVENT_DATA_PASSTHROUGH_STATE_CHANGED_FB: {
                const auto* changed = reinterpret_cast<const XrEventDataPassthroughStateChangedFB*>(&event);
                passthrough_.handleStateChange(changed->flags);
                if (!passthrough_.active()) scanBoundary_.restore();
                if (!passthrough_.active() &&
                    (changed->flags & (XR_PASSTHROUGH_STATE_CHANGED_REINIT_REQUIRED_BIT_FB |
                                       XR_PASSTHROUGH_STATE_CHANGED_NON_RECOVERABLE_ERROR_BIT_FB |
                                       XR_PASSTHROUGH_STATE_CHANGED_RECOVERABLE_ERROR_BIT_FB)) != 0) {
                    wantPassthrough_ = false;
                    if (meshDisplayMode_ == MeshDisplayMode::Hidden)
                        meshDisplayMode_ = MeshDisplayMode::Wireframe;
                    LOGW("Passthrough interrupted; VR fallback. A can retry if supported.");
                }
                break;
            }

            case XR_TYPE_EVENT_DATA_SPACE_SAVE_COMPLETE_FB:
                scanWorldLock_.handleEvent(event);
                break;
            case XR_TYPE_EVENT_DATA_SPACE_QUERY_RESULTS_AVAILABLE_FB:
            case XR_TYPE_EVENT_DATA_SPACE_QUERY_COMPLETE_FB:
            case XR_TYPE_EVENT_DATA_SPACE_DISCOVERY_RESULTS_AVAILABLE_META:
            case XR_TYPE_EVENT_DATA_SPACE_DISCOVERY_COMPLETE_META:
            case XR_TYPE_EVENT_DATA_SPACE_SET_STATUS_COMPLETE_FB:
                scanWorldLock_.handleEvent(event);
                roomMesh_.handleEvent(event);
                break;

            default:
                break;
        }
    }
}

void XrApp::handleSessionStateChanged(const XrEventDataSessionStateChanged& stateChanged) {
    sessionState_ = stateChanged.state;
    if (sessionState_ != XR_SESSION_STATE_FOCUSED) {
        scanBoundary_.restore();
        liveScanner_.stop();
        // Require release before accepting a new trigger after regaining focus.
        rightTriggerLatched_ = true;
        leftClearLatched_ = true;
        leftTriggerSince_ = 0;bothTriggersSince_=0;
    }
    LOGI("Session state: %s", status());

    switch (stateChanged.state) {
        case XR_SESSION_STATE_READY: {
            if (session_ == XR_NULL_HANDLE || sessionRunning_) {
                break;
            }
            XrSessionBeginInfo beginInfo{XR_TYPE_SESSION_BEGIN_INFO};
            beginInfo.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
            const XrResult result = xrBeginSession(session_, &beginInfo);
            if (XR_FAILED(result)) {
                LOGE("xrBeginSession failed: %d", static_cast<int>(result));
                exitRequested_ = true;
                break;
            }
            sessionRunning_ = true;
            LOGI("Session running");
            break;
        }

        case XR_SESSION_STATE_STOPPING: {
            if (sessionRunning_) {
                passthrough_.setEnabled(false);
                sessionRunning_ = false;
                xrEndSession(session_);
                LOGI("Session stopped");
                if(exitSessionSent_)exitRequested_=true;
            }
            break;
        }

        case XR_SESSION_STATE_EXITING:
        case XR_SESSION_STATE_LOSS_PENDING:
            exitRequested_ = true;
            break;

        default:
            break;
    }
}

void XrApp::updateSceneMesh(XrTime displayTime) {
    if (!sessionRunning_) {
        return;
    }

    // Do not request room data while the OS capture flow is in progress.
    if (sessionState_ == XR_SESSION_STATE_FOCUSED && !sceneCapture_.pending()) {
        if (refreshRequested_) {
            if (refreshAfter_ == 0) refreshAfter_ = displayTime + 1000000000LL;
            if (displayTime >= refreshAfter_) {
                roomMesh_.restart();
                usingFallback_ = true;
                sceneMeshDirty_ = true;
                refreshRequested_ = false;
                refreshAfter_ = 0;
            }
        }
        if (!refreshRequested_ &&
            roomMesh_.tick(referenceSpace_, displayTime, &player_.headPose().position)) {
            sceneMeshDirty_ = true;
            LOGI("Room mesh updated: %s", roomMesh_.status());
        }
    }

    if (!sceneMeshDirty_) {
        return;
    }

    if (usingFallback_ && roomMesh_.hasRoomMesh()) {
        usingFallback_ = false;
        LOGI("Room scan found: replacing the fallback scene");
    }

    if (!roomMesh_.hasRoomMesh()) {
        // Still waiting for a scan: glowing grid floor plus a wireframe cube.
        const RoomMeshData fallback = BuildFallbackRoomMesh();
        renderer_.uploadMesh(fallback, sceneMesh_);
    } else {
        renderer_.uploadMesh(roomMesh_.mesh(), sceneMesh_);
    }
    sceneMeshDirty_ = false;
}

void XrApp::updateSceneCapture(XrTime displayTime) {
    if (sessionState_ != XR_SESSION_STATE_FOCUSED || !hasSubmittedFrame_) return;
    // B deliberately launches the OS scan UI. Y is an explicit recovery and
    // refresh command if a system scan was performed elsewhere or no event arrived.
    if (player_.scanPressed()) {
        liveScanner_.stop();
        showLiveScan_ = false;
        // Launch only after xrEndFrame; opening system UI in the middle of a
        // begun frame could interrupt its eye-image submission.
        captureLaunchRequested_ = true;
    } else if (player_.reloadPressed()) {
        liveScanner_.stop();
        showLiveScan_ = false;
        captureLaunchRequested_ = false;
        sceneCapture_.abandonPending();
        refreshRequested_ = true;
        refreshAfter_ = displayTime + 1000000000LL;
        LOGI("Y pressed: reloading saved room");
        if (meshDisplayMode_ == MeshDisplayMode::Hidden)
            meshDisplayMode_ = MeshDisplayMode::Wireframe;
    }
}

void XrApp::applyScanSpaceChanges(XrTime displayTime) {
    // Process only after the reference-space change actually takes effect.
    for (auto it = scanSpaceChanges_.begin(); it != scanSpaceChanges_.end();) {
        if (displayTime < it->changeTime) { ++it; continue; }
        if (scanWorldLock_.anchored()) {
            // The anchor pose is located every frame. Do not also transform
            // anchor-local vertices, regardless of the reference-space event.
            LOGI("LIVE SCAN reference changed; anchor-local points retained");
        } else if (scanWorldLock_.referenceFallback() && liveScanner_.cloud().size() > 0 && liveTrackingValid_) {
            if (it->poseValid) {
                liveScanner_.rebase(it->poseInPreviousSpace);
                renderer_.uploadPointCloud(liveScanner_.cloud().vertices(), livePoints_);
                renderer_.destroyMesh(liveSurface_);
                nextSurfaceUpload_=0;
                uploadedSurfaceRevision_=0;
                LOGI("LIVE SCAN re-aligned to changed reference space");
            } else {
                liveScanner_.stop();
                liveTrackingValid_ = false;
                LOGW("LIVE SCAN tracking origin changed without a known transform; clear points before restarting");
            }
        }
        it = scanSpaceChanges_.erase(it);
    }
}

void XrApp::updateLiveScan(XrTime displayTime) {
    if (sessionState_ != XR_SESSION_STATE_FOCUSED || !hasSubmittedFrame_) return;

    // The right index trigger starts/pauses/resumes the independent recording.
    // Leave the normal real-room capture button bindings unchanged.
    const float right = player_.right().trigger;
    // Both triggers deliberately held together returns to the 2D plan.
    // Give the gesture precedence over both the start and destructive clear.
    if(player_.left().trigger>.75f&&right>.75f) {
        leftTriggerSince_=0;rightTriggerLatched_=true;leftClearLatched_=true;
        if(!bothTriggersSince_)bothTriggersSince_=displayTime;
        if(displayTime-bothTriggersSince_>=2000000000LL&&!exitSessionSent_){
            liveScanner_.stop();liveScanner_.checkpoint();requestLauncher_=true;
        }
        return;
    }
    bothTriggersSince_=0;
    if (right < 0.35f) rightTriggerLatched_ = false;
    if (right > 0.75f && !rightTriggerLatched_) {
        rightTriggerLatched_ = true;
        if (liveScanner_.active()) {
            liveScanner_.stop();
        } else if (sceneCapture_.pending() || captureLaunchRequested_) {
            LOGW("Finish the system capture first, then use the live scan trigger");
        } else if (scanWorldLock_.restoring()) {
            showLiveScan_=true;LOGW("Saved anchor not localized. Return near the original scan or choose a new project in launcher.");
        } else if (!liveScanner_.available()) {
            LOGW("LIVE SCAN unavailable on this runtime");
        } else if (!liveTrackingValid_) {
            showLiveScan_ = true;
            LOGW("LIVE SCAN cannot append; hold the left trigger to clear");
        } else {
            // Keep the real world visible while the user walks and captures.
            if (!passthrough_.active() && passthrough_.available()) {
                wantPassthrough_ = true;
                if (!passthrough_.setEnabled(true)) wantPassthrough_ = false;
            }
            if (passthrough_.active() && liveScanner_.start()) {
                showLiveScan_ = true;
                LOGI("LIVE SCAN selected: right trigger pauses/resumes, hold left trigger 2 sec to clear");
            } else {
                LOGW("LIVE SCAN start failed; keeping current viewer");
            }
        }
    }

    // Clear only after a deliberate two-second hold, not an accidental tap.
    if (showLiveScan_) {
        const float left = player_.left().trigger;
        if (left < 0.35f) {
            leftTriggerSince_ = 0;
            leftClearLatched_ = false;
        } else if (left > 0.75f && !leftClearLatched_) {
            if (leftTriggerSince_ == 0) leftTriggerSince_ = displayTime;
            if (displayTime - leftTriggerSince_ >= 2000000000LL) {
                leftClearLatched_ = true;
                liveScanner_.clear();
                scanBoundary_.restore();
                scanWorldLock_.clearProject();
                liveTrackingValid_ = true;
                renderer_.uploadPointCloud(liveScanner_.cloud().vertices(), livePoints_);
                renderer_.destroyMesh(liveSurface_);
                nextSurfaceUpload_=0;
                uploadedSurfaceRevision_=0;
                LOGI("LIVE SCAN and live surface cleared by user");
            }
        } else if (!leftClearLatched_) {
            leftTriggerSince_ = 0;
        }
    }
    if (!passthrough_.active() && liveScanner_.active())
        liveScanner_.stop();

    if (showLiveScan_ && liveTrackingValid_ && liveScanner_.active()) {
        scanWorldLock_.begin(referenceSpace_, displayTime, player_.headPose().position);
        // Don't capture until the selected anchor is locatable. The fallback
        // is chosen only before capture starts and never mixed with anchor data.
        if (scanWorldLock_.usable() &&
            liveScanner_.sample(referenceSpace_, displayTime,
                scanWorldLock_.anchored() ? &scanWorldLock_.anchorFromReference() : nullptr))
            renderer_.uploadPointCloud(liveScanner_.cloud().vertices(), livePoints_);
    }
    if (showLiveScan_ && liveTrackingValid_) updateLiveSurface(displayTime);
}

void XrApp::updateLiveSurface(XrTime displayTime) {
    const auto surface=liveScanner_.surfaceSnapshot();
    if (!surface || surface->revision==uploadedSurfaceRevision_ || displayTime<nextSurfaceUpload_) return;
    // Immutable worker result; no meshing or plane analysis on the XR thread.
    renderer_.uploadLiveMesh(surface->mesh,liveSurface_);
    uploadedSurfaceRevision_=surface->revision;
    nextSurfaceUpload_=displayTime+1000000000LL;
    LOGI("LIVE MESH uploaded: %zu triangles",surface->triangleCount());
}

void XrApp::updateDisplayMode() {
    if (sessionState_ != XR_SESSION_STATE_FOCUSED) return;

    if (player_.passthroughPressed()) {
        if (!passthrough_.available()) {
            LOGW("A pressed: passthrough is not available");
        } else {
            wantPassthrough_ = !wantPassthrough_;
        }
    }
    // Start only after a stereo frame has already proven the ordinary VR path.
    if (hasSubmittedFrame_ && wantPassthrough_ != passthrough_.active()) {
        if (!wantPassthrough_) scanBoundary_.restore();
        if (!passthrough_.setEnabled(wantPassthrough_)) {
            LOGW("Passthrough start failed; keeping VR. Press A to retry.");
            wantPassthrough_ = false;
        }
    }
    if (player_.displayModePressed() && showLiveScan_) {
        switch (liveView_) {
            case LiveView::Wireframe: liveView_=LiveView::Solid; break;
            case LiveView::Solid: liveView_=LiveView::Both; break;
            case LiveView::Both: liveView_=LiveView::Points; break;
            case LiveView::Points: liveView_=LiveView::Wireframe; break;
        }
        const char* name=liveView_==LiveView::Wireframe?"Wireframe":
            liveView_==LiveView::Solid?"Solid":liveView_==LiveView::Both?"Solid + Wireframe":"Original Points";
        LOGI("LIVE MESH display: %s",name);
    } else if (player_.displayModePressed()) {
        switch (meshDisplayMode_) {
            case MeshDisplayMode::Wireframe: meshDisplayMode_ = MeshDisplayMode::Solid; break;
            case MeshDisplayMode::Solid: meshDisplayMode_ = MeshDisplayMode::Both; break;
            case MeshDisplayMode::Both:
                meshDisplayMode_ = passthrough_.active() ? MeshDisplayMode::Hidden : MeshDisplayMode::Wireframe;
                break;
            case MeshDisplayMode::Hidden: meshDisplayMode_ = MeshDisplayMode::Wireframe; break;
        }
        const char* mode = meshDisplayMode_ == MeshDisplayMode::Wireframe ? "Wireframe"
            : meshDisplayMode_ == MeshDisplayMode::Solid ? "Solid"
            : meshDisplayMode_ == MeshDisplayMode::Both ? "Both" : "Room only";
        LOGI("Mesh display: %s", mode);
    }
    if (!passthrough_.active() && meshDisplayMode_ == MeshDisplayMode::Hidden)
        meshDisplayMode_ = MeshDisplayMode::Wireframe;
}

void XrApp::renderFrame() {
    // Wait/begin/end frames in every running session state. Skip actual
    // drawing when the runtime returns shouldRender == XR_FALSE.
    if (!shouldRunFrameLoop()) {
        return;
    }

    const auto frameStart = std::chrono::steady_clock::now();

    static int frameCount = 0;
    ++frameCount;
    if (frameCount == 1 || frameCount % 120 == 0) {
        LOGI("Frame %d, session %s", frameCount, status());
    }

    XrFrameWaitInfo waitInfo{XR_TYPE_FRAME_WAIT_INFO};
    XrFrameState frameState{XR_TYPE_FRAME_STATE};
    const XrResult waitResult = xrWaitFrame(session_, &waitInfo, &frameState);
    if (XR_FAILED(waitResult)) {
        LOGE("xrWaitFrame failed: %d", static_cast<int>(waitResult));
        return;
    }

    XrFrameBeginInfo beginInfo{XR_TYPE_FRAME_BEGIN_INFO};
    if (XR_FAILED(xrBeginFrame(session_, &beginInfo))) {
        return;
    }

    lastDisplayTime_ = frameState.predictedDisplayTime;

    std::vector<XrCompositionLayerProjectionView> projectionViews(viewCount_);
    XrCompositionLayerProjection projectionLayer{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    XrCompositionLayerPassthroughFB passthroughLayer{XR_TYPE_COMPOSITION_LAYER_PASSTHROUGH_FB};
    const XrCompositionLayerBaseHeader* layers[2] = {};
    uint32_t layerCount = 0;
    bool submitted = false;

    if (frameState.shouldRender == XR_TRUE && viewCount_ > 0) {
        std::vector<XrView> views(viewCount_, {XR_TYPE_VIEW});
        XrViewLocateInfo locateInfo{XR_TYPE_VIEW_LOCATE_INFO};
        locateInfo.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
        locateInfo.displayTime = frameState.predictedDisplayTime;
        locateInfo.space = referenceSpace_;

        XrViewState viewState{XR_TYPE_VIEW_STATE};
        uint32_t locatedCount = 0;
        const XrResult locateResult =
            xrLocateViews(session_, &locateInfo, &viewState, viewCount_, &locatedCount,
                          views.data());

        const bool posesValid =
            XR_SUCCEEDED(locateResult) && locatedCount == viewCount_ &&
            (viewState.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) != 0 &&
            (viewState.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) != 0;

        if (posesValid) {
            applyScanSpaceChanges(frameState.predictedDisplayTime);
            if(sessionState_==XR_SESSION_STATE_FOCUSED) {
                scanWorldLock_.locate(referenceSpace_, frameState.predictedDisplayTime);
                scanWorldLock_.writeHead(views[0].pose.position,frameState.predictedDisplayTime);
            }
            player_.setHeadPose(views[0].pose);
            player_.sync(frameState.predictedDisplayTime);
            updateDisplayMode();
            updateSceneCapture(frameState.predictedDisplayTime);
            // B/Y have precedence over simultaneous analog trigger input.
            if (!player_.scanPressed() && !player_.reloadPressed())
                updateLiveScan(frameState.predictedDisplayTime);
            if (!showLiveScan_) updateSceneMesh(frameState.predictedDisplayTime);

            const float timeSeconds =
                static_cast<float>(frameState.predictedDisplayTime) * 1e-9f;

            uint32_t completedEyes = 0;
            for (uint32_t eye = 0; eye < viewCount_; ++eye) {
                Swapchain& swapchain = eyes_[eye];
                if (swapchain.handle == XR_NULL_HANDLE || swapchain.textures.empty()) {
                    continue;
                }

                XrSwapchainImageAcquireInfo acquireInfo{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
                uint32_t imageIndex = 0;
                if (XR_FAILED(xrAcquireSwapchainImage(swapchain.handle, &acquireInfo,
                                                      &imageIndex))) {
                    continue;
                }

                XrSwapchainImageWaitInfo imageWaitInfo{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
                imageWaitInfo.timeout = XR_INFINITE_DURATION;
                if (XR_FAILED(xrWaitSwapchainImage(swapchain.handle, &imageWaitInfo))) {
                    XrSwapchainImageReleaseInfo releaseInfo{
                        XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
                    xrReleaseSwapchainImage(swapchain.handle, &releaseInfo);
                    continue;
                }

                const Mat4 view = Mat4ViewFromPose(views[eye].pose);
                const Mat4 projection = Mat4Perspective(views[eye].fov, 0.05f, 100.0f);
                Mat4 viewProjection = Mat4Multiply(projection, view);
                if (showLiveScan_ && scanWorldLock_.located())
                    viewProjection = Mat4Multiply(viewProjection, scanWorldLock_.referenceFromAnchor());

                // Live geometry is anchored exactly like the proven V0.15
                // point cloud. X switches between the original data and the
                // reconstructed surface. Until faces exist, show raw points.
                if (showLiveScan_) {
                    const bool useSurface=liveView_!=LiveView::Points && liveSurface_.triangleIndexCount>0;
                    const MeshDisplayMode mode=!liveTrackingValid_ || !scanWorldLock_.usable()
                        ? MeshDisplayMode::Hidden
                        : !useSurface || liveView_==LiveView::Wireframe ? MeshDisplayMode::Wireframe
                        : liveView_==LiveView::Solid ? MeshDisplayMode::Solid : MeshDisplayMode::Both;
                    const GpuMesh& geometry=useSurface?liveSurface_:livePoints_;
                    renderer_.drawEye(swapchain.textures[imageIndex],swapchain.width,
                          swapchain.height,geometry,viewProjection.m,0.0f,
                          mode,passthrough_.active());
                } else {
                    const MeshDisplayMode mode=passthrough_.active() &&
                        (usingFallback_ || sceneCapture_.pending() || refreshRequested_)
                        ? MeshDisplayMode::Hidden : meshDisplayMode_;
                    renderer_.drawEye(swapchain.textures[imageIndex],swapchain.width,
                        swapchain.height,sceneMesh_,viewProjection.m,timeSeconds,
                        mode,passthrough_.active());
                }

                XrSwapchainImageReleaseInfo releaseInfo{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
                if (XR_FAILED(xrReleaseSwapchainImage(swapchain.handle, &releaseInfo))) {
                    continue;
                }
                ++completedEyes;

                XrCompositionLayerProjectionView& projectionView = projectionViews[eye];
                projectionView = XrCompositionLayerProjectionView{
                    XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW};
                projectionView.pose = views[eye].pose;
                projectionView.fov = views[eye].fov;
                projectionView.subImage.swapchain = swapchain.handle;
                projectionView.subImage.imageRect.offset.x = 0;
                projectionView.subImage.imageRect.offset.y = 0;
                projectionView.subImage.imageRect.extent.width = swapchain.width;
                projectionView.subImage.imageRect.extent.height = swapchain.height;
                projectionView.subImage.imageArrayIndex = 0;
            }

            projectionLayer.space = referenceSpace_;
            projectionLayer.viewCount = viewCount_;
            projectionLayer.views = projectionViews.data();
            submitted = completedEyes == viewCount_;
        }
    }

    // Passthrough is the background layer, followed by the premultiplied eye
    // textures. Submit the background even if head tracking is temporarily lost.
    if (frameState.shouldRender == XR_TRUE && passthrough_.active()) {
        passthroughLayer.layerHandle = passthrough_.layer();
        passthroughLayer.space = XR_NULL_HANDLE;
        passthroughLayer.flags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
        layers[layerCount++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&passthroughLayer);
        projectionLayer.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
    }
    if (submitted)
        layers[layerCount++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projectionLayer);

    XrFrameEndInfo endInfo{XR_TYPE_FRAME_END_INFO};
    endInfo.displayTime = frameState.predictedDisplayTime;
    endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    endInfo.layerCount = layerCount;
    endInfo.layers = layerCount ? layers : nullptr;
    const XrResult endResult = xrEndFrame(session_, &endInfo);
    if (XR_FAILED(endResult)) {
        LOGE("xrEndFrame failed: %d", static_cast<int>(endResult));
        if (passthrough_.active()) {
            scanBoundary_.restore();
            liveScanner_.stop();
            LOGW("Compositing with passthrough failed; reverting to VR");
            passthrough_.setEnabled(false);
            wantPassthrough_ = false;
            if (meshDisplayMode_ == MeshDisplayMode::Hidden)
                meshDisplayMode_ = MeshDisplayMode::Wireframe;
        }
    } else if (submitted && !hasSubmittedFrame_) {
        hasSubmittedFrame_ = true;
        LOGI("First stereo frame submitted successfully");
    }

    // Contextual boundary request only after successfully submitting a real
    // passthrough scan frame; never when fully immersive or tracking is invalid.
    const bool boundaryEligible = endResult == XR_SUCCESS && submitted &&
        sessionState_ == XR_SESSION_STATE_FOCUSED && passthrough_.active() &&
        showLiveScan_ && liveTrackingValid_ && scanWorldLock_.located() &&
        !captureLaunchRequested_ && !sceneCapture_.pending();
    scanBoundary_.update(boundaryEligible, frameState.predictedDisplayTime);

    if(requestLauncher_&&!exitSessionSent_) {
        requestLauncher_=false;exitSessionSent_=true;scanBoundary_.restore();
        const auto result=xrRequestExitSession(session_);
        LOGI("Return to plan requested: %d",(int)result);
        if(XR_FAILED(result))exitRequested_=true;
    }
    if (captureLaunchRequested_ && sessionState_ == XR_SESSION_STATE_FOCUSED &&
        XR_SUCCEEDED(endResult) && submitted) {
        captureLaunchRequested_ = false;
        sceneCapture_.request();
    }

    // A single slow frame is normal. A frame that takes seconds means the
    // compositor is not answering, and the log should say so.
    const auto frameMilliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
                                       std::chrono::steady_clock::now() - frameStart)
                                       .count();
    if (frameMilliseconds > 1000) {
        LOGW("Slow frame: %lld ms", static_cast<long long>(frameMilliseconds));
    }
}

