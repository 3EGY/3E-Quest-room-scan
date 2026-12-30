#include "LiveDepthScanner.h"
#include "Log.h"

namespace {
constexpr int kReadSize = 96; // tested prototype: 96x96, left-eye layer only
constexpr XrDuration kSampleInterval = 250000000LL; // max 4 samples/s
constexpr float kDepthPackingMax = 16777215.0f;

const char* kVertex = R"(#version 300 es
void main() {
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
})";
// RGBA8 target avoids relying on optional float-render-target extensions.
// Read the environment texture (one array layer) and pack its window-depth
// value into RGB. Normalized depth is decoded into meters on the CPU.
const char* kFragment = R"(#version 300 es
precision highp float;
precision highp int;
uniform highp sampler2DArray uDepth;
uniform int uEye;
out vec4 color;
void main() {
    ivec2 sz = textureSize(uDepth, 0).xy;
    vec2 uv = gl_FragCoord.xy / 96.0;
    ivec2 p = clamp(ivec2(uv * vec2(sz)), ivec2(0), sz - ivec2(1));
    float d = texelFetch(uDepth, ivec3(p,uEye),0).r;
    if (!(d >= 0.0 && d < 1.0)) { color = vec4(1.0); return; }
    uint n = uint(clamp(d * 16777215.0, 0.0, 16777215.0));
    color = vec4(float(n & 255u), float((n >> 8u) & 255u),
                 float((n >> 16u) & 255u), 255.0) / 255.0;
})";

GLuint Compile(GLenum type, const char* src) {
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &src, nullptr);
    glCompileShader(shader);
    GLint ok = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        char info[512]{};
        glGetShaderInfoLog(shader, sizeof(info), nullptr, info);
        LOGW("Live depth pack shader compile failed: %s", info);
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}
} // namespace

bool LiveDepthScanner::initialize(XrInstance instance, XrSystemId system, XrSession session,
                                  bool extensionEnabled) {
    session_ = session;
    if (!extensionEnabled) {
        LOGW("Live scan unavailable: XR_META_environment_depth not advertised");
        return false;
    }
    XrSystemEnvironmentDepthPropertiesMETA caps{XR_TYPE_SYSTEM_ENVIRONMENT_DEPTH_PROPERTIES_META};
    XrSystemProperties props{XR_TYPE_SYSTEM_PROPERTIES, &caps};
    const XrResult sys = xrGetSystemProperties(instance, system, &props);
    if (XR_FAILED(sys) || !caps.supportsEnvironmentDepth) {
        LOGW("Live scan unavailable: depth system property result=%d supported=%d",
             (int)sys, (int)caps.supportsEnvironmentDepth);
        return false;
    }
    auto load = [instance](const char* name, PFN_xrVoidFunction* out) {
        XrResult result = xrGetInstanceProcAddr(instance, name, out);
        if (XR_FAILED(result) || !*out) {
            LOGW("Depth function unavailable: %s (%d)", name, (int)result);
            return false;
        }
        return true;
    };
    available_ =
        load("xrCreateEnvironmentDepthProviderMETA", reinterpret_cast<PFN_xrVoidFunction*>(&createProvider_)) &&
        load("xrDestroyEnvironmentDepthProviderMETA", reinterpret_cast<PFN_xrVoidFunction*>(&destroyProvider_)) &&
        load("xrStartEnvironmentDepthProviderMETA", reinterpret_cast<PFN_xrVoidFunction*>(&startProvider_)) &&
        load("xrStopEnvironmentDepthProviderMETA", reinterpret_cast<PFN_xrVoidFunction*>(&stopProvider_)) &&
        load("xrCreateEnvironmentDepthSwapchainMETA", reinterpret_cast<PFN_xrVoidFunction*>(&createSwapchain_)) &&
        load("xrDestroyEnvironmentDepthSwapchainMETA", reinterpret_cast<PFN_xrVoidFunction*>(&destroySwapchain_)) &&
        load("xrEnumerateEnvironmentDepthSwapchainImagesMETA", reinterpret_cast<PFN_xrVoidFunction*>(&enumerate_)) &&
        load("xrGetEnvironmentDepthSwapchainStateMETA", reinterpret_cast<PFN_xrVoidFunction*>(&getSwapchainState_)) &&
        load("xrAcquireEnvironmentDepthImageMETA", reinterpret_cast<PFN_xrVoidFunction*>(&acquire_));
    handRemoval_ = caps.supportsHandRemoval && available_ &&
        load("xrSetEnvironmentDepthHandRemovalMETA", reinterpret_cast<PFN_xrVoidFunction*>(&removeHands_));
    LOGI("Live depth scanner support=%d, hand removal=%d", (int)available_, (int)handRemoval_);
    return available_;
}

bool LiveDepthScanner::prepareGpu() {
    if (packProgram_ != 0) return true;
    GLuint vs = Compile(GL_VERTEX_SHADER, kVertex), fs = Compile(GL_FRAGMENT_SHADER, kFragment);
    if (!vs || !fs) {
        if (vs) glDeleteShader(vs);
        if (fs) glDeleteShader(fs);
        return false;
    }
    packProgram_ = glCreateProgram();
    glAttachShader(packProgram_, vs);
    glAttachShader(packProgram_, fs);
    glLinkProgram(packProgram_);
    glDeleteShader(vs); glDeleteShader(fs);
    GLint ok = GL_FALSE;
    glGetProgramiv(packProgram_, GL_LINK_STATUS, &ok);
    if (!ok) {
        char info[512]{};
        glGetProgramInfoLog(packProgram_, sizeof(info), nullptr, info);
        LOGW("Live depth pack shader link failed: %s", info);
        destroyGpu();
        return false;
    }
    depthLocation_ = glGetUniformLocation(packProgram_, "uDepth");
    eyeLocation_ = glGetUniformLocation(packProgram_, "uEye");
    glGenVertexArrays(1, &packVao_);
    glGenTextures(1, &packTexture_);
    glBindTexture(GL_TEXTURE_2D, packTexture_);
    glTexStorage2D(GL_TEXTURE_2D, 1, GL_RGBA8, kReadSize, kReadSize);
    glGenFramebuffers(1, &packFbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, packFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, packTexture_, 0);
    bool complete = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glGenSamplers(1, &sampler_);
    glSamplerParameteri(sampler_, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glSamplerParameteri(sampler_, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glSamplerParameteri(sampler_, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glSamplerParameteri(sampler_, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(sampler_, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    if (!complete || glGetError() != GL_NO_ERROR) {
        LOGW("Live depth staging framebuffer unavailable");
        destroyGpu();
        return false;
    }
    packed_.resize(kReadSize * kReadSize * 4);
    return true;
}

bool LiveDepthScanner::prepareProvider() {
    if (provider_ != XR_NULL_HANDLE && swapchain_ != XR_NULL_HANDLE) return true;
    XrEnvironmentDepthProviderCreateInfoMETA info{XR_TYPE_ENVIRONMENT_DEPTH_PROVIDER_CREATE_INFO_META};
    XrResult result = createProvider_(session_, &info, &provider_);
    if (XR_FAILED(result)) {
        LOGW("Create depth provider failed: %d (check Spatial Data permission)", (int)result);
        destroyProvider();
        return false;
    }
    XrEnvironmentDepthSwapchainCreateInfoMETA sci{XR_TYPE_ENVIRONMENT_DEPTH_SWAPCHAIN_CREATE_INFO_META};
    result = createSwapchain_(provider_, &sci, &swapchain_);
    if (XR_FAILED(result)) {
        LOGW("Create depth swapchain failed: %d", (int)result);
        destroyProvider();
        return false;
    }
    uint32_t count = 0;
    result = enumerate_(swapchain_, 0, &count, nullptr);
    if (XR_FAILED(result) || !count) {
        LOGW("Depth swapchain images unavailable: %d", (int)result);
        destroyProvider();
        return false;
    }
    std::vector<XrSwapchainImageOpenGLESKHR> images(count, {XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_ES_KHR});
    result = enumerate_(swapchain_, count, &count,
        reinterpret_cast<XrSwapchainImageBaseHeader*>(images.data()));
    if (XR_FAILED(result) || count > images.size() || count == 0) {
        LOGW("Enumerate depth images failed: %d", (int)result);
        destroyProvider();
        return false;
    }
    for (uint32_t i = 0; i < count; ++i) textures_.push_back(images[i].image);
    XrEnvironmentDepthSwapchainStateMETA state{XR_TYPE_ENVIRONMENT_DEPTH_SWAPCHAIN_STATE_META};
    result = getSwapchainState_(swapchain_, &state);
    if (XR_SUCCEEDED(result))
        LOGI("Depth swapchain: %ux%u; %u images", state.width, state.height, count);
    return true;
}

bool LiveDepthScanner::start() {
    if (running_) return true;
    if (!available_ || full()) return false;
    if (!prepareGpu() || !prepareProvider()) return false;
    const XrResult result = startProvider_(provider_);
    if (XR_FAILED(result)) {
        LOGW("Start depth provider failed: %d", (int)result);
        destroyProvider();
        return false;
    }
    running_ = true;
    nextSample_ = 0;
    failures_ = 0;
    if (handRemoval_) {
        XrEnvironmentDepthHandRemovalSetInfoMETA set{XR_TYPE_ENVIRONMENT_DEPTH_HAND_REMOVAL_SET_INFO_META};
        set.enabled = XR_TRUE;
        const XrResult removal = removeHands_(provider_, &set);
        LOGI("Depth hand removal: %d", (int)removal);
    }
    LOGI("LIVE SCAN depth provider started/resumed (no Scene Capture)");
    return true;
}

void LiveDepthScanner::stop() {
    if (!running_) return;
    running_ = false;
    const XrResult result = stopProvider_(provider_);
    LOGI("LIVE SCAN depth provider paused, stop=%d", (int)result);
    if (XR_FAILED(result)) destroyProvider();
}

void LiveDepthScanner::destroyProvider() {
    if (running_) {
        running_ = false;
        stopProvider_(provider_);
    }
    if (swapchain_ != XR_NULL_HANDLE && destroySwapchain_) {
        destroySwapchain_(swapchain_);
        swapchain_ = XR_NULL_HANDLE;
    }
    if (provider_ != XR_NULL_HANDLE && destroyProvider_) {
        destroyProvider_(provider_);
        provider_ = XR_NULL_HANDLE;
    }
    textures_.clear(); // Runtime owns these images. Never glDeleteTextures them.
}

void LiveDepthScanner::destroyGpu() {
    if (packFbo_) glDeleteFramebuffers(1, &packFbo_);
    if (packTexture_) glDeleteTextures(1, &packTexture_);
    if (sampler_) glDeleteSamplers(1, &sampler_);
    if (packVao_) glDeleteVertexArrays(1, &packVao_);
    if (packProgram_) glDeleteProgram(packProgram_);
    packFbo_ = packTexture_ = sampler_ = packVao_ = packProgram_ = 0;
}

void LiveDepthScanner::shutdown() {
    stop();
    destroyProvider();
    destroyGpu();
    cloud_.clear();
    available_ = false;
    session_ = XR_NULL_HANDLE;
}

bool LiveDepthScanner::readTexture(GLuint texture, int eye) {
    const bool dither = glIsEnabled(GL_DITHER) == GL_TRUE;
    glBindFramebuffer(GL_FRAMEBUFFER, packFbo_);
    glViewport(0, 0, kReadSize, kReadSize);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_DITHER);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glUseProgram(packProgram_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D_ARRAY, texture);
    glBindSampler(0, sampler_);
    glUniform1i(depthLocation_, 0);
    glUniform1i(eyeLocation_, eye);
    glBindVertexArray(packVao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glReadPixels(0, 0, kReadSize, kReadSize, GL_RGBA, GL_UNSIGNED_BYTE, packed_.data());
    const GLenum error = glGetError();
    glBindVertexArray(0);
    glBindSampler(0, 0);
    glBindTexture(GL_TEXTURE_2D_ARRAY, 0);
    glUseProgram(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (dither) glEnable(GL_DITHER);
    if (error != GL_NO_ERROR) {
        if (++failures_ == 1 || failures_ % 20 == 0)
            LOGW("Live depth readback GL error: 0x%x", error);
        return false;
    }
    return true;
}

bool LiveDepthScanner::sample(XrSpace space, XrTime displayTime, const Mat4* cloudFromReference) {
    return sampleInto(space, displayTime, cloud_, cloudFromReference,
                      ScanPointCloud::kMaxPoints - cloud_.size(), 0.0f);
}

bool LiveDepthScanner::sampleInto(XrSpace space, XrTime displayTime, ScanPointCloud& target,
                                  const Mat4* cloudFromReference, size_t maxNewPoints,
                                  float maxAnchorRadius) {
    if (!running_ || target.full() || maxNewPoints == 0 || displayTime < nextSample_) return false;
    nextSample_ = displayTime + kSampleInterval;
    XrEnvironmentDepthImageAcquireInfoMETA info{XR_TYPE_ENVIRONMENT_DEPTH_IMAGE_ACQUIRE_INFO_META};
    info.space = space;
    info.displayTime = displayTime;
    XrEnvironmentDepthImageMETA image{XR_TYPE_ENVIRONMENT_DEPTH_IMAGE_META};
    // Both nested output structures require their own type/next headers,
    // even though point reconstruction currently uses only the left eye.
    for (auto& view : image.views) {
        view.type = XR_TYPE_ENVIRONMENT_DEPTH_IMAGE_VIEW_META;
        view.next = nullptr;
    }
    const XrResult result = acquire_(provider_, &info, &image);
    // XR_ENVIRONMENT_DEPTH_NOT_AVAILABLE_META is a positive status, not data!
    if (result != XR_SUCCESS) {
        if (++failures_ == 1 || failures_ % 20 == 0) {
            const char* reason = result == XR_ENVIRONMENT_DEPTH_NOT_AVAILABLE_META
                ? "XR_ENVIRONMENT_DEPTH_NOT_AVAILABLE_META"
                : result == XR_ERROR_VALIDATION_FAILURE
                    ? "XR_ERROR_VALIDATION_FAILURE" : "unexpected result";
            LOGW("Live depth acquire: %s (%d)", reason, (int)result);
        }
        return false;
    }
    if (image.swapchainIndex >= textures_.size()) {
        if (++failures_ == 1 || failures_ % 20 == 0)
            LOGW("Live depth invalid swapchain index: %u (count=%zu)", image.swapchainIndex, textures_.size());
        return false;
    }
    if (!readTexture(textures_[image.swapchainIndex], 0)) return false;
    const size_t before = target.size();
    const auto room = [&]() {
        return !target.full() && target.size() - before < maxNewPoints;
    };
    const auto& view = image.views[0];
    // Camera pose and FOV are from the depth image, not the newer display-eye pose.
    for (int y = 0; y < kReadSize && room(); ++y) {
        for (int x = 0; x < kReadSize && room(); ++x) {
            const size_t i = (y * kReadSize + x) * 4;
            const uint32_t n = uint32_t(packed_[i]) |
                (uint32_t(packed_[i+1]) << 8u) | (uint32_t(packed_[i+2]) << 16u);
            XrVector3f p{};
            if (DecodeDepthPoint(static_cast<float>(n) / kDepthPackingMax,
                    (x + 0.5f) / kReadSize, (y + 0.5f) / kReadSize,
                    image.nearZ, image.farZ, view.fov, view.pose, p)) {
                if (cloudFromReference) {
                    const float* m = cloudFromReference->m;
                    p = {m[0]*p.x + m[4]*p.y + m[8]*p.z + m[12],
                         m[1]*p.x + m[5]*p.y + m[9]*p.z + m[13],
                         m[2]*p.x + m[6]*p.y + m[10]*p.z + m[14]};
                }
                if (maxAnchorRadius > 0.0f &&
                    p.x*p.x + p.y*p.y + p.z*p.z > maxAnchorRadius*maxAnchorRadius)
                    continue; // Do not tie faraway geometry to this local anchor.
                target.add(p);
            }
        }
    }
    if (++sampleCount_ == 1 || sampleCount_ % 8 == 0)
        LOGI("LIVE SCAN sample=%u added=%zu chunkPoints=%zu near=%g far=%g",
             sampleCount_, target.size() - before, target.size(), image.nearZ, image.farZ);
    return target.size() != before;
}
