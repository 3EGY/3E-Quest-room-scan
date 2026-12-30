#pragma once

#include <algorithm>
#include <memory>
#include <vector>
#include "ScanWorldLock.h"
#include "ScanPointCloud.h"
#include "LiveDepthScanner.h"
#include "Renderer.h"

// Session-local submaps: independent Meta spatial anchors, immutable local
// point coordinates, and separate GPU buffers. Overlap is intentional for now;
// this is not a globally fused mesh or a persisted map.
class MultiAnchorMap {
public:
    static constexpr size_t kMaxChunks = 16;
    static constexpr size_t kMaxPointsPerChunk = 90000;
    static constexpr size_t kMaxTotalPoints = 600000;
    static constexpr float kNewAnchorDistance = 2.5f;
    static constexpr float kCaptureRadius = 4.0f;
    static constexpr float kDrawDistance = 10.0f;
    static constexpr size_t kMaxRetired = 8;

    struct Chunk {
        size_t id = 0;
        std::unique_ptr<ScanWorldLock> lock;
        ScanPointCloud cloud;
        GpuMesh gpu;
        bool budgetLogged = false;
    };

    void initialize(XrInstance instance, XrSystemId system, XrSession session, bool enabled) {
        instance_ = instance; system_ = system; session_ = session; enabled_ = enabled;
        LOGI("LIVE MAP multi-anchor: chunks=%zu, points=%zu, spacing=%.1fm",
             kMaxChunks, kMaxTotalPoints, kNewAnchorDistance);
    }

    void handle(const XrEventDataSpatialAnchorCreateCompleteFB& event) {
        for (auto& c : chunks_) c->lock->handle(event);
        for (auto& lock : retired_) lock->handle(event);
        pruneRetired();
    }

    void locate(XrSpace reference, XrTime time, Renderer& renderer) {
        for (auto& c : chunks_) c->lock->locate(reference, time);
        if (!pending_) return;
        if (pending_->lock->located()) {
            LOGI("LIVE MAP chunk %zu anchored; %zu chunks", pending_->id, chunks_.size());
            pending_ = nullptr;
        } else if (pending_->lock->referenceFallback()) {
            if (chunks_.size() == 1) {
                // Preserve V0.15's single reference-space fallback only if the
                // first anchor failed. Never mix such data with anchored chunks.
                LOGW("LIVE MAP initial anchor unavailable; single-space fallback");
                pending_ = nullptr;
            } else {
                LOGW("LIVE MAP secondary anchor failed; retaining existing chunks");
                auto* failed = pending_;
                pending_ = nullptr;
                eraseChunk(failed, renderer);
                retryAt_ = time + 5000000000LL;
            }
        }
    }

    bool referenceFallback() const {
        return chunks_.size() == 1 && chunks_.front()->lock->referenceFallback();
    }
    bool anyLocated() const {
        for (const auto& c : chunks_) if (c->lock->located()) return true;
        return false;
    }
    bool hasAnchors() const {
        for (const auto& c : chunks_) if (c->lock->anchored()) return true;
        return false;
    }
    size_t totalPoints() const {
        size_t n = 0;
        for (const auto& c : chunks_) n += c->cloud.size();
        return n;
    }
    size_t chunkCount() const { return chunks_.size(); }
    bool full() const {
        return referenceFallback() ? chunks_.front()->cloud.full() : totalPoints() >= kMaxTotalPoints;
    }

    void rebaseFallback(const XrPosef& pose, Renderer& renderer) {
        if (!referenceFallback()) return;
        auto& c = *chunks_.front();
        c.cloud.rebase(pose);
        renderer.uploadPointCloud(c.cloud.vertices(), c.gpu);
    }

    // Select previous nearby chunk or request the next anchor while walking.
    // Selection is based on freshly located anchors, never a cached STAGE pose.
    // Capture is suspended during anchor creation if the old one is out of range.
    Chunk* choose(XrSpace reference, XrTime time, const XrVector3f& head) {
        if (full()) return nullptr;
        if (referenceFallback() && !pending_) return setActive(chunks_.front().get());
        Chunk* nearest = nullptr;
        float nearestD2 = 1e30f;
        for (auto& c : chunks_) {
            if (!c->lock->located()) continue;
            const float d2 = distanceSquared(*c, head);
            if (d2 < nearestD2) { nearestD2 = d2; nearest = c.get(); }
        }
        if (nearest) noLocatedSince_ = 0;

        constexpr float threshold2 = kNewAnchorDistance*kNewAnchorDistance;
        // Hysteresis: stay with the active chunk while it is still nearby.
        if (active_ && active_->lock->located() && distanceSquared(*active_, head) <= threshold2)
            return active_;
        if (nearest && nearestD2 <= threshold2)
            return setActive(nearest);

        // A relocalization gap should not immediately spawn duplicate anchors.
        // If all old anchors remain unavailable in a new area, allow another
        // independent anchor after two seconds of valid tracking.
        bool allowRequest = true;
        if (!nearest && !chunks_.empty()) {
            if (noLocatedSince_ == 0) noLocatedSince_ = time;
            allowRequest = time - noLocatedSince_ >= 2000000000LL;
        }
        if (allowRequest && !pending_ && time >= retryAt_) {
            if (chunks_.size() < kMaxChunks && retired_.size() < kMaxRetired)
                request(reference, time, head);
            else if (!limitLogged_) {
                LOGW("LIVE MAP anchor budget reached; return to a recorded area or clear");
                limitLogged_ = true;
            }
        }
        // Keep sampling into a nearby old chunk during asynchronous creation,
        // but never attach observations far away from that anchor.
        constexpr float grace = 3.25f;
        return setActive(nearest && nearestD2 <= grace*grace ? nearest : nullptr);
    }

    bool capture(LiveDepthScanner& scanner, XrSpace reference, XrTime time,
                 const XrVector3f& head, Renderer& renderer) {
        auto* c = choose(reference, time, head);
        if (!c || !c->lock->usable()) return false;
        const bool fallback = c->lock->referenceFallback();
        const size_t limit = fallback ? ScanPointCloud::kMaxPoints : kMaxPointsPerChunk;
        if (c->cloud.size() >= limit) {
            if (!c->budgetLogged) {
                LOGW("LIVE MAP chunk %zu at point budget; continue to another area", c->id);
                c->budgetLogged = true;
            }
            return false;
        }
        const size_t total = totalPoints();
        const size_t remaining = std::min(limit - c->cloud.size(), kMaxTotalPoints - total);
        if (!scanner.sampleInto(reference, time, c->cloud,
            fallback ? nullptr : &c->lock->anchorFromReference(), remaining,
            fallback ? 0.0f : kCaptureRadius)) return false;
        renderer.uploadPointCloud(c->cloud.vertices(), c->gpu);
        if (lastStats_ == 0 || time - lastStats_ >= 2000000000LL) {
            lastStats_ = time;
            LOGI("LIVE MAP active=%zu chunkPoints=%zu totalPoints=%zu chunks=%zu",
                 c->id, c->cloud.size(), totalPoints(), chunks_.size());
        }
        return true;
    }

    std::vector<PointCloudDraw> draws(const XrVector3f& head) const {
        std::vector<PointCloudDraw> out;
        out.reserve(chunks_.size());
        for (const auto& c : chunks_) {
            if (c->gpu.pointCount <= 0 || !c->lock->usable()) continue;
            if (c->lock->located() && distanceSquared(*c, head) > kDrawDistance*kDrawDistance)
                continue; // Far submaps remain stored and reappear on return.
            out.push_back({&c->gpu, c->lock->referenceFromAnchor()});
        }
        return out;
    }

    void reset(Renderer& renderer) {
        pending_ = active_ = nullptr;
        for (auto& c : chunks_) {
            renderer.destroyMesh(c->gpu);
            retire(std::move(c->lock));
        }
        chunks_.clear();
        nextId_ = 1;
        retryAt_ = lastStats_ = noLocatedSince_ = 0;
        limitLogged_ = false;
        pruneRetired();
    }

private:
    static float distanceSquared(const Chunk& c, const XrVector3f& head) {
        const float* m = c.lock->referenceFromAnchor().m;
        const float x = head.x-m[12], y = head.y-m[13], z = head.z-m[14];
        return x*x + y*y + z*z;
    }

    Chunk* setActive(Chunk* c) {
        if (c != active_) {
            active_ = c;
            if (active_) LOGI("LIVE MAP active chunk %zu", active_->id);
        }
        return c;
    }

    void request(XrSpace reference, XrTime time, const XrVector3f& head) {
        auto c = std::make_unique<Chunk>();
        c->id = nextId_++;
        // Palette distinguishes test chunks at a glance; no semantic meaning.
        constexpr float palette[][3] = {
            {0.28f,1.0f,0.48f}, {0.15f,0.85f,1.0f}, {1.0f,0.75f,0.20f},
            {0.75f,0.50f,1.0f}, {1.0f,0.40f,0.62f}, {0.45f,0.90f,0.95f}
        };
        const float* color = palette[(c->id-1) % 6];
        c->cloud.setColor(color[0], color[1], color[2]);
        c->lock = std::make_unique<ScanWorldLock>();
        c->lock->initialize(instance_, system_, session_, enabled_);
        c->lock->begin(reference, time, head);
        pending_ = c.get();
        chunks_.push_back(std::move(c));
        LOGI("LIVE MAP requested chunk %zu", pending_->id);
    }

    void retire(std::unique_ptr<ScanWorldLock> lock) {
        if (!lock) return;
        // xrCreateSpatialAnchorFB is asynchronous. Keep cancelled requests
        // around only until their completion event, so late handles are freed.
        lock->reset();
        if (lock->pending()) retired_.push_back(std::move(lock));
    }
    void pruneRetired() {
        retired_.erase(std::remove_if(retired_.begin(), retired_.end(),
            [](const auto& lock){ return !lock->pending(); }), retired_.end());
    }
    void eraseChunk(Chunk* c, Renderer& renderer) {
        if (active_ == c) active_ = nullptr;
        auto it = std::find_if(chunks_.begin(), chunks_.end(),
                              [c](const auto& p) { return p.get() == c; });
        if (it == chunks_.end()) return;
        renderer.destroyMesh((*it)->gpu);
        retire(std::move((*it)->lock));
        chunks_.erase(it);
    }

    XrInstance instance_ = XR_NULL_HANDLE;
    XrSystemId system_ = XR_NULL_SYSTEM_ID;
    XrSession session_ = XR_NULL_HANDLE;
    bool enabled_ = false;
    std::vector<std::unique_ptr<Chunk>> chunks_;
    std::vector<std::unique_ptr<ScanWorldLock>> retired_;
    Chunk* active_ = nullptr;
    Chunk* pending_ = nullptr;
    size_t nextId_ = 1;
    XrTime retryAt_ = 0, lastStats_ = 0, noLocatedSince_ = 0;
    bool limitLogged_ = false;
};
