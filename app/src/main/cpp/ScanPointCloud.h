#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_set>
#include <vector>
#include "Math3D.h"

// OpenGL window depth (not a linear distance) -> axial meters. Reject invalid
// and unreliable close / distant samples. Infinite far projection supported.
inline bool DecodeDepthPoint(float depth, float u, float v, float nearZ, float farZ,
                             const XrFovf& fov, const XrPosef& pose, XrVector3f& out) {
    if (!std::isfinite(depth) || depth < 0.0f || depth >= 1.0f ||
        !std::isfinite(nearZ) || nearZ <= 0.0f) return false;
    const bool infinite = !std::isfinite(farZ) || farZ <= nearZ;
    const float axial = infinite ? nearZ / (1.0f - depth)
        : nearZ * farZ / (farZ - depth * (farZ - nearZ));
    if (!std::isfinite(axial) || axial < 0.2f || axial > 6.0f) return false;
    const float left = std::tan(fov.angleLeft), right = std::tan(fov.angleRight);
    const float down = std::tan(fov.angleDown), up = std::tan(fov.angleUp);
    const float point[3] = {
        (left + (right - left) * u) * axial,
        (down + (up - down) * v) * axial, -axial};
    float world[3];
    TransformPoint(pose, point, world);
    if (!std::isfinite(world[0]) || !std::isfinite(world[1]) || !std::isfinite(world[2]))
        return false;
    out = {world[0], world[1], world[2]};
    return true;
}

class ScanPointCloud {
public:
    static constexpr size_t kMaxPoints = 300000;
    static constexpr float kVoxelSize = 0.04f; // 4 cm sampling cells, NOT accuracy

    // Diagnostic chunk colors, not semantic labels.
    void setColor(float r, float g, float b) { color_[0]=r; color_[1]=g; color_[2]=b; }
    bool add(const XrVector3f& p) {
        if (full() || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            std::abs(p.x) > 10000 || std::abs(p.y) > 10000 || std::abs(p.z) > 10000) return false;
        const Key key{static_cast<int32_t>(std::floor(p.x / kVoxelSize)),
                      static_cast<int32_t>(std::floor(p.y / kVoxelSize)),
                      static_cast<int32_t>(std::floor(p.z / kVoxelSize))};
        if (!cells_.insert(key).second) return false;
        vertices_.insert(vertices_.end(), {p.x, p.y, p.z, color_[0], color_[1], color_[2]});
        return true;
    }
    void clear() { cells_.clear(); vertices_.clear(); }
    bool full() const { return size() >= kMaxPoints; }
    size_t size() const { return vertices_.size() / 6; }
    const std::vector<float>& vertices() const { return vertices_; }

    // XR reference-space change: new origin expressed in old space. Convert
    // accumulated points into the new space before adding more observations.
    void rebase(const XrPosef& newInOld) {
        const Mat4 oldToNew = Mat4ViewFromPose(newInOld);
        std::vector<float> old;
        old.swap(vertices_);
        cells_.clear();
        for (size_t i = 0; i + 5 < old.size(); i += 6) {
            const float x = old[i], y = old[i+1], z = old[i+2];
            add({oldToNew.m[0]*x + oldToNew.m[4]*y + oldToNew.m[8]*z + oldToNew.m[12],
                 oldToNew.m[1]*x + oldToNew.m[5]*y + oldToNew.m[9]*z + oldToNew.m[13],
                 oldToNew.m[2]*x + oldToNew.m[6]*y + oldToNew.m[10]*z + oldToNew.m[14]});
        }
    }

private:
    struct Key {
        int32_t x, y, z;
        bool operator==(const Key& k) const { return x == k.x && y == k.y && z == k.z; }
    };
    struct Hash {
        size_t operator()(const Key& k) const {
            return (static_cast<uint32_t>(k.x) * 73856093u) ^
                   (static_cast<uint32_t>(k.y) * 19349663u) ^
                   (static_cast<uint32_t>(k.z) * 83492791u);
        }
    };
    float color_[3] = {0.28f, 1.0f, 0.48f};
    std::unordered_set<Key, Hash> cells_;
    std::vector<float> vertices_;
};
