#include "RoomMeshLoader.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

#include "Log.h"
#include "Math3D.h"

namespace {

// ---- Fallback scene tuning -------------------------------------------------
constexpr float kGridHalfExtent = 6.0f;   // metres from the centre
constexpr float kGridSpacing = 0.5f;      // metres between grid lines

// Upper bound for one mesh read on the main thread. A room mesh is copied with
// many blocking calls; this keeps one frame from stalling for long. If the
// budget runs out the triangles read so far are kept, so the room still shows.
constexpr auto kMeshReadBudget = std::chrono::milliseconds(250);

// ---- Neon palette ----------------------------------------------------------
void ColourForSemanticLabel(XrSemanticLabelMETA label, float colour[3]) {
    switch (label) {
        case XR_SEMANTIC_LABEL_FLOOR_META:
            colour[0] = 0.10f; colour[1] = 0.95f; colour[2] = 1.00f;  // cyan
            break;
        case XR_SEMANTIC_LABEL_CEILING_META:
            colour[0] = 0.55f; colour[1] = 0.30f; colour[2] = 1.00f;  // violet
            break;
        case XR_SEMANTIC_LABEL_WALL_FACE_META:
            colour[0] = 1.00f; colour[1] = 0.20f; colour[2] = 0.75f;  // magenta
            break;
        case XR_SEMANTIC_LABEL_INNER_WALL_FACE_META:
            colour[0] = 0.95f; colour[1] = 0.40f; colour[2] = 0.95f;
            break;
        case XR_SEMANTIC_LABEL_INVISIBLE_WALL_FACE_META:
            colour[0] = 0.30f; colour[1] = 0.55f; colour[2] = 1.00f;
            break;
        case XR_SEMANTIC_LABEL_DOOR_FRAME_META:
            colour[0] = 1.00f; colour[1] = 0.85f; colour[2] = 0.15f;  // amber
            break;
        case XR_SEMANTIC_LABEL_WINDOW_FRAME_META:
            colour[0] = 0.20f; colour[1] = 1.00f; colour[2] = 0.55f;  // green
            break;
        default:
            colour[0] = 0.80f; colour[1] = 0.80f; colour[2] = 0.85f;
            break;
    }
}

// "0123456789abcdef..." for the first bytes of a uuid, used only in log lines.
void UuidToShortString(const XrUuidEXT& uuid, char out[9]) {
    static const char* hex = "0123456789abcdef";
    for (int i = 0; i < 4; ++i) {
        out[i * 2 + 0] = hex[(uuid.data[i] >> 4) & 0xF];
        out[i * 2 + 1] = hex[uuid.data[i] & 0xF];
    }
    out[8] = '\0';
}

}  // namespace

// ---------------------------------------------------------------------------
// RoomMeshData
// ---------------------------------------------------------------------------

void RoomMeshData::clear() {
    vertices.clear();
    triangleIndices.clear();
    lineIndices.clear();
}

uint32_t RoomMeshData::addVertex(float x, float y, float z, float r, float g, float b) {
    const uint32_t index = static_cast<uint32_t>(vertices.size() / 6);
    vertices.push_back(x);
    vertices.push_back(y);
    vertices.push_back(z);
    vertices.push_back(r);
    vertices.push_back(g);
    vertices.push_back(b);
    return index;
}

void RoomMeshData::addLine(uint32_t a, uint32_t b) {
    lineIndices.push_back(a);
    lineIndices.push_back(b);
}

void RoomMeshData::addTriangle(uint32_t a, uint32_t b, uint32_t c) {
    triangleIndices.push_back(a);
    triangleIndices.push_back(b);
    triangleIndices.push_back(c);
}

void RoomMeshData::addTriangleWithEdges(uint32_t a, uint32_t b, uint32_t c) {
    addTriangle(a, b, c);
    addLine(a, b);
    addLine(b, c);
    addLine(c, a);
}

RoomMeshData BuildFallbackRoomMesh() {
    RoomMeshData mesh;

    const float gridColour[3] = {0.05f, 0.55f, 0.80f};
    const float axisColour[3] = {0.95f, 0.15f, 0.85f};

    // Glowing floor grid on the reference space origin plane.
    const int lineCount = static_cast<int>(kGridHalfExtent / kGridSpacing);
    for (int i = -lineCount; i <= lineCount; ++i) {
        const float offset = static_cast<float>(i) * kGridSpacing;
        const float* colour = (i == 0) ? axisColour : gridColour;

        const uint32_t a = mesh.addVertex(-kGridHalfExtent, 0.0f, offset,
                                         colour[0], colour[1], colour[2]);
        const uint32_t b = mesh.addVertex(kGridHalfExtent, 0.0f, offset,
                                         colour[0], colour[1], colour[2]);
        mesh.addLine(a, b);

        const uint32_t c = mesh.addVertex(offset, 0.0f, -kGridHalfExtent,
                                         colour[0], colour[1], colour[2]);
        const uint32_t d = mesh.addVertex(offset, 0.0f, kGridHalfExtent,
                                         colour[0], colour[1], colour[2]);
        mesh.addLine(c, d);
    }

    // Floating wireframe cube about 2.5 m in front of the default view direction.
    const float cubeColour[3] = {0.25f, 1.00f, 0.90f};
    const float centre[3] = {0.0f, 1.30f, -2.50f};
    const float half = 0.35f;

    uint32_t corner[8];
    for (int i = 0; i < 8; ++i) {
        const float x = centre[0] + ((i & 1) ? half : -half);
        const float y = centre[1] + ((i & 2) ? half : -half);
        const float z = centre[2] + ((i & 4) ? half : -half);
        corner[i] = mesh.addVertex(x, y, z, cubeColour[0], cubeColour[1], cubeColour[2]);
    }

    static const int kEdges[12][2] = {
        {0, 1}, {0, 2}, {0, 4}, {1, 3}, {1, 5}, {2, 3},
        {2, 6}, {3, 7}, {4, 5}, {4, 6}, {5, 7}, {6, 7},
    };
    for (const auto& edge : kEdges) {
        mesh.addLine(corner[edge[0]], corner[edge[1]]);
    }

    return mesh;
}

// ---------------------------------------------------------------------------
// RoomMeshLoader
// ---------------------------------------------------------------------------

RoomMeshLoader::~RoomMeshLoader() {
    shutdown();
}

bool RoomMeshLoader::initialize(XrInstance instance, XrSession session, bool roomMeshSupported,
                                bool triangleMeshSupported, bool querySupported, bool discoverySupported) {
    instance_ = instance;
    session_ = session;

    if (instance_ == XR_NULL_HANDLE || session_ == XR_NULL_HANDLE) {
        status_ = "room mesh unavailable (no OpenXR session)";
        return false;
    }

    auto load = [this](const char* name, PFN_xrVoidFunction* function) {
        *function = nullptr;
        const XrResult result = xrGetInstanceProcAddr(instance_, name, function);
        if (XR_FAILED(result) || *function == nullptr) {
            LOGW("OpenXR function %s is not available (%d)", name, (int)result);
            return false;
        }
        return true;
    };

    const bool hasQuery = querySupported &&
                          load("xrQuerySpacesFB", reinterpret_cast<PFN_xrVoidFunction*>(&querySpaces_)) &&
                          load("xrRetrieveSpaceQueryResultsFB",
                               reinterpret_cast<PFN_xrVoidFunction*>(&retrieveSpaceQueryResults_));

    const bool hasDiscovery = discoverySupported &&
        load("xrDiscoverSpacesMETA", reinterpret_cast<PFN_xrVoidFunction*>(&discoverSpaces_)) &&
        load("xrRetrieveSpaceDiscoveryResultsMETA",
             reinterpret_cast<PFN_xrVoidFunction*>(&retrieveDiscoveryResults_));
    if (!hasDiscovery) {
        discoverSpaces_ = nullptr;
        retrieveDiscoveryResults_ = nullptr;
    }
    if (!hasQuery) {
        querySpaces_ = nullptr;
        retrieveSpaceQueryResults_ = nullptr;
    }

    const bool hasComponents =
        load("xrGetSpaceComponentStatusFB",
             reinterpret_cast<PFN_xrVoidFunction*>(&getSpaceComponentStatus_));
    load("xrSetSpaceComponentStatusFB",
         reinterpret_cast<PFN_xrVoidFunction*>(&setSpaceComponentStatus_));

    bool hasRoomMesh = false;
    if (roomMeshSupported) {
        hasRoomMesh =
            load("xrGetSpaceRoomMeshMETA", reinterpret_cast<PFN_xrVoidFunction*>(&getSpaceRoomMesh_)) &&
            load("xrGetSpaceRoomMeshFaceIndicesMETA",
                 reinterpret_cast<PFN_xrVoidFunction*>(&getSpaceRoomMeshFaceIndices_));
    }

    const bool hasTriangleMesh =
        triangleMeshSupported &&
        load("xrGetSpaceTriangleMeshMETA", reinterpret_cast<PFN_xrVoidFunction*>(&getSpaceTriangleMesh_));

    // XR_FB_scene: only used to log the room layout (floor / ceiling / walls).
    load("xrGetSpaceRoomLayoutFB", reinterpret_cast<PFN_xrVoidFunction*>(&getSpaceRoomLayout_));

    if (!hasRoomMesh) {
        getSpaceRoomMesh_ = nullptr;
        getSpaceRoomMeshFaceIndices_ = nullptr;
    }
    ready_ = hasComponents && ((hasDiscovery && hasTriangleMesh) ||
                               (hasQuery && (hasRoomMesh || hasTriangleMesh)));
    if (!ready_) {
        status_ = "scene extensions not supported (fallback scene)";
        LOGW("Room mesh extensions unavailable; using the fallback scene.");
        return false;
    }

    status_ = "searching for a room scan...";
    LOGI("Room mesh loader ready (room mesh: %s, triangle mesh: %s, discovery: %s, legacy query: %s)",
         hasRoomMesh ? "yes" : "no", hasTriangleMesh ? "yes" : "no",
         hasDiscovery ? "yes" : "no", hasQuery ? "yes" : "no");
    return true;
}

void RoomMeshLoader::clearPending() {
    for (const auto& candidate : pendingSpaces_) {
        xrDestroySpace(candidate.space);
    }
    pendingSpaces_.clear();
}

void RoomMeshLoader::restart() {
    clearPending();
    activeQuery_ = -1;
    // Completed requests need no more events. Keep incomplete requests only
    // long enough to destroy any space handles they may return after refresh.
    queries_.erase(std::remove_if(queries_.begin(), queries_.end(),
        [](const Query& q) { return q.finished; }), queries_.end());
    ++generation_;
    nextRoute_ = 0;
    exhaustedLogged_ = false;
    hasRoomMesh_ = false;
    mesh_.clear();
    status_ = ready_ ? "reloading saved room mesh" : "scene extensions unavailable";
    LOGI("Room refresh started: generation=%llu", (unsigned long long)generation_);
}

void RoomMeshLoader::shutdown() {
    clearPending();
    queries_.clear();
    activeQuery_ = -1;
    generation_ = 1;
    nextRoute_ = 0;
    ready_ = false;
    exhaustedLogged_ = false;
    hasRoomMesh_ = false;
    mesh_.clear();
    discoverSpaces_ = nullptr;
    retrieveDiscoveryResults_ = nullptr;
    querySpaces_ = nullptr;
    retrieveSpaceQueryResults_ = nullptr;
    getSpaceComponentStatus_ = nullptr;
    setSpaceComponentStatus_ = nullptr;
    getSpaceRoomMesh_ = nullptr;
    getSpaceRoomMeshFaceIndices_ = nullptr;
    getSpaceTriangleMesh_ = nullptr;
    getSpaceRoomLayout_ = nullptr;

    instance_ = XR_NULL_HANDLE;
    session_ = XR_NULL_HANDLE;
}

namespace {
constexpr XrDuration kSecond = 1000000000LL;
constexpr XrDuration kQueryTimeout = 8 * kSecond;
constexpr XrDuration kQueryWatchdog = 12 * kSecond;
constexpr XrDuration kComponentTimeout = 5 * kSecond;
constexpr XrDuration kAnchorTimeout = 8 * kSecond;
constexpr XrDuration kPollInterval = kSecond / 4;
constexpr size_t kMaxPendingSpaces = 16;
}

void RoomMeshLoader::startNextQuery(XrTime now) {
    // Prefer the regular scene triangle mesh through modern discovery.
    // Older runtimes can still answer either of the legacy queries.
    while (nextRoute_ < 3) {
        const unsigned route = nextRoute_++;
        const bool discovery = route == 0;
        const XrSpaceComponentTypeFB component = route == 2
            ? XR_SPACE_COMPONENT_TYPE_ROOM_MESH_META
            : XR_SPACE_COMPONENT_TYPE_TRIANGLE_MESH_META;
        if ((route == 2 && !getSpaceRoomMesh_) ||
            (route != 2 && !getSpaceTriangleMesh_) ||
            (discovery && !discoverSpaces_) || (!discovery && !querySpaces_)) {
            continue;
        }
        XrAsyncRequestIdFB id = 0;
        XrResult result;
        if (discovery) {
            XrSpaceFilterComponentMETA filter{XR_TYPE_SPACE_FILTER_COMPONENT_META};
            filter.componentType = component;
            const XrSpaceFilterBaseHeaderMETA* filters[] = {
                reinterpret_cast<const XrSpaceFilterBaseHeaderMETA*>(&filter)};
            XrSpaceDiscoveryInfoMETA info{XR_TYPE_SPACE_DISCOVERY_INFO_META};
            info.filterCount = 1;
            info.filters = filters;
            result = discoverSpaces_(session_, &info, &id);
        } else {
            XrSpaceStorageLocationFilterInfoFB storage{XR_TYPE_SPACE_STORAGE_LOCATION_FILTER_INFO_FB};
            storage.location = XR_SPACE_STORAGE_LOCATION_LOCAL_FB;
            XrSpaceComponentFilterInfoFB filter{XR_TYPE_SPACE_COMPONENT_FILTER_INFO_FB};
            filter.next = &storage;
            filter.componentType = component;
            XrSpaceQueryInfoFB info{XR_TYPE_SPACE_QUERY_INFO_FB};
            info.queryAction = XR_SPACE_QUERY_ACTION_LOAD_FB;
            info.maxResultCount = 16;
            info.timeout = kQueryTimeout;
            info.filter = reinterpret_cast<const XrSpaceFilterInfoBaseHeaderFB*>(&filter);
            result = querySpaces_(session_,
                reinterpret_cast<const XrSpaceQueryInfoBaseHeaderFB*>(&info), &id);
        }
        LOGI("Room query %s component=%d request=%llu result=%d",
             discovery ? "discovery" : "legacy", (int)component,
             (unsigned long long)id, (int)result);
        if (XR_FAILED(result)) {
            if (result == XR_ERROR_PERMISSION_INSUFFICIENT) {
                LOGW("Spatial Data permission is missing; grant it and restart VR.");
            }
            continue;
        }
        queries_.push_back({id, component, discovery, now + kQueryWatchdog, generation_});
        activeQuery_ = static_cast<int>(queries_.size()) - 1;
        status_ = "waiting for scene query";
        return;
    }
    if (!exhaustedLogged_) {
        exhaustedLogged_ = true;
        status_ = "no usable saved room mesh";
        LOGW("No usable saved room mesh. Press B to scan or Y to reload after Space Setup.");
    }
}

RoomMeshLoader::Query* RoomMeshLoader::findQuery(XrAsyncRequestIdFB id, bool discovery) {
    // Search newest first in case a runtime reuses a completed request ID.
    for (auto it = queries_.rbegin(); it != queries_.rend(); ++it) {
        if (!it->finished && it->id == id && it->discovery == discovery) return &*it;
    }
    return nullptr;
}

void RoomMeshLoader::queueSpace(XrSpace space, const Query& query) {
    if (space == XR_NULL_HANDLE) return;
    for (const auto& candidate : pendingSpaces_) {
        if (candidate.space == space) return;
    }
    if (query.generation != generation_ || hasRoomMesh_ || pendingSpaces_.size() >= kMaxPendingSpaces) {
        xrDestroySpace(space);
        return;
    }
    pendingSpaces_.push_back({space, query.component});
}

void RoomMeshLoader::retrieveResults(const Query& query) {
    if (query.discovery) {
        XrSpaceDiscoveryResultsMETA results{XR_TYPE_SPACE_DISCOVERY_RESULTS_META};
        XrResult result = retrieveDiscoveryResults_(session_, query.id, &results);
        LOGI("Discovery results: count=%u result=%d", results.resultCountOutput, (int)result);
        if (XR_FAILED(result) || !results.resultCountOutput) return;
        // Results may grow before they are retrieved. Retry sizing if necessary.
        for (int attempt = 0; attempt < 3; ++attempt) {
            std::vector<XrSpaceDiscoveryResultMETA> list(results.resultCountOutput);
            results.resultCapacityInput = static_cast<uint32_t>(list.size());
            results.results = list.data();
            result = retrieveDiscoveryResults_(session_, query.id, &results);
            if (result == XR_ERROR_SIZE_INSUFFICIENT) continue;
            if (XR_FAILED(result)) {
                LOGW("Discovery retrieval failed: %d", (int)result);
                return;
            }
            LOGI("Discovery retrieved %u spaces", results.resultCountOutput);
            for (uint32_t i = 0; i < results.resultCountOutput && i < list.size(); ++i)
                queueSpace(list[i].space, query);
            return;
        }
        LOGW("Discovery result size changed repeatedly");
    } else {
        XrSpaceQueryResultsFB results{XR_TYPE_SPACE_QUERY_RESULTS_FB};
        XrResult result = retrieveSpaceQueryResults_(session_, query.id, &results);
        LOGI("Legacy query results: count=%u result=%d", results.resultCountOutput, (int)result);
        if (XR_FAILED(result) || !results.resultCountOutput) return;
        std::vector<XrSpaceQueryResultFB> list(results.resultCountOutput);
        results.resultCapacityInput = static_cast<uint32_t>(list.size());
        results.results = list.data();
        result = retrieveSpaceQueryResults_(session_, query.id, &results);
        if (XR_FAILED(result)) {
            LOGW("Legacy retrieval failed: %d", (int)result);
            return;
        }
        for (uint32_t i = 0; i < results.resultCountOutput && i < list.size(); ++i)
            queueSpace(list[i].space, query);
    }
}

void RoomMeshLoader::handleEvent(const XrEventDataBuffer& event) {
    XrAsyncRequestIdFB id = 0;
    bool discovery = false;
    bool complete = false;
    XrResult result = XR_SUCCESS;
    switch (event.type) {
        case XR_TYPE_EVENT_DATA_SPACE_DISCOVERY_RESULTS_AVAILABLE_META:
            // Retrieve on completion so the result set cannot grow mid-copy.
            LOGI("Discovery results available");
            return;
        case XR_TYPE_EVENT_DATA_SPACE_DISCOVERY_COMPLETE_META: {
            const auto* e = reinterpret_cast<const XrEventDataSpaceDiscoveryCompleteMETA*>(&event);
            id = e->requestId; result = e->result; discovery = true; complete = true;
            break;
        }
        case XR_TYPE_EVENT_DATA_SPACE_QUERY_RESULTS_AVAILABLE_FB: {
            const auto* e = reinterpret_cast<const XrEventDataSpaceQueryResultsAvailableFB*>(&event);
            id = e->requestId;
            break;
        }
        case XR_TYPE_EVENT_DATA_SPACE_QUERY_COMPLETE_FB: {
            const auto* e = reinterpret_cast<const XrEventDataSpaceQueryCompleteFB*>(&event);
            id = e->requestId; result = e->result; complete = true;
            break;
        }
        case XR_TYPE_EVENT_DATA_SPACE_SET_STATUS_COMPLETE_FB: {
            const auto* e = reinterpret_cast<const XrEventDataSpaceSetStatusCompleteFB*>(&event);
            LOGI("Space component status complete: type=%d enabled=%d result=%d",
                 (int)e->componentType, (int)e->enabled, (int)e->result);
            return;
        }
        default: return;
    }
    Query* query = findQuery(id, discovery);
    if (!query) return;
    if (complete) {
        LOGI("Room query complete: %s request=%llu result=%d",
             discovery ? "discovery" : "legacy", (unsigned long long)id, (int)result);
        if (discovery && XR_SUCCEEDED(result)) retrieveResults(*query);
        if (activeQuery_ >= 0 && &queries_[activeQuery_] == query) activeQuery_ = -1;
        query->finished = true;
    } else {
        retrieveResults(*query);
    }
}

int RoomMeshLoader::ensureComponent(XrSpace space, XrSpaceComponentTypeFB component,
                                    bool& requested) {
    XrSpaceComponentStatusFB state{XR_TYPE_SPACE_COMPONENT_STATUS_FB};
    XrResult result = getSpaceComponentStatus_(space, component, &state);
    if (XR_FAILED(result)) {
        LOGW("Space component %d unavailable: %d", (int)component, (int)result);
        return -1;
    }
    if (state.enabled && !state.changePending) return 1;
    if (state.changePending || requested) return 0;
    if (!setSpaceComponentStatus_) return -1;
    XrSpaceComponentStatusSetInfoFB request{XR_TYPE_SPACE_COMPONENT_STATUS_SET_INFO_FB};
    request.componentType = component;
    request.enabled = XR_TRUE;
    request.timeout = kComponentTimeout;
    XrAsyncRequestIdFB id = 0;
    result = setSpaceComponentStatus_(space, &request, &id);
    LOGI("Enable space component %d: %d", (int)component, (int)result);
    // The call may report that another enable is already underway.
    if (XR_FAILED(result) && result != XR_ERROR_SPACE_COMPONENT_STATUS_PENDING_FB &&
        result != XR_ERROR_SPACE_COMPONENT_STATUS_ALREADY_SET_FB) return -1;
    requested = true;
    return 0;
}

bool RoomMeshLoader::boundsContainHead(const XrVector3f& head) const {
    // Coarse current-room check on refresh: do not use a located mesh from a
    // different saved room. AABB containment is a heuristic, not a room ID.
    if (mesh_.vertices.size() < 18) return false;
    float low[3] = {mesh_.vertices[0], mesh_.vertices[1], mesh_.vertices[2]};
    float high[3] = {low[0], low[1], low[2]};
    for (size_t i = 0; i + 5 < mesh_.vertices.size(); i += 6) {
        for (int axis = 0; axis < 3; ++axis) {
            const float v = mesh_.vertices[i + axis];
            if (!std::isfinite(v)) return false;
            low[axis] = std::min(low[axis], v);
            high[axis] = std::max(high[axis], v);
        }
    }
    const float h[3] = {head.x, head.y, head.z};
    const float margin[3] = {0.5f, 0.75f, 0.5f};
    for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(h[axis]) || h[axis] < low[axis] - margin[axis] ||
            h[axis] > high[axis] + margin[axis]) return false;
    }
    return true;
}

bool RoomMeshLoader::tick(XrSpace referenceSpace, XrTime now, const XrVector3f* headPosition) {
    if (!ready_ || hasRoomMesh_) return false;
    if (!pendingSpaces_.empty()) {
        auto& candidate = pendingSpaces_.front();
        if (candidate.deadline == 0) candidate.deadline = now + kAnchorTimeout;
        if (now < candidate.nextPoll) return false;
        candidate.nextPoll = now + kPollInterval;
        bool discard = now >= candidate.deadline;
        if (discard) LOGW("Room space timed out waiting for components or valid pose");
        if (!discard) {
            const int locatable = ensureComponent(candidate.space,
                XR_SPACE_COMPONENT_TYPE_LOCATABLE_FB, candidate.locatableRequested);
            if (locatable == 0) return false;
            const int meshEnabled = locatable < 0 ? -1 :
                ensureComponent(candidate.space, candidate.component, candidate.meshRequested);
            if (meshEnabled == 0) return false;
            if (meshEnabled > 0) {
                XrPosef pose{};
                if (!locateInReferenceSpace(candidate.space, referenceSpace, now, pose))
                    return false;
                const bool loaded = candidate.component == XR_SPACE_COMPONENT_TYPE_ROOM_MESH_META
                    ? readRoomMesh(candidate.space, referenceSpace, now)
                    : readTriangleMesh(candidate.space, referenceSpace, now);
                if (loaded && generation_ > 1 && headPosition && !boundsContainHead(*headPosition)) {
                    LOGW("Skipping mesh outside current headset bounds (possibly another saved room)");
                    mesh_.clear();
                } else if (loaded) {
                    hasRoomMesh_ = true;
                    status_ = "room mesh loaded";
                    clearPending();
                    return true;
                } else {
                    LOGW("Room space had no usable mesh data");
                }
            }
            discard = true;
        }
        if (discard) {
            xrDestroySpace(candidate.space);
            pendingSpaces_.erase(pendingSpaces_.begin());
        }
        return false;
    }
    if (activeQuery_ >= 0 && now >= queries_[activeQuery_].deadline) {
        LOGW("Room query watchdog expired: request=%llu",
             (unsigned long long)queries_[activeQuery_].id);
        activeQuery_ = -1;
    }
    if (activeQuery_ < 0 && !exhaustedLogged_) startNextQuery(now);
    return false;
}

bool RoomMeshLoader::readRoomMesh(XrSpace roomSpace, XrSpace referenceSpace,
                                  XrTime displayTime) {
    if (getSpaceRoomMesh_ == nullptr || getSpaceRoomMeshFaceIndices_ == nullptr) {
        return false;
    }

    // Ask for the semantic labels that matter for the neon look. Faces with a
    // label that is not in this list are still returned, with an "unknown" label.
    static const XrSemanticLabelMETA kLabels[] = {
        XR_SEMANTIC_LABEL_FLOOR_META,           XR_SEMANTIC_LABEL_CEILING_META,
        XR_SEMANTIC_LABEL_WALL_FACE_META,       XR_SEMANTIC_LABEL_INNER_WALL_FACE_META,
        XR_SEMANTIC_LABEL_INVISIBLE_WALL_FACE_META, XR_SEMANTIC_LABEL_DOOR_FRAME_META,
        XR_SEMANTIC_LABEL_WINDOW_FRAME_META,
    };

    XrSpaceRoomMeshGetInfoMETA getInfo{XR_TYPE_SPACE_ROOM_MESH_GET_INFO_META};
    getInfo.recognizedSemanticLabelCount = sizeof(kLabels) / sizeof(kLabels[0]);
    getInfo.recognizedSemanticLabels = kLabels;

    // First call: sizes only.
    XrRoomMeshMETA roomMesh{XR_TYPE_ROOM_MESH_META};
    XrResult result = getSpaceRoomMesh_(roomSpace, &getInfo, &roomMesh);
    if (XR_FAILED(result) || roomMesh.vertexCountOutput == 0 || roomMesh.faceCountOutput == 0) {
        LOGW("xrGetSpaceRoomMeshMETA returned no data (%d)", (int)result);
        return false;
    }

    std::vector<XrVector3f> vertices(roomMesh.vertexCountOutput);
    std::vector<XrRoomMeshFaceMETA> faces(roomMesh.faceCountOutput);
    roomMesh.vertexCapacityInput = static_cast<uint32_t>(vertices.size());
    roomMesh.vertices = vertices.data();
    roomMesh.faceCapacityInput = static_cast<uint32_t>(faces.size());
    roomMesh.faces = faces.data();

    result = getSpaceRoomMesh_(roomSpace, &getInfo, &roomMesh);
    if (XR_FAILED(result)) {
        LOGE("xrGetSpaceRoomMeshMETA (data) failed: %d", (int)result);
        return false;
    }

    // Room mesh vertices live in room space. Bake the room -> reference space
    // transform into the vertices so the renderer only needs view/projection.
    XrPosef roomPose = XrPoseIdentity();
    if (!locateInReferenceSpace(roomSpace, referenceSpace, displayTime, roomPose)) {
        LOGW("Could not locate the room space; discarding untracked geometry.");
        return false;
    }

    RoomMeshData data;
    data.vertices.reserve(static_cast<size_t>(roomMesh.vertexCountOutput) * 6);
    uint32_t triangleCount = 0;
    const auto readStart = std::chrono::steady_clock::now();

    for (uint32_t faceIndex = 0; faceIndex < roomMesh.faceCountOutput; ++faceIndex) {
        // Stay inside the time budget so one event cannot stall the frame loop.
        if ((faceIndex & 0x1FU) == 0x1FU &&
            std::chrono::steady_clock::now() - readStart > kMeshReadBudget) {
            LOGW("Room mesh read stopped after %u of %u faces (time budget)", faceIndex,
                 roomMesh.faceCountOutput);
            break;
        }

        XrRoomMeshFaceIndicesMETA faceIndices{XR_TYPE_ROOM_MESH_FACE_INDICES_META};
        result = getSpaceRoomMeshFaceIndices_(roomSpace, &faces[faceIndex].uuid, &faceIndices);
        if (XR_FAILED(result) || faceIndices.indexCountOutput == 0) {
            continue;
        }

        std::vector<uint32_t> indices(faceIndices.indexCountOutput);
        faceIndices.indexCapacityInput = static_cast<uint32_t>(indices.size());
        faceIndices.indices = indices.data();
        result = getSpaceRoomMeshFaceIndices_(roomSpace, &faces[faceIndex].uuid, &faceIndices);
        if (XR_FAILED(result)) {
            continue;
        }

        float colour[3];
        ColourForSemanticLabel(faces[faceIndex].semanticLabel, colour);

        for (size_t i = 0; i + 2 < indices.size(); i += 3) {
            uint32_t out[3];
            bool valid = true;
            for (int k = 0; k < 3; ++k) {
                const uint32_t source = indices[i + k];
                if (source >= vertices.size()) {
                    valid = false;
                    break;
                }
                const float local[3] = {vertices[source].x, vertices[source].y,
                                        vertices[source].z};
                float world[3];
                TransformPoint(roomPose, local, world);
                out[k] = data.addVertex(world[0], world[1], world[2], colour[0], colour[1],
                                        colour[2]);
            }
            if (!valid) {
                continue;
            }
            data.addTriangleWithEdges(out[0], out[1], out[2]);
            ++triangleCount;
        }
    }

    if (triangleCount == 0) {
        LOGW("Room mesh had no usable triangles.");
        return false;
    }

    mesh_ = std::move(data);
    logRoomLayout(roomSpace);
    LOGI("Room mesh loaded: %u vertices, %u triangles, %u faces", mesh_.vertexCount(),
         triangleCount, roomMesh.faceCountOutput);
    return true;
}

bool RoomMeshLoader::readTriangleMesh(XrSpace space, XrSpace referenceSpace,
                                      XrTime displayTime) {
    if (getSpaceTriangleMesh_ == nullptr) {
        return false;
    }

    // Generic fallback from XR_META_spatial_entity_mesh: one colour for the mesh.
    XrSpaceTriangleMeshGetInfoMETA getInfo{XR_TYPE_SPACE_TRIANGLE_MESH_GET_INFO_META};
    XrSpaceTriangleMeshMETA triangleMesh{XR_TYPE_SPACE_TRIANGLE_MESH_META};

    XrResult result = getSpaceTriangleMesh_(space, &getInfo, &triangleMesh);
    if (XR_FAILED(result) || triangleMesh.vertexCountOutput == 0 ||
        triangleMesh.indexCountOutput == 0) {
        LOGW("xrGetSpaceTriangleMeshMETA returned no data: %d", (int)result);
        return false;
    }

    std::vector<XrVector3f> vertices(triangleMesh.vertexCountOutput);
    std::vector<uint32_t> indices(triangleMesh.indexCountOutput);
    triangleMesh.vertexCapacityInput = static_cast<uint32_t>(vertices.size());
    triangleMesh.vertices = vertices.data();
    triangleMesh.indexCapacityInput = static_cast<uint32_t>(indices.size());
    triangleMesh.indices = indices.data();

    result = getSpaceTriangleMesh_(space, &getInfo, &triangleMesh);
    if (XR_FAILED(result)) {
        LOGW("xrGetSpaceTriangleMeshMETA (data) failed: %d", (int)result);
        return false;
    }

    XrPosef spacePose = XrPoseIdentity();
    if (!locateInReferenceSpace(space, referenceSpace, displayTime, spacePose)) {
        LOGW("Could not locate triangle mesh space");
        return false;
    }

    const float colour[3] = {0.25f, 0.85f, 1.00f};
    RoomMeshData data;
    uint32_t triangleCount = 0;
    const auto readStart = std::chrono::steady_clock::now();
    for (size_t i = 0; i + 2 < indices.size(); i += 3) {
        if ((triangleCount & 0xFFFU) == 0xFFFU &&
            std::chrono::steady_clock::now() - readStart > kMeshReadBudget) {
            LOGW("Triangle mesh read stopped after %u triangles (time budget)", triangleCount);
            break;
        }
        uint32_t out[3];
        bool valid = true;
        for (int k = 0; k < 3; ++k) {
            const uint32_t source = indices[i + k];
            if (source >= vertices.size()) {
                valid = false;
                break;
            }
            const float local[3] = {vertices[source].x, vertices[source].y, vertices[source].z};
            float world[3];
            TransformPoint(spacePose, local, world);
            out[k] = data.addVertex(world[0], world[1], world[2], colour[0], colour[1],
                                    colour[2]);
        }
        if (!valid) {
            continue;
        }
        data.addTriangleWithEdges(out[0], out[1], out[2]);
        ++triangleCount;
    }

    if (triangleCount == 0) {
        return false;
    }

    mesh_ = std::move(data);
    LOGI("Spatial entity triangle mesh loaded: %u triangles", triangleCount);
    return true;
}

void RoomMeshLoader::logRoomLayout(XrSpace roomSpace) {
    if (getSpaceRoomLayout_ == nullptr) {
        return;
    }

    XrRoomLayoutFB layout{XR_TYPE_ROOM_LAYOUT_FB};
    XrResult result = getSpaceRoomLayout_(session_, roomSpace, &layout);
    if (XR_FAILED(result)) {
        LOGW("xrGetSpaceRoomLayoutFB failed: %d", (int)result);
        return;
    }

    const uint32_t wallCount = layout.wallUuidCountOutput;
    std::vector<XrUuidEXT> walls;
    if (wallCount > 0) {
        walls.resize(wallCount);
        layout.wallUuidCapacityInput = wallCount;
        layout.wallUuids = walls.data();
        result = getSpaceRoomLayout_(session_, roomSpace, &layout);
        if (XR_FAILED(result)) {
            LOGW("xrGetSpaceRoomLayoutFB (walls) failed: %d", (int)result);
            return;
        }
    }

    char floorId[9];
    char ceilingId[9];
    UuidToShortString(layout.floorUuid, floorId);
    UuidToShortString(layout.ceilingUuid, ceilingId);
    LOGI("Room layout: floor=%s ceiling=%s walls=%u", floorId, ceilingId,
         layout.wallUuidCountOutput);
}

bool RoomMeshLoader::locateInReferenceSpace(XrSpace space, XrSpace referenceSpace,
                                           XrTime displayTime, XrPosef& outPose) const {
    XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
    const XrResult result = xrLocateSpace(space, referenceSpace, displayTime, &location);
    if (XR_FAILED(result)) {
        return false;
    }
    if ((location.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) == 0 ||
        (location.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) == 0) {
        return false;
    }
    outPose = location.pose;
    return true;
}

