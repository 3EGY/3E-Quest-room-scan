#pragma once

// Loads the spatial room mesh that the headset scanned with its Scene model.
//
// Extensions used:
//   XR_FB_spatial_entity          - spatial entities (XrSpace based data)
//   XR_FB_spatial_entity_query    - xrQuerySpacesFB to find the room entity
//   XR_FB_scene                   - room layout component (floor / ceiling / walls)
//   XR_META_spatial_entity_mesh   - xrGetSpaceTriangleMeshMETA (generic mesh)
//   XR_META_spatial_entity_room_mesh - xrGetSpaceRoomMeshMETA (mesh with
//                                     per face semantic labels)
//
// The loader only produces CPU data (RoomMeshData). Turning that data into GPU
// buffers is the job of Renderer, and the fallback scene is built here as well
// so the rest of the app does not care where the geometry came from.

#include <cstdint>
#include <vector>

#include <openxr/openxr.h>

// Interleaved vertices: position (x, y, z) then colour (r, g, b).
// Two index lists let the renderer draw filled triangles and neon edges from
// the same vertex buffer.
struct RoomMeshData {
    std::vector<float> vertices;
    std::vector<uint32_t> triangleIndices;
    std::vector<uint32_t> lineIndices;

    void clear();
    bool empty() const { return triangleIndices.empty() && lineIndices.empty(); }
    uint32_t vertexCount() const { return static_cast<uint32_t>(vertices.size() / 6); }

    uint32_t addVertex(float x, float y, float z, float r, float g, float b);
    void addLine(uint32_t a, uint32_t b);
    void addTriangle(uint32_t a, uint32_t b, uint32_t c);
    void addTriangleWithEdges(uint32_t a, uint32_t b, uint32_t c);
};

// Glowing grid floor plus a floating wireframe cube. Used when the headset has
// no room scan yet, so the app can still be verified.
RoomMeshData BuildFallbackRoomMesh();

class RoomMeshLoader {
public:
    RoomMeshLoader() = default;
    ~RoomMeshLoader();

    RoomMeshLoader(const RoomMeshLoader&) = delete;
    RoomMeshLoader& operator=(const RoomMeshLoader&) = delete;

    // Resolves the extension entry points. Safe to call when the extensions are
    // missing: the loader then reports "unavailable" and keeps the fallback.
    bool initialize(XrInstance instance, XrSession session,
                    bool roomMeshSupported, bool triangleMeshSupported, bool querySupported,
                    bool discoverySupported);

    void shutdown();
    // Clear old geometry and query the updated system Scene Model. Late results
    // from earlier generations are drained without becoming the displayed mesh.
    void restart();

    // Call in focused frames. Starts bounded queries, waits for a valid
    // spatial pose, and returns true once real geometry replaces the fallback.
    bool tick(XrSpace referenceSpace, XrTime displayTime,
              const XrVector3f* headPosition = nullptr);

    // Queue async results; never read mesh data inside the event pump.
    void handleEvent(const XrEventDataBuffer& event);

    bool hasRoomMesh() const { return hasRoomMesh_; }

    // Short human readable state, used for logging.
    const char* status() const { return status_; }

    const RoomMeshData& mesh() const { return mesh_; }

private:
    struct Query {
        XrAsyncRequestIdFB id;
        XrSpaceComponentTypeFB component;
        bool discovery;
        XrTime deadline;
        uint64_t generation;
        bool finished = false;
    };
    struct PendingSpace {
        XrSpace space;
        XrSpaceComponentTypeFB component;
        XrTime deadline = 0;
        XrTime nextPoll = 0;
        bool locatableRequested = false;
        bool meshRequested = false;
    };
    void startNextQuery(XrTime now);
    void queueSpace(XrSpace space, const Query& query);
    void retrieveResults(const Query& query);
    Query* findQuery(XrAsyncRequestIdFB id, bool discovery);
    bool boundsContainHead(const XrVector3f& head) const;
    // 1 = enabled, 0 = waiting, -1 = unavailable.
    int ensureComponent(XrSpace space, XrSpaceComponentTypeFB component, bool& requested);
    void clearPending();

    bool readRoomMesh(XrSpace roomSpace, XrSpace referenceSpace, XrTime displayTime);
    bool readTriangleMesh(XrSpace space, XrSpace referenceSpace, XrTime displayTime);
    void logRoomLayout(XrSpace roomSpace);
    bool locateInReferenceSpace(XrSpace space, XrSpace referenceSpace, XrTime displayTime,
                                XrPosef& outPose) const;

    XrInstance instance_ = XR_NULL_HANDLE;
    XrSession session_ = XR_NULL_HANDLE;

    PFN_xrDiscoverSpacesMETA discoverSpaces_ = nullptr;
    PFN_xrRetrieveSpaceDiscoveryResultsMETA retrieveDiscoveryResults_ = nullptr;
    PFN_xrQuerySpacesFB querySpaces_ = nullptr;
    PFN_xrRetrieveSpaceQueryResultsFB retrieveSpaceQueryResults_ = nullptr;
    PFN_xrGetSpaceComponentStatusFB getSpaceComponentStatus_ = nullptr;
    PFN_xrSetSpaceComponentStatusFB setSpaceComponentStatus_ = nullptr;
    PFN_xrGetSpaceRoomMeshMETA getSpaceRoomMesh_ = nullptr;
    PFN_xrGetSpaceRoomMeshFaceIndicesMETA getSpaceRoomMeshFaceIndices_ = nullptr;
    PFN_xrGetSpaceTriangleMeshMETA getSpaceTriangleMesh_ = nullptr;
    PFN_xrGetSpaceRoomLayoutFB getSpaceRoomLayout_ = nullptr;

    RoomMeshData mesh_;
    std::vector<PendingSpace> pendingSpaces_;
    std::vector<Query> queries_;
    int activeQuery_ = -1;
    uint64_t generation_ = 1;
    unsigned nextRoute_ = 0;
    bool ready_ = false;
    bool exhaustedLogged_ = false;
    bool hasRoomMesh_ = false;
    const char* status_ = "no room scan found (fallback scene)";
};

