#pragma once

#include <openxr/openxr.h>
#include "Math3D.h"
#include "Log.h"
#include "ScanArchive.h"
#include <cstring>
#include <type_traits>
#include <sstream>
#include <algorithm>

// Owns a single non-persistent spatial anchor for one live scan. The cloud is
// stored in anchor coordinates; the changing tracking space is only for rendering.
// Never append observations or display stale geometry while localization is lost.
// This first milestone is a local anchor, not a multi-anchor mapping system.
class ScanWorldLock {
public:
    void initialize(XrInstance instance, XrSystemId system, XrSession session, bool enabled, bool storageEnabled=false, bool queryEnabled=false, const std::string& dir={}, bool hasArchive=false) {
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
        dir_=dir;
        auto load=[&](const char* n,auto& fn){
            PFN_xrVoidFunction proc=nullptr;
            if(xrGetInstanceProcAddr(instance,n,&proc)==XR_SUCCESS&&proc)
                fn=reinterpret_cast<std::decay_t<decltype(fn)>>(proc);
        };
        if(create_&&storageEnabled&&queryEnabled&&!dir.empty()){
            load("xrSaveSpaceFB",save_);load("xrQuerySpacesFB",query_);load("xrRetrieveSpaceQueryResultsFB",retrieve_);
            load("xrGetSpaceComponentStatusFB",getStatus_);load("xrSetSpaceComponentStatusFB",setStatus_);
        }
        persistent_=save_&&query_&&retrieve_&&getStatus_&&setStatus_;
        bool hasUuid=false;
        if(!dir_.empty()){
            std::ifstream in(dir_+"/anchor.uuid",std::ios::binary|std::ios::ate);
            if(in&&in.tellg()==std::streamoff(sizeof(uuid_.data))){
                in.seekg(0);in.read(reinterpret_cast<char*>(uuid_.data),sizeof(uuid_.data));hasUuid=bool(in);
            }
        }
        if(hasUuid||hasArchive){
            selected_=true;restoring_=true;hasSavedUuid_=hasUuid;
            if(!hasUuid||!persistent_)setMessage("Saved scan cannot relocalize: anchor unavailable. Keep this project or create a new one.");
            else setMessage("Waiting to locate saved spatial anchor. Return near the original scan position.");
        }else setMessage(persistent_?"New scan. Spatial anchor will be saved locally.":"New scan. Persistent anchor API unavailable; this scan may be preview-only after restart.");
        LOGI("LIVE SCAN world anchor support=%d persistent=%d restore=%d", create_ != nullptr,persistent_,restoring_);
    }

    // True when the current cloud can safely use the original reference space
    // (the fallback when anchors initially fail or are unsupported).
    bool referenceFallback() const { return fallback_; }
    bool anchored() const { return anchor_ != XR_NULL_HANDLE; }
    bool located() const { return anchored() && located_; }
    bool usable() const { return fallback_ || located(); }
    bool restoring() const {return restoring_;}
    bool saved()const{return saved_;}
    void writeHead(XrVector3f p,XrTime time) {
        if(!located()||dir_.empty()||time<nextPose_)return;
        nextPose_=time+2000000000LL;
        auto m=anchorFromReference_.m;
        std::ostringstream out;out<<m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12]<<" "
            <<m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13]<<" "
            <<m[2]*p.x+m[6]*p.y+m[10]*p.z+m[14];
        AtomicText(dir_+"/pose.txt",out.str());
    }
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
        uuid_=event.uuid;
        LOGI("LIVE SCAN spatial anchor created");
    }

    void locate(XrSpace reference, XrTime time) {
        if(restoring_&&!anchored()&&hasSavedUuid_&&persistent_&&!queryPending_&&time>=nextQuery_) {
            XrSpaceStorageLocationFilterInfoFB storage{XR_TYPE_SPACE_STORAGE_LOCATION_FILTER_INFO_FB};
            storage.location=XR_SPACE_STORAGE_LOCATION_LOCAL_FB;
            XrSpaceUuidFilterInfoFB filter{XR_TYPE_SPACE_UUID_FILTER_INFO_FB};
            filter.next=&storage;filter.uuidCount=1;filter.uuids=&uuid_;
            XrSpaceQueryInfoFB info{XR_TYPE_SPACE_QUERY_INFO_FB};info.queryAction=XR_SPACE_QUERY_ACTION_LOAD_FB;
            info.maxResultCount=1;info.timeout=10000000000LL;
            info.filter=reinterpret_cast<const XrSpaceFilterInfoBaseHeaderFB*>(&filter);
            const auto r=query_(session_,reinterpret_cast<const XrSpaceQueryInfoBaseHeaderFB*>(&info),&queryRequest_);
            queryPending_=XR_SUCCEEDED(r);nextQuery_=time+10000000000LL;
            LOGI("SCAN restore anchor query=%d",(int)r);
        }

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
        if(persistent_&&time>=nextComponent_) {
            nextComponent_=time+1000000000LL;
            const bool locatable=enableComponent(XR_SPACE_COMPONENT_TYPE_LOCATABLE_FB);
            if(locatable&&everLocated_&&!restoring_&&!saved_&&!savePending_&&enableComponent(XR_SPACE_COMPONENT_TYPE_STORABLE_FB)){
                XrSpaceSaveInfoFB info{XR_TYPE_SPACE_SAVE_INFO_FB};
                info.space=anchor_;info.location=XR_SPACE_STORAGE_LOCATION_LOCAL_FB;info.persistenceMode=XR_SPACE_PERSISTENCE_MODE_INDEFINITE_FB;
                const auto r=save_(session_,&info,&saveRequest_);
                savePending_=XR_SUCCEEDED(r);
                if(!savePending_)setMessage("Anchor save failed; scan preview retained. Will retry.");
            }
        }
        XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
        const auto r = xrLocateSpace(anchor_, reference, time, &location);
        constexpr XrSpaceLocationFlags valid =
            XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
        const bool wasLocated = located_;
        located_ = r == XR_SUCCESS && (location.locationFlags & valid) == valid;
        if(loadedAnchor_&&!restoring_){
            constexpr auto trackedFlags=XR_SPACE_LOCATION_POSITION_TRACKED_BIT|XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
            located_=located_&&(location.locationFlags&trackedFlags)==trackedFlags;
        }
        if(restoring_) {
            constexpr auto tracked=XR_SPACE_LOCATION_POSITION_TRACKED_BIT|XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
            if(located_&&(location.locationFlags&tracked)==tracked)++restoreFrames_;
            else restoreFrames_=0;
            located_=restoreFrames_>=3;
            if(located_) {restoring_=false;saved_=true;setMessage("Saved anchor located. Resume scanning with Right Trigger.");}
        }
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
        if (!restoring_ && !located_ && !everLocated_ && time - startedAt_ >= 15000000000LL) {
            xrDestroySpace(anchor_);
            anchor_ = XR_NULL_HANDLE;
            saved_=savePending_=false;if(!dir_.empty())std::remove((dir_+"/anchor.uuid").c_str());
            useFallback("initial anchor localization timed out");
            return;
        }
        if (located_ != wasLocated) {
            if (located_) {LOGI("LIVE SCAN anchor localized; world lock active");if(saved_)setMessage("Spatial anchor located and saved on headset.");}
            else {setMessage("Tracking lost; old geometry hidden. Return near scanned area.");LOGW("LIVE SCAN anchor temporarily not locatable; hiding points and suspending samples");}
        }
    }

    void handleEvent(const XrEventDataBuffer& event) {
        if(event.type==XR_TYPE_EVENT_DATA_SPACE_SAVE_COMPLETE_FB) {
            const auto& e=*reinterpret_cast<const XrEventDataSpaceSaveCompleteFB*>(&event);
            if(!savePending_||e.requestId!=saveRequest_)return;
            savePending_=false;
            if(anchor_==e.space&&XR_SUCCEEDED(e.result)&&e.location==XR_SPACE_STORAGE_LOCATION_LOCAL_FB&&
                std::memcmp(e.uuid.data,uuid_.data,sizeof(uuid_.data))==0){
                // Only claim durable identity after the runtime confirms save.
                saved_=AtomicText(dir_+"/anchor.uuid",std::string(reinterpret_cast<const char*>(uuid_.data),sizeof(uuid_.data)));
                if(saved_)setMessage("Spatial anchor saved locally. Scan can be resumed when headset relocalizes.");
                else setMessage("Anchor UUID write failed; scan preview retained.");
            }else setMessage("Spatial anchor save unsuccessful; will retry.");
        } else if(event.type==XR_TYPE_EVENT_DATA_SPACE_QUERY_COMPLETE_FB) {
            const auto& e=*reinterpret_cast<const XrEventDataSpaceQueryCompleteFB*>(&event);
            if(!queryPending_||e.requestId!=queryRequest_)return;
            queryPending_=false;
            XrSpaceQueryResultsFB results{XR_TYPE_SPACE_QUERY_RESULTS_FB};
            if(!retrieve_||XR_FAILED(retrieve_(session_,e.requestId,&results))||!results.resultCountOutput||results.resultCountOutput>16)return;
            std::vector<XrSpaceQueryResultFB> list(results.resultCountOutput);
            results.resultCapacityInput=uint32_t(list.size());results.results=list.data();
            if(XR_FAILED(retrieve_(session_,e.requestId,&results)))return;
            for(size_t i=0;i<std::min<size_t>(list.size(),results.resultCountOutput);++i){
                auto& q=list[i];
                if(!anchor_&&restoring_&&XR_SUCCEEDED(e.result)&&std::memcmp(q.uuid.data,uuid_.data,sizeof(uuid_.data))==0){
                    anchor_=q.space;loadedAnchor_=true;restoreFrames_=0;setMessage("Saved spatial anchor loaded; waiting for tracked pose.");
                }else if(q.space)xrDestroySpace(q.space);
            }
        }
    }
    // Explicitly clearing is destructive only to the active project. Old
    // saved handles are no longer used; unrelated room projects remain.
    void clearProject() {
        reset();
        restoring_=hasSavedUuid_=saved_=loadedAnchor_=false;
        savePending_=false;restoreFrames_=0;
        if(!dir_.empty()){
            std::remove((dir_+"/anchor.uuid").c_str());std::remove((dir_+"/pose.txt").c_str());
        }
        setMessage("Active scan cleared. Start a new scan.");nextComponent_=0;nextPose_=0;
    }
    void reset() {
        if (anchored()) xrDestroySpace(anchor_);
        anchor_ = XR_NULL_HANDLE;
        if (pending_) discardPending_ = true;
        selected_ = fallback_ = located_ = everLocated_ = false;
        anchorFromReference_ = referenceFromAnchor_ = Mat4Identity();
    }

private:
    bool enableComponent(XrSpaceComponentTypeFB type) {
        XrSpaceComponentStatusFB status{XR_TYPE_SPACE_COMPONENT_STATUS_FB};
        if(!getStatus_||XR_FAILED(getStatus_(anchor_,type,&status)))return false;
        if(status.enabled&&!status.changePending)return true;
        if(!status.changePending){
            XrSpaceComponentStatusSetInfoFB info{XR_TYPE_SPACE_COMPONENT_STATUS_SET_INFO_FB};
            info.componentType=type;info.enabled=XR_TRUE;info.timeout=10000000000LL;
            XrAsyncRequestIdFB req{};setStatus_(anchor_,&info,&req);
        }
        return false;
    }
    void setMessage(const char* msg){if(message_==msg)return;message_=msg;LOGI("SCAN localization: %s",msg);if(!dir_.empty())AtomicText(dir_+"/localization.txt",message_);}
    void useFallback(const char* why) {
        fallback_ = true;
        setMessage("Reference fallback only. Scan preview is saved, but cannot be aligned automatically after restart.");
        LOGW("LIVE SCAN using reference-space fallback (%s); boundary remains enabled", why);
    }
    PFN_xrSaveSpaceFB save_=nullptr;
    PFN_xrQuerySpacesFB query_=nullptr;
    PFN_xrRetrieveSpaceQueryResultsFB retrieve_=nullptr;
    PFN_xrGetSpaceComponentStatusFB getStatus_=nullptr;
    PFN_xrSetSpaceComponentStatusFB setStatus_=nullptr;
    XrUuidEXT uuid_{};
    bool persistent_=false,restoring_=false,hasSavedUuid_=false,saved_=false,savePending_=false,queryPending_=false,loadedAnchor_=false;
    XrAsyncRequestIdFB saveRequest_=0,queryRequest_=0;
    XrTime nextQuery_=0,nextComponent_=0,nextPose_=0;
    int restoreFrames_=0;
    std::string dir_,message_;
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
