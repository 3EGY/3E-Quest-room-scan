#pragma once

#include <chrono>
#include <condition_variable>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include "LiveSurfaceMesh.h"
#include "LivePlaneAnalysis.h"
#include "ScanArchive.h"
#include "ScanPlan.h"
#include "Log.h"

// Only the XR thread touches OpenXR, GLES, and the original point cloud.
// This worker owns reconstruction and produces immutable CPU snapshots.
// A bounded queue prevents mesh latency from blocking or changing capture.
struct LiveSurfaceSnapshot {
    RoomMeshData mesh;
    LiveSurfaceMesh::OrientationStats stats;
    uint64_t revision=0;
    bool full=false;
    size_t confirmed=0,rejected=0,reductions=0;
    size_t triangleCount() const {return mesh.triangleIndices.size()/3;}
};

class SurfaceWorker {
public:
    SurfaceWorker()=default;
    SurfaceWorker(const SurfaceWorker&)=delete;
    SurfaceWorker& operator=(const SurfaceWorker&)=delete;
    ~SurfaceWorker(){stop();}

    void configureArchive(std::string dir,RoomMeshData mesh,std::vector<float> raw) {
        archiveDir_=std::move(dir);initialMesh_=std::move(mesh);raw_=std::move(raw);
    }
    void checkpoint(const std::vector<float>& raw) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(archiveDir_.empty()||!accepting_)return;
        pendingRaw_=raw;saveRequested_=true;wake_.notify_one();
    }
    void start() {
        std::lock_guard<std::mutex> lock(mutex_);
        if(thread_.joinable())return;
        stopping_=false;accepting_=true;
        try {thread_=std::thread([this]{run();});}
        catch(const std::exception& e) {
            accepting_=false;
            LOGW("LIVE MESH worker could not start: %s; original point scan unaffected",e.what());
        }
    }
    void submit(const std::vector<DepthGridSample>& samples,int width,int height,const DepthObservation& camera={}) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(!accepting_||stopping_)return;
        if(frames_.size()>=2) {
            // Preserve all raw points; discard an old *mesh* observation if
            // reconstruction cannot keep pace. Never delay the frame loop.
            frames_.pop_front();
            ++dropped_;
            if(dropped_==1||dropped_%20==0)
                LOGW("LIVE MESH processing backlog: skipped %zu mesh frames (raw points retained)",dropped_);
        }
        frames_.push_back({samples,width,height,generation_,camera});
        wake_.notify_one();
    }
    std::shared_ptr<const LiveSurfaceSnapshot> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }
    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        ++generation_;
        frames_.clear();controls_.clear();latest_.reset();dropped_=0;pendingRaw_.clear();saveRequested_=false;
        controls_.push_back({true,XrPoseIdentity(),generation_});
        wake_.notify_one();
    }
    void rebase(const XrPosef& pose) {
        std::lock_guard<std::mutex> lock(mutex_);
        // Old queued observations must not be processed in a changed reference.
        // The worker transforms all already-fused geometry exactly once.
        ++generation_;
        frames_.clear();latest_.reset();pendingRaw_.clear();saveRequested_=false;
        controls_.push_back({false,pose,generation_});
        wake_.notify_one();
    }
    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_=true;accepting_=false;
            wake_.notify_all();
        }
        if(thread_.joinable())thread_.join();
        std::lock_guard<std::mutex> lock(mutex_);frames_.clear();controls_.clear();latest_.reset();
    }

private:
    using Clock=std::chrono::steady_clock;
    struct Frame {std::vector<DepthGridSample> samples;int w=0,h=0;uint64_t generation=0;DepthObservation camera{};};
    struct Control {bool clear;XrPosef pose;uint64_t generation;};

    void run() {
        try {
            LiveSurfaceMesh builder;
            uint64_t localGeneration=0, lastBuiltRevision=0;
            bool dirty=!initialMesh_.vertices.empty();
            if(dirty){builder.restore(initialMesh_);initialMesh_={};lastBuiltRevision=builder.revision();}
            auto publishAt=Clock::now();
            auto analyzeAt=Clock::now();
            for(;;) {
                Frame frame;
                std::deque<Control> controls;
                bool hasFrame=false,save=false,finish=false;
                std::vector<float> rawCheckpoint;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    auto ready=[&]{return stopping_||saveRequested_||!controls_.empty()||!frames_.empty();};
                    if(dirty) wake_.wait_until(lock,publishAt,ready);
                    else wake_.wait(lock,ready);

                    // Controls take precedence, so all future depth observations
                    // are in the same reference frame as the builder.
                    if(!controls_.empty()) controls.swap(controls_);
                    else if(!frames_.empty()){
                        frame=std::move(frames_.front());frames_.pop_front();hasFrame=true;
                        if(saveRequested_&&!stopping_){rawCheckpoint.swap(pendingRaw_);saveRequested_=false;save=true;}
                    } else if(saveRequested_){
                        rawCheckpoint.swap(pendingRaw_);saveRequested_=false;save=true;
                    } else if(stopping_) finish=true;
                }
                for(const auto& control:controls){
                    if(control.clear){
                        builder.clear();raw_.clear();
                        if(!archiveDir_.empty()){std::remove((archiveDir_+"/scan.bin").c_str());std::remove((archiveDir_+"/plan.json").c_str());}
                    }
                    else builder.rebase(control.pose);
                    localGeneration=control.generation;
                    dirty=true;publishAt=analyzeAt=Clock::now();
                    lastBuiltRevision=builder.revision();
                }
                if(hasFrame) {
                    localGeneration=frame.generation;
                    builder.beginFrame();
                    builder.validate(frame.samples,frame.w,frame.h,frame.camera);
                    builder.makeRoom();
                    for(auto& s:frame.samples)
                        if(s.valid())s.index=builder.observe(s.index,s.point);
                    builder.triangulate(frame.samples,frame.w,frame.h);
                    builder.endFrame();
                    if(builder.revision()!=lastBuiltRevision){
                        lastBuiltRevision=builder.revision();dirty=true;
                    }
                }
                if(save){
                    raw_=std::move(rawCheckpoint);
                    if(!archiveDir_.empty()&&(!raw_.empty()||builder.triangleCount()>0)){
                        if(ScanArchive::save(archiveDir_,raw_,builder.data())){
                            AtomicText(archiveDir_+"/plan.json",BuildScanPlan(builder.data(),raw_.size()/6,builder.confirmed(),builder.rejected(),builder.reductions(),builder.full()));
                            LOGI("SCAN archive checkpoint points=%zu faces=%zu",raw_.size()/6,builder.triangleCount());
                        }else LOGW("SCAN archive save failed; previous checkpoint retained");
                    }
                }
                if(finish)break;
                if(dirty && Clock::now()>=publishAt) {
                    auto result=std::make_shared<LiveSurfaceSnapshot>();
                    result->mesh=builder.data();
                    result->stats=builder.orientationStats();
                    result->full=builder.full();result->confirmed=builder.confirmed();result->rejected=builder.rejected();result->reductions=builder.reductions();
                    bool published=false;
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        // Ignore a result finished after a clear/recenter.
                        if(!stopping_ && localGeneration==generation_) {
                            result->revision=++serial_;
                            latest_=result;published=true;
                        }
                    }
                    if(published) {
                        LOGI("LIVE MESH triangles=%zu horizontal=%zu vertical=%zu inclined=%zu%s",
                            result->triangleCount(),result->stats.horizontal,result->stats.vertical,result->stats.other,
                            result->full?" (mesh face budget; original point capture continues)":"");
                        if(Clock::now()>=analyzeAt) {
                            LOGI("LIVE CONFIDENCE confirmed=%zu rejected=%zu reductions=%zu",result->confirmed,result->rejected,result->reductions);
                            analyzeAt=Clock::now()+std::chrono::milliseconds(2500);
                        }
                    }
                    dirty=false;
                    publishAt=Clock::now()+std::chrono::milliseconds(750);
                }
            }
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex_);
            accepting_=false;frames_.clear();
            LOGW("LIVE MESH reconstruction stopped: %s; original points retained",e.what());
        }
    }
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::thread thread_;
    std::deque<Frame> frames_;
    std::deque<Control> controls_;
    std::shared_ptr<const LiveSurfaceSnapshot> latest_;
    uint64_t generation_=0,serial_=0;
    size_t dropped_=0;
    bool stopping_=false,accepting_=false,saveRequested_=false;
    std::string archiveDir_;RoomMeshData initialMesh_;std::vector<float> raw_,pendingRaw_;
};
