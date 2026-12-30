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
#include "Log.h"

// Only the XR thread touches OpenXR, GLES, and the original point cloud.
// This worker owns reconstruction and produces immutable CPU snapshots.
// A bounded queue prevents mesh latency from blocking or changing capture.
struct LiveSurfaceSnapshot {
    RoomMeshData mesh;
    LiveSurfaceMesh::OrientationStats stats;
    uint64_t revision=0;
    bool full=false;
    size_t triangleCount() const {return mesh.triangleIndices.size()/3;}
};

class SurfaceWorker {
public:
    SurfaceWorker()=default;
    SurfaceWorker(const SurfaceWorker&)=delete;
    SurfaceWorker& operator=(const SurfaceWorker&)=delete;
    ~SurfaceWorker(){stop();}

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
    void submit(const std::vector<DepthGridSample>& samples,int width,int height) {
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
        frames_.push_back({samples,width,height,generation_});
        wake_.notify_one();
    }
    std::shared_ptr<const LiveSurfaceSnapshot> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }
    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        ++generation_;
        frames_.clear();controls_.clear();latest_.reset();dropped_=0;
        controls_.push_back({true,XrPoseIdentity(),generation_});
        wake_.notify_one();
    }
    void rebase(const XrPosef& pose) {
        std::lock_guard<std::mutex> lock(mutex_);
        // Old queued observations must not be processed in a changed reference.
        // The worker transforms all already-fused geometry exactly once.
        ++generation_;
        frames_.clear();latest_.reset();
        controls_.push_back({false,pose,generation_});
        wake_.notify_one();
    }
    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_=true;accepting_=false;frames_.clear();controls_.clear();
            latest_.reset();++generation_;
            wake_.notify_all();
        }
        if(thread_.joinable())thread_.join();
    }

private:
    using Clock=std::chrono::steady_clock;
    struct Frame {std::vector<DepthGridSample> samples;int w=0,h=0;uint64_t generation=0;};
    struct Control {bool clear;XrPosef pose;uint64_t generation;};

    void run() {
        try {
            LiveSurfaceMesh builder;
            uint64_t localGeneration=0, lastBuiltRevision=0;
            bool dirty=false;
            auto publishAt=Clock::now();
            auto analyzeAt=Clock::now();
            for(;;) {
                Frame frame;
                std::deque<Control> controls;
                bool hasFrame=false;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    auto ready=[&]{return stopping_||!controls_.empty()||!frames_.empty();};
                    if(dirty) wake_.wait_until(lock,publishAt,ready);
                    else wake_.wait(lock,ready);
                    if(stopping_) break;
                    // Controls take precedence, so all future depth observations
                    // are in the same reference frame as the builder.
                    if(!controls_.empty()) controls.swap(controls_);
                    else if(!frames_.empty()){
                        frame=std::move(frames_.front());frames_.pop_front();hasFrame=true;
                    }
                }
                for(const auto& control:controls){
                    if(control.clear)builder.clear();
                    else builder.rebase(control.pose);
                    localGeneration=control.generation;
                    dirty=true;publishAt=analyzeAt=Clock::now();
                    lastBuiltRevision=builder.revision();
                }
                if(hasFrame) {
                    localGeneration=frame.generation;
                    builder.beginFrame();
                    for(auto& s:frame.samples)
                        if(s.valid())s.index=builder.observe(s.index,s.point);
                    builder.triangulate(frame.samples,frame.w,frame.h);
                    builder.endFrame();
                    if(builder.revision()!=lastBuiltRevision){
                        lastBuiltRevision=builder.revision();dirty=true;
                    }
                }
                if(dirty && Clock::now()>=publishAt) {
                    auto result=std::make_shared<LiveSurfaceSnapshot>();
                    result->mesh=builder.data();
                    result->stats=builder.orientationStats();
                    result->full=builder.full();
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
                        // Geometric plane hypotheses only, at most every 2.5s.
                        // Logs are diagnostic and never used to remove measurements.
                        if(result->triangleCount()>0 && Clock::now()>=analyzeAt) {
                            const auto planes=FindLivePlanes(result->mesh);
                            LOGI("LIVE PLANES candidates=%zu (not semantic labels)",planes.size());
                            for(size_t i=0;i<std::min<size_t>(planes.size(),6);++i) {
                                const auto& p=planes[i];
                                LOGI("LIVE PLANE %zu %s normal=(%.2f,%.2f,%.2f) offset=%.2fm support~%.2fm2 span~%.2fx%.2fm",
                                    i+1,p.horizontal?"HORIZONTAL":"VERTICAL",p.normal.x,p.normal.y,p.normal.z,
                                    p.offset,p.observedArea,p.spanU,p.spanV);
                            }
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
    bool stopping_=false,accepting_=false;
};
