#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include "RoomMeshLoader.h"

// Preliminary plane hypotheses from observed surface triangles. These are
// geometric support estimates; no door/window or room semantic classification.
struct LivePlaneCandidate {
    bool horizontal=false;
    XrVector3f normal{};
    float offset=0;
    float observedArea=0;
    float spanU=0, spanV=0;
    float minU=0,maxU=0,minV=0,maxV=0;
    size_t supportingSamples=0;
};

inline std::vector<LivePlaneCandidate> FindLivePlanes(const RoomMeshData& mesh) {
    struct Observation { XrVector3f center,normal; float area; bool horizontal; };
    struct Seed {
        XrVector3f normalSum{}, centerSum{};
        float weight=0;
        bool horizontal=false;
    };
    struct WorkPlane {
        LivePlaneCandidate p;
        XrVector3f centerSum{},normalSum{};
        float minU=1e9f,maxU=-1e9f,minV=1e9f,maxV=-1e9f;
    };
    auto dot=[](const XrVector3f& a,const XrVector3f& b){return a.x*b.x+a.y*b.y+a.z*b.z;};
    auto normalize=[](XrVector3f p){
        float n=std::sqrt(p.x*p.x+p.y*p.y+p.z*p.z);
        if(n>1e-7f)return XrVector3f{p.x/n,p.y/n,p.z/n};
        return XrVector3f{};
    };
    auto vertex=[&](uint32_t i){
        const size_t k=static_cast<size_t>(i)*6;
        return XrVector3f{mesh.vertices[k],mesh.vertices[k+1],mesh.vertices[k+2]};
    };
    std::vector<Observation> observations;
    constexpr size_t maxSamples=40000;
    constexpr float pi=3.14159265358979323846f;
    const size_t triangleCount=mesh.triangleIndices.size()/3;
    const size_t stride=std::max<size_t>(1,(triangleCount+maxSamples-1)/maxSamples);
    observations.reserve(std::min(triangleCount,maxSamples));
    std::unordered_map<uint64_t,Seed> seeds;
    for(size_t t=0;t<triangleCount;t+=stride){
        const uint32_t a=mesh.triangleIndices[t*3],b=mesh.triangleIndices[t*3+1],c=mesh.triangleIndices[t*3+2];
        if(a>=mesh.vertexCount()||b>=mesh.vertexCount()||c>=mesh.vertexCount())continue;
        auto conflict=[&](uint32_t x){return mesh.vertices[x*6+3]>.9f&&mesh.vertices[x*6+4]<.4f;};
        if(conflict(a)||conflict(b)||conflict(c))continue;
        const auto p=vertex(a),q=vertex(b),r=vertex(c);
        const float x=q.x-p.x,y=q.y-p.y,z=q.z-p.z,u=r.x-p.x,v=r.y-p.y,w=r.z-p.z;
        const XrVector3f cross{y*w-z*v,z*u-x*w,x*v-y*u};
        const float len=std::sqrt(dot(cross,cross));
        if(!std::isfinite(len)||len<1e-7f)continue;
        XrVector3f n{cross.x/len,cross.y/len,cross.z/len};
        const bool horizontal=std::abs(n.y)>=.94f;
        if(!horizontal && std::abs(n.y)>.22f)continue;
        if(horizontal)n={0,1,0};
        else {
            n=normalize({n.x,0,n.z});
            if(n.x<0 || (std::abs(n.x)<1e-5f&&n.z<0))n={-n.x,0,-n.z};
        }
        const XrVector3f center{(p.x+q.x+r.x)/3,(p.y+q.y+r.y)/3,(p.z+q.z+r.z)/3};
        // 10-degree azimuth bins for vertical candidates, 8 cm offset bins.
        // Fit and validate the best hypotheses against all sampled faces below.
        const int angle=horizontal?19:std::clamp(static_cast<int>(std::lround(std::atan2(n.z,n.x)/(pi/18)))+9,0,18);
        const XrVector3f binN=horizontal?XrVector3f{0,1,0}:
            XrVector3f{std::cos((angle-9)*pi/18),0,std::sin((angle-9)*pi/18)};
        const int32_t dist=static_cast<int32_t>(std::lround(dot(center,binN)/.08f));
        const uint64_t key=(uint64_t(angle)<<32)|uint32_t(dist);
        const float weight=len*.5f*static_cast<float>(stride);
        auto& seed=seeds[key];
        seed.weight+=weight;seed.horizontal=horizontal;
        seed.normalSum.x+=n.x*weight;seed.normalSum.y+=n.y*weight;seed.normalSum.z+=n.z*weight;
        seed.centerSum.x+=center.x*weight;seed.centerSum.y+=center.y*weight;seed.centerSum.z+=center.z*weight;
        observations.push_back({center,n,weight,horizontal});
    }
    std::vector<Seed> ordered;
    ordered.reserve(seeds.size());
    for(const auto& entry:seeds)if(entry.second.weight>=.10f)ordered.push_back(entry.second);
    std::sort(ordered.begin(),ordered.end(),[](const Seed& a,const Seed& b){return a.weight>b.weight;});
    std::vector<WorkPlane> candidates;
    for(const auto& seed:ordered){
        if(candidates.size()>=48)break;
        const auto n=normalize(seed.normalSum);
        const XrVector3f center{seed.centerSum.x/seed.weight,seed.centerSum.y/seed.weight,seed.centerSum.z/seed.weight};
        const float d=dot(n,center);
        bool duplicate=false;
        for(const auto& candidate:candidates){
            const auto& p=candidate.p;
            const float alignment=dot(n,p.normal);
            if(seed.horizontal==p.horizontal&&std::abs(alignment)>.985f&&
                std::abs(d-(alignment>=0?p.offset:-p.offset))<.11f){duplicate=true;break;}
        }
        if(!duplicate){
            WorkPlane work;work.p.horizontal=seed.horizontal;work.p.normal=n;work.p.offset=d;
            candidates.push_back(work);
        }
    }
    for(const auto& observation:observations){
        int best=-1;float bestResidual=.065f;
        for(size_t i=0;i<candidates.size();++i){
            const auto& p=candidates[i].p;
            if(p.horizontal!=observation.horizontal||std::abs(dot(p.normal,observation.normal))<.96f)continue;
            const float residual=std::abs(dot(p.normal,observation.center)-p.offset);
            if(residual<bestResidual){bestResidual=residual;best=static_cast<int>(i);}
        }
        if(best<0)continue;
        auto& work=candidates[best];auto& p=work.p;
        p.observedArea+=observation.area;++p.supportingSamples;
        const XrVector3f u=p.horizontal?XrVector3f{1,0,0}:XrVector3f{-p.normal.z,0,p.normal.x};
        const XrVector3f v=p.horizontal?XrVector3f{0,0,1}:XrVector3f{0,1,0};
        const float uCoord=dot(observation.center,u),vCoord=dot(observation.center,v);
        work.minU=std::min(work.minU,uCoord);work.maxU=std::max(work.maxU,uCoord);
        work.minV=std::min(work.minV,vCoord);work.maxV=std::max(work.maxV,vCoord);
        const float sign=dot(p.normal,observation.normal)>=0?1.f:-1.f;
        const float area=observation.area;
        work.centerSum.x+=observation.center.x*area;work.centerSum.y+=observation.center.y*area;work.centerSum.z+=observation.center.z*area;
        work.normalSum.x+=observation.normal.x*area*sign;work.normalSum.y+=observation.normal.y*area*sign;work.normalSum.z+=observation.normal.z*area*sign;
    }
    std::vector<LivePlaneCandidate> result;
    for(auto& work:candidates){
        auto p=work.p;
        if(p.observedArea<.30f||p.supportingSamples<20)continue;
        // Preserve the fitted candidate basis used for its measured extents.
        p.offset=dot(p.normal,{work.centerSum.x/p.observedArea,work.centerSum.y/p.observedArea,work.centerSum.z/p.observedArea});
        p.spanU=work.maxU-work.minU;p.spanV=work.maxV-work.minV;
        p.minU=work.minU;p.maxU=work.maxU;p.minV=work.minV;p.maxV=work.maxV;
        result.push_back(p);
    }
    std::sort(result.begin(),result.end(),[](const auto& a,const auto& b){return a.observedArea>b.observedArea;});
    return result;
}
