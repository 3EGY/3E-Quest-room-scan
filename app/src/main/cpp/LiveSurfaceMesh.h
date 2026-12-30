#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "ScanPointCloud.h"
#include "RoomMeshLoader.h"
#include "DepthObservation.h"

// An organized observation from a real depth image. Invalid/missing rays are
// never extrapolated. All valid points remain in the original scan cloud.
struct DepthGridSample {
    uint32_t index = ScanPointCloud::kInvalidIndex;
    XrVector3f point{};
    float axial = 0.0f;
    bool valid() const { return index != ScanPointCloud::kInvalidIndex; }
};

// Incremental observed-surface mesh, NOT a watertight or semantic model.
// Uses the same world-locked depth observations as the V0.15 point cloud,
// with a separate geometric weld for the mesh. Adjacent depth samples may
// form triangles; arbitrary proximity alone cannot create a face. No new
// acquisition/range restriction is applied to the original point cloud.
class LiveSurfaceMesh {
public:
    static constexpr size_t kMaxFaces = 600000; // separate from cloud capture budget
    struct OrientationStats {
        size_t horizontal = 0, vertical = 0, other = 0;
    };
    const RoomMeshData& data() const { return mesh_; }
    uint64_t revision() const { return revision_; }
    size_t triangleCount() const { return mesh_.triangleIndices.size()/3; }
    const OrientationStats& orientationStats() const { return stats_; }
    bool full() const { return triangleCount() >= kMaxFaces || seeds_.size()>=kMaxVertices; }
    size_t reductions() const {return reductions_;}
    size_t rejected() const {return rejected_;}
    size_t confirmed() const {return std::count_if(evidence_.begin(),evidence_.end(),[](const Evidence& e){return e.confirmed&&!e.conflicts;});}
    // Before welding a new image, test the old geometry against actual rays.
    // Nearer observations mean occlusion, NOT deletion. Missing depth is unknown.
    void validate(const std::vector<DepthGridSample>& grid,int w,int h,const DepthObservation& camera) {
        camera_=camera;
        if(!camera.valid||grid.size()!=size_t(w)*h)return;
        bool prune=false;
        for(uint32_t i=0;i<seeds_.size();++i) {
            const auto p=vertex(i);int x,y;float z;
            if(!camera.project(p,w,h,x,y,z))continue;
            auto& e=evidence_[i];
            const float tol=std::max(.045f,z*.025f);
            int agree=0,far=0;
            for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
                const auto& s=grid[(y+dy)*w+x+dx];
                if(!s.valid())continue;
                if(std::abs(s.axial-z)<=tol)++agree;
                if(s.axial>z+std::max(.12f,z*.045f))++far;
            }
            const bool moved=!e.seen||distance2(e.first,camera.origin)>.12f*.12f;
            if(agree>=3) {
                if(!e.seen){e.seen=true;e.first=camera.origin;}
                else if(moved&&z<=4.5f&&!e.confirmed){e.confirmed=true;changed_=true;}
                if(e.conflicts){e.conflicts=0;changed_=true;}
            } else if(far==9) {
                // A full 3x3 patch sees clear space behind this old surface.
                // Require a second independent camera position before removing it.
                if(!e.conflicts||distance2(e.lastConflict,camera.origin)>.10f*.10f) {
                    e.lastConflict=camera.origin;e.conflicts=std::min<int>(2,e.conflicts+1);
                    changed_=true;if(e.conflicts>=2)prune=true;
                }
            }
            color(i);
        }
        if(prune) {
            const auto before=triangleCount();
            rebuild(0.f,true);
            rejected_+=before-triangleCount();
        }
    }
    // Reduce only existing observed triangles at capacity; never create faces
    // across unobserved depth. Compact progressively instead of freezing at a
    // fixed first-room limit. Keep original raw cloud independent.
    void makeRoom() {
        if(triangleCount()<kMaxFaces-20000&&seeds_.size()<kMaxVertices-20000)return;
        if(frame_-lastReductionFrame_<12&&lastReductionFrame_!=0)return;
        lastReductionFrame_=frame_;
        for(float cell:{.045f,.065f,.09f,.12f}) {
            rebuild(cell,false);++reductions_;
            if(triangleCount()<kMaxFaces-40000&&seeds_.size()<kMaxVertices-40000)break;
        }
    }
    void restore(const RoomMeshData& source) {
        clearStorage();
        mesh_=source;
        for(uint32_t i=0;i<mesh_.vertexCount();++i) {
            auto p=vertex(i);seeds_.push_back(p);weights_.push_back(1);stamps_.push_back(0);
            evidence_.push_back({}); // require fresh observations after localization
            color(i);weldGrid_[cellFor(p,kWeldCell)].push_back(i);
        }
        rebuild(0.f,false);++revision_;
    }

    void beginFrame() {
        changed_ = false;
        if (++frame_ == 0) { // Avoid a stale per-vertex stamp on wraparound.
            std::fill(stamps_.begin(), stamps_.end(), 0u);
            frame_ = 1;
        }
    }

    // Weld by actual distance, not just a voxel key: two almost identical
    // observations can straddle a voxel boundary when the head turns. The
    // original V0.15 raw points stay untouched.
    uint32_t observe(uint32_t rawIndex, const XrVector3f& p) {
        constexpr uint32_t invalid=ScanPointCloud::kInvalidIndex;
        if(rawIndex==invalid)return invalid;
        uint32_t index=invalid;
        constexpr float radius2=kWeldRadius*kWeldRadius;
        {
            index=invalid;
            float best=radius2;
            const Cell cell=cellFor(p,kWeldCell);
            for(int z=-1;z<=1;++z) for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
                auto found=weldGrid_.find({cell.x+x,cell.y+y,cell.z+z});
                if(found==weldGrid_.end()) continue;
                for(auto i:found->second) {
                    const float d=distance2(seeds_[i],p);
                    if(d<=best) {best=d;index=i;}
                }
            }
            if(index==invalid) {
                if(seeds_.size()>=kMaxVertices) return invalid;
                index=static_cast<uint32_t>(seeds_.size());
                seeds_.push_back(p);
                weldGrid_[cell].push_back(index);
                mesh_.vertices.insert(mesh_.vertices.end(),{p.x,p.y,p.z,0.28f,1.0f,0.48f});
                weights_.push_back(0);
                stamps_.push_back(0);
                Evidence e;e.seen=camera_.valid;e.first=camera_.origin;
                evidence_.push_back(e);color(index);
                changed_=true;
            }
        }
        // One observation per mesh vertex per image. The initial seed never
        // moves (stable spatial hash); the rendered vertex is lightly averaged.
        if (stamps_[index]!=frame_) {
            stamps_[index]=frame_;
            auto& count=weights_[index];
            const float alpha=1.0f/static_cast<float>(std::min<int>(count+1,12));
            count=static_cast<uint8_t>(std::min<int>(count+1,12));
            float* v=&mesh_.vertices[static_cast<size_t>(index)*6];
            const XrVector3f delta{(p.x-v[0])*alpha,(p.y-v[1])*alpha,(p.z-v[2])*alpha};
            v[0]+=delta.x; v[1]+=delta.y; v[2]+=delta.z;
            if(delta.x*delta.x+delta.y*delta.y+delta.z*delta.z>0.000001f) changed_=true;
        }
        return index;
    }

    // The two possible diagonals of each 2x2 depth cell are evaluated. Prefer
    // the split with more valid faces, then the shorter diagonal. This keeps
    // legitimate corners while rejecting jumps through foreground/background.
    void triangulate(const std::vector<DepthGridSample>& grid, int w, int h) {
        if (w < 2 || h < 2 || grid.size() < static_cast<size_t>(w)*h) return;
        for (int y=0; y<h-1 && !full(); ++y) {
            for (int x=0; x<w-1 && !full(); ++x) {
                const auto& a=grid[y*w+x];
                const auto& b=grid[y*w+x+1];
                const auto& c=grid[(y+1)*w+x];
                const auto& d=grid[(y+1)*w+x+1];
                const bool ad1=validTriangle(a,b,d), ad2=validTriangle(a,d,c);
                const bool bc1=validTriangle(a,b,c), bc2=validTriangle(b,d,c);
                const int ad=int(ad1)+int(ad2), bc=int(bc1)+int(bc2);
                if (ad==0 && bc==0) continue;
                if (ad>bc || (ad==bc && distance2(a.point,d.point)<=distance2(b.point,c.point))) {
                    if (ad1) insertFace(a.index,b.index,d.index);
                    if (ad2) insertFace(a.index,d.index,c.index);
                } else {
                    if (bc1) insertFace(a.index,b.index,c.index);
                    if (bc2) insertFace(b.index,d.index,c.index);
                }
            }
        }
    }

    void endFrame() { if (changed_) ++revision_; }

    // Apply the same rigid transform to all mesh positions when the fallback
    // reference changes, then rebuild the spatial index. The usual anchor
    // path never needs to move either the cloud or the mesh.
    void rebase(const XrPosef& pose) {
        const Mat4 m=Mat4ViewFromPose(pose);
        auto transform=[&](const XrVector3f& p){
            return XrVector3f{m.m[0]*p.x+m.m[4]*p.y+m.m[8]*p.z+m.m[12],
                m.m[1]*p.x+m.m[5]*p.y+m.m[9]*p.z+m.m[13],
                m.m[2]*p.x+m.m[6]*p.y+m.m[10]*p.z+m.m[14]};
        };
        for(uint32_t i=0;i<seeds_.size();++i) {
            const auto p=transform(vertex(i));seeds_[i]=p;
            const size_t j=static_cast<size_t>(i)*6;
            mesh_.vertices[j]=p.x;mesh_.vertices[j+1]=p.y;mesh_.vertices[j+2]=p.z;
            evidence_[i]=Evidence{};color(i);
        }
        rebuild(0.f,false);
        ++revision_;
    }

    void clear() { clearStorage(); ++revision_; }

private:
    struct Cell {
        int32_t x,y,z;
        bool operator==(const Cell& o) const {return x==o.x&&y==o.y&&z==o.z;}
    };
    struct CellHash {
        size_t operator()(const Cell& q) const {
            return (uint32_t(q.x)*73856093u)^(uint32_t(q.y)*19349663u)^(uint32_t(q.z)*83492791u);
        }
    };
    struct Evidence {XrVector3f first{},lastConflict{};bool seen=false,confirmed=false;uint8_t conflicts=0;};
    static constexpr size_t kMaxVertices=600000;
    static constexpr float kWeldRadius=0.025f;
    static constexpr float kWeldCell=0.04f;
    static constexpr float kFaceCell=0.10f;
    static constexpr float kFacePadding=0.03f;
    static Cell cellFor(const XrVector3f& p,float size) {
        return {static_cast<int32_t>(std::floor(p.x/size)),static_cast<int32_t>(std::floor(p.y/size)),
                static_cast<int32_t>(std::floor(p.z/size))};
    }
    struct Bounds { Cell lo,hi; };
    static Bounds faceBounds(const XrVector3f& p,const XrVector3f& q,const XrVector3f& r) {
        return {cellFor({std::min({p.x,q.x,r.x})-kFacePadding,std::min({p.y,q.y,r.y})-kFacePadding,
                         std::min({p.z,q.z,r.z})-kFacePadding},kFaceCell),
                cellFor({std::max({p.x,q.x,r.x})+kFacePadding,std::max({p.y,q.y,r.y})+kFacePadding,
                         std::max({p.z,q.z,r.z})+kFacePadding},kFaceCell)};
    }
    struct P2 {float x,y;};
    static P2 project(const XrVector3f& p,uint8_t axis) {
        return axis==0?P2{p.y,p.z}:axis==1?P2{p.x,p.z}:P2{p.x,p.y};
    }
    static float cross2(P2 a,P2 b,P2 c) {
        return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
    }
    static float area2(const std::array<P2,3>& t) {return std::abs(cross2(t[0],t[1],t[2]))*.5f;}
    static float overlapArea(const std::array<P2,3>& a,const std::array<P2,3>& b) {
        // Clip one projected triangle against the other's three half-planes.
        // Shared edges have zero area, so adjacent valid triangles are kept.
        P2 in[8],out[8];int count=3;
        for(int i=0;i<3;++i)in[i]=a[i];
        const float sign=cross2(b[0],b[1],b[2])>=0?1.f:-1.f;
        for(int edge=0;edge<3&&count;++edge) {
            int n=0;
            const P2 u=b[edge],v=b[(edge+1)%3];
            P2 prev=in[count-1];
            float dp=sign*cross2(u,v,prev);
            for(int i=0;i<count;++i){
                const P2 cur=in[i];const float dc=sign*cross2(u,v,cur);
                const bool pin=dp>=-1e-9f,cin=dc>=-1e-9f;
                if(pin!=cin){
                    const float denom=dp-dc;
                    const float t=std::abs(denom)>1e-12f?std::clamp(dp/denom,0.f,1.f):0.f;
                    if(n<8)out[n++]={prev.x+(cur.x-prev.x)*t,prev.y+(cur.y-prev.y)*t};
                }
                if(cin&&n<8)out[n++]=cur;
                prev=cur;dp=dc;
            }
            count=n;for(int i=0;i<count;++i)in[i]=out[i];
        }
        if(count<3)return 0;
        // Relative coordinates avoid loss of precision far from the origin.
        float area=0;
        for(int i=1;i+1<count;++i)area+=cross2(in[0],in[i],in[i+1]);
        return std::abs(area)*.5f;
    }
    struct Face {
        uint32_t a,b,c;
        bool operator==(const Face& o) const { return a==o.a && b==o.b && c==o.c; }
    };
    struct FaceHash {
        size_t operator()(const Face& f) const {
            return (uint64_t(f.a)*73856093ull) ^ (uint64_t(f.b)*19349663ull) ^ (uint64_t(f.c)*83492791ull);
        }
    };
    struct Bucket {
        int32_t x,y,z;
        uint8_t axis;
        bool operator==(const Bucket& o) const { return x==o.x && y==o.y && z==o.z && axis==o.axis; }
    };
    struct BucketHash {
        size_t operator()(const Bucket& q) const {
            return (uint32_t(q.x)*73856093u)^(uint32_t(q.y)*19349663u)^(uint32_t(q.z)*83492791u)^(uint32_t(q.axis)*2654435761u);
        }
    };
    static constexpr uint8_t kMaxFacesPerBucket = 4;
    static float distance2(const XrVector3f& a,const XrVector3f& b) {
        const float x=a.x-b.x,y=a.y-b.y,z=a.z-b.z;
        return x*x+y*y+z*z;
    }
    static XrVector3f cross(const XrVector3f& a,const XrVector3f& b,const XrVector3f& c) {
        const float x=b.x-a.x, y=b.y-a.y, z=b.z-a.z;
        const float u=c.x-a.x, v=c.y-a.y, w=c.z-a.z;
        return {y*w-z*v,z*u-x*w,x*v-y*u};
    }
    static bool validEdge(const DepthGridSample& a,const DepthGridSample& b) {
        const float z=std::min(a.axial,b.axial);
        if (!(z>=0.2f && z<=6.0f)) return false;
        // Range-relative thresholds: a far depth pixel covers more space.
        const float jump=std::max(0.08f,0.035f*z);
        const float edge=std::max(0.095f,0.05f*z);
        return std::abs(a.axial-b.axial)<=jump && distance2(a.point,b.point)<=edge*edge;
    }
    static bool validTriangle(const DepthGridSample& a,const DepthGridSample& b,const DepthGridSample& c) {
        return a.valid()&&b.valid()&&c.valid()&&a.index!=b.index&&a.index!=c.index&&b.index!=c.index&&
               validEdge(a,b)&&validEdge(a,c)&&validEdge(b,c);
    }
    XrVector3f vertex(uint32_t i) const {
        const auto j=static_cast<size_t>(i)*6;
        return {mesh_.vertices[j],mesh_.vertices[j+1],mesh_.vertices[j+2]};
    }
    bool excessiveOverlap(const XrVector3f& p,const XrVector3f& q,const XrVector3f& r,
                          XrVector3f n,float len2,uint8_t axis,const Bounds& bounds) {
        const float len=std::sqrt(len2);n={n.x/len,n.y/len,n.z/len};
        const std::array<P2,3> projected{project(p,axis),project(q,axis),project(r,axis)};
        const float area=area2(projected);
        if(area<=1e-9f)return true;
        if(++queryStamp_==0){std::fill(seenFaces_.begin(),seenFaces_.end(),0u);queryStamp_=1;}
        float covered=0.0f;
        for(int z=bounds.lo.z;z<=bounds.hi.z;++z)for(int y=bounds.lo.y;y<=bounds.hi.y;++y)
        for(int x=bounds.lo.x;x<=bounds.hi.x;++x) {
            auto hit=faceGrid_.find({x,y,z});if(hit==faceGrid_.end())continue;
            for(uint32_t id:hit->second) {
                if(seenFaces_[id]==queryStamp_)continue;
                seenFaces_[id]=queryStamp_;
                const size_t k=static_cast<size_t>(id)*3;
                const auto a=vertex(mesh_.triangleIndices[k]),b=vertex(mesh_.triangleIndices[k+1]),c=vertex(mesh_.triangleIndices[k+2]);
                const auto m=cross(a,b,c);
                const float mlen=std::sqrt(m.x*m.x+m.y*m.y+m.z*m.z);
                if(mlen<1e-6f||std::abs(n.x*m.x+n.y*m.y+n.z*m.z)<0.96f*mlen)continue;
                auto planeDistance=[&](const XrVector3f& v){return std::abs(n.x*(v.x-p.x)+n.y*(v.y-p.y)+n.z*(v.z-p.z));};
                if(std::max({planeDistance(a),planeDistance(b),planeDistance(c)})>0.022f)continue;
                covered+=overlapArea(projected,{project(a,axis),project(b,axis),project(c,axis)});
                if(covered>=area*.30f)return true;
            }
        }
        return false;
    }
    void addEdge(uint32_t a,uint32_t b) {
        if (a>b) std::swap(a,b);
        const uint64_t key=(uint64_t(a)<<32)|b;
        if (edges_.insert(key).second) {
            mesh_.lineIndices.push_back(a);
            mesh_.lineIndices.push_back(b);
        }
    }
    void insertFace(uint32_t a,uint32_t b,uint32_t c) {
        if (full() || a==b||b==c||a==c ||
            a>=mesh_.vertexCount()||b>=mesh_.vertexCount()||c>=mesh_.vertexCount()) return;
        std::array<uint32_t,3> order{a,b,c};
        std::sort(order.begin(),order.end());
        const Face face{order[0],order[1],order[2]};
        if (faces_.find(face)!=faces_.end()) return;
        const auto p=vertex(a), q=vertex(b), r=vertex(c);
        const auto n=cross(p,q,r);
        const float len2=n.x*n.x+n.y*n.y+n.z*n.z;
        if (!std::isfinite(len2)||len2<0.00000001f) return;
        const float nx=std::abs(n.x), ny=std::abs(n.y), nz=std::abs(n.z);
        const uint8_t axis = nx>=ny && nx>=nz ? 0 : (ny>=nz ? 1 : 2);
        constexpr float bucketSize=ScanPointCloud::kVoxelSize;
        const Bucket key{
            static_cast<int32_t>(std::floor((p.x+q.x+r.x)/(3*bucketSize))),
            static_cast<int32_t>(std::floor((p.y+q.y+r.y)/(3*bucketSize))),
            static_cast<int32_t>(std::floor((p.z+q.z+r.z)/(3*bucketSize))), axis};
        auto& coverage=buckets_[key];
        // Bound near-duplicate face accumulation in the same location and
        // orientation while allowing orthogonal surfaces to meet at corners.
        if (coverage>=kMaxFacesPerBucket) return;
        const auto bounds=faceBounds(p,q,r);
        if (excessiveOverlap(p,q,r,n,len2,axis,bounds)) return;
        appendFace(a,b,c,face,key,bounds,n,len2);
    }
    void appendFace(uint32_t a,uint32_t b,uint32_t c,const Face& face,const Bucket& key,const Bounds& bounds,const XrVector3f& n,float len2) {
        ++buckets_[key];
        faces_.insert(face);
        const uint32_t faceId=static_cast<uint32_t>(triangleCount());
        mesh_.triangleIndices.insert(mesh_.triangleIndices.end(),{a,b,c});
        seenFaces_.push_back(0);
        for(int z=bounds.lo.z;z<=bounds.hi.z;++z)for(int y=bounds.lo.y;y<=bounds.hi.y;++y)
        for(int x=bounds.lo.x;x<=bounds.hi.x;++x)
            faceGrid_[{x,y,z}].push_back(faceId);
        addEdge(a,b); addEdge(b,c); addEdge(c,a);
        const float up=std::abs(n.y)/std::sqrt(len2);
        if (up>=0.90f) ++stats_.horizontal;
        else if (up<=0.20f) ++stats_.vertical;
        else ++stats_.other;
        changed_=true;
    }
    void color(uint32_t i) {
        auto& e=evidence_[i];float* v=&mesh_.vertices[size_t(i)*6];
        if(e.conflicts){v[3]=1;v[4]=.22f;v[5]=.15f;}
        else if(e.confirmed){v[3]=.28f;v[4]=1;v[5]=.48f;}
        else {v[3]=1;v[4]=.67f;v[5]=.12f;}
    }
    void rebuild(float cluster,bool removeConflicts) {
        const auto old=std::move(mesh_);
        const auto oldEvidence=std::move(evidence_);
        const size_t count=old.vertexCount();
        std::vector<uint32_t> remap(count,ScanPointCloud::kInvalidIndex);
        mesh_={};seeds_.clear();weights_.clear();stamps_.clear();evidence_.clear();
        faces_.clear();edges_.clear();buckets_.clear();weldGrid_.clear();faceGrid_.clear();seenFaces_.clear();
        stats_={};queryStamp_=0;
        std::unordered_map<Cell,uint32_t,CellHash> merged;
        auto mapVertex=[&](uint32_t oldId){
            auto& out=remap[oldId];if(out!=ScanPointCloud::kInvalidIndex)return out;
            const size_t j=size_t(oldId)*6;
            XrVector3f p{old.vertices[j],old.vertices[j+1],old.vertices[j+2]};
            Cell cell{};
            if(cluster>0) {
                cell=cellFor(p,cluster);
                auto hit=merged.find(cell);
                if(hit!=merged.end()&&distance2(vertex(hit->second),p)<=cluster*cluster) {
                    out=hit->second;evidence_[out].confirmed=false;evidence_[out].seen=false;color(out);return out;
                }
            }
            out=mesh_.vertexCount();mesh_.vertices.insert(mesh_.vertices.end(),old.vertices.begin()+j,old.vertices.begin()+j+6);
            seeds_.push_back(p);weights_.push_back(1);stamps_.push_back(0);
            evidence_.push_back(oldEvidence[oldId]);color(out);
            weldGrid_[cellFor(p,kWeldCell)].push_back(out);
            if(cluster>0)merged.emplace(cell,out);
            return out;
        };
        for(size_t i=0;i+2<old.triangleIndices.size();i+=3){
            auto a=old.triangleIndices[i],b=old.triangleIndices[i+1],c=old.triangleIndices[i+2];
            if(a>=count||b>=count||c>=count)continue;
            if(removeConflicts&&(oldEvidence[a].conflicts>=2||oldEvidence[b].conflicts>=2||oldEvidence[c].conflicts>=2))continue;
            a=mapVertex(a);b=mapVertex(b);c=mapVertex(c);
            if(a==b||a==c||b==c)continue;
            std::array<uint32_t,3> order{a,b,c};std::sort(order.begin(),order.end());Face face{order[0],order[1],order[2]};
            if(faces_.count(face))continue;
            auto p=vertex(a),q=vertex(b),r=vertex(c);const auto n=cross(p,q,r);
            const float len2=n.x*n.x+n.y*n.y+n.z*n.z;if(len2<1e-8f)continue;
            const float nx=std::abs(n.x),ny=std::abs(n.y),nz=std::abs(n.z);
            const uint8_t axis=nx>=ny&&nx>=nz?0:ny>=nz?1:2;
            constexpr float bs=ScanPointCloud::kVoxelSize;
            Bucket key{int(std::floor((p.x+q.x+r.x)/(3*bs))),int(std::floor((p.y+q.y+r.y)/(3*bs))),int(std::floor((p.z+q.z+r.z)/(3*bs))),axis};
            appendFace(a,b,c,face,key,faceBounds(p,q,r),n,len2);
        }
        changed_=true;
    }
    void clearStorage() {
        mesh_.vertices.clear(); mesh_.triangleIndices.clear(); mesh_.lineIndices.clear();
        faces_.clear(); edges_.clear(); buckets_.clear(); weights_.clear(); stamps_.clear();
        seeds_.clear();evidence_.clear();weldGrid_.clear();faceGrid_.clear();seenFaces_.clear();
        stats_={}; frame_=queryStamp_=0; changed_=false;reductions_=rejected_=0;lastReductionFrame_=0;camera_={};
    }
    RoomMeshData mesh_;
    std::unordered_set<Face,FaceHash> faces_;
    std::unordered_set<uint64_t> edges_;
    std::unordered_map<Bucket,uint32_t,BucketHash> buckets_;
    std::vector<XrVector3f> seeds_;
    std::vector<Evidence> evidence_;
    DepthObservation camera_{};
    size_t reductions_=0,rejected_=0;uint32_t lastReductionFrame_=0;
    std::unordered_map<Cell,std::vector<uint32_t>,CellHash> weldGrid_,faceGrid_;
    std::vector<uint32_t> seenFaces_;
    uint32_t queryStamp_=0;
    std::vector<uint8_t> weights_;
    std::vector<uint32_t> stamps_;
    OrientationStats stats_{};
    uint32_t frame_=0;
    uint64_t revision_=0;
    bool changed_=false;
};
