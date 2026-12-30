#pragma once
#include <array>
#include <sstream>
#include <iomanip>
#include "LivePlaneAnalysis.h"

// Build measured plan candidates. Never infer a wall merely from empty space.
// Each wall run has observed near-plane points. Openings require an observed
// farther surface, two side jambs and a lintel; classification is provisional.
inline std::string BuildScanPlan(const RoomMeshData& mesh,size_t rawCount,size_t confirmed,size_t rejected,size_t reductions,bool full) {
    const auto planes=FindLivePlanes(mesh);
    float floor=1e9f;
    for(const auto& p:planes)if(p.horizontal&&p.observedArea>1.f)floor=std::min(floor,p.offset);
    const bool hasFloor=floor<1e8f;
    std::ostringstream out;out<<std::fixed<<std::setprecision(3);
    out<<"{\"points\":"<<rawCount<<",\"triangles\":"<<mesh.triangleIndices.size()/3
       <<",\"confirmed\":"<<confirmed<<",\"rejected\":"<<rejected<<",\"reductions\":"<<reductions
       <<",\"capacity\":"<<(full?"true":"false")<<",\"floor\":"<<(hasFloor?floor:0)<<",\"hasFloor\":"<<(hasFloor?"true":"false")<<",\"walls\":[";
    const size_t vertexStep=6*std::max<size_t>(1,(mesh.vertexCount()+200000-1)/200000);
    bool comma=false;
    for(const auto& p:planes) {
        if(p.horizontal||p.spanU<.45f||p.spanV<1.0f||p.observedArea<.65f)continue;
        constexpr float cell=.12f;
        const int w=int(std::ceil(p.spanU/cell))+1,h=int(std::ceil(p.spanV/cell))+1;
        if(w<4||h<6||w>500||h>100)continue;
        // Wall candidates only; marked as observed, not semantic certainty.
        std::vector<uint8_t> wall(size_t(w)*h);
        const float ux=-p.normal.z,uz=p.normal.x;
        for(size_t i=0;i+5<mesh.vertices.size();i+=vertexStep) {
            const float x=mesh.vertices[i],y=mesh.vertices[i+1],z=mesh.vertices[i+2];
            // Contradicted red samples cannot support a plane/opening.
            if(mesh.vertices[i+3]>.9f&&mesh.vertices[i+4]<.4f)continue;
            const int u=int(std::floor((ux*x+uz*z-p.minU)/cell)),v=int(std::floor((y-p.minV)/cell));
            if(u<0||u>=w||v<0||v>=h)continue;
            const float d=std::abs(p.normal.x*x+p.normal.z*z-p.offset);
            if(d<.075f)wall[v*w+u]=1;
        }
        std::vector<int> support(w);
        for(int u=0;u<w;++u)for(int v=0;v<h;++v)support[u]+=wall[v*w+u];
        // Split distant coplanar parts: do not draw a wall between two rooms.
        auto point=[&](float u){return std::array<float,2>{p.normal.x*p.offset+ux*u,p.normal.z*p.offset+uz*u};};
        for(int u=0;u<w;) {
            while(u<w&&support[u]<2)++u;
            int start=u,last=u;
            while(u<w){if(support[u]>=2)last=u;else if(u-last>2)break;++u;}
            if(start>=w)break;
            if(last-start<2)continue;
            auto a=point(p.minU+start*cell),b=point(std::min(p.maxU,p.minU+(last+1)*cell));
            if(comma)out<<',';comma=true;
            out<<"{\"a\":["<<a[0]<<','<<a[1]<<"],\"b\":["<<b[0]<<','<<b[1]<<"],\"bottom\":"<<p.minV<<",\"top\":"<<p.maxV<<"}";
        }
    }
    out<<"],\"openings\":[";
    comma=false;
    // Rectangular vertical wall gaps with actual off-plane geometry and a
    // measured side/top border. Unknown or occluded cells alone never qualify.
    for(const auto& p:planes) {
        if(p.horizontal||p.spanU<1.4f||p.spanV<1.4f||p.observedArea<1.3f)continue;
        constexpr float c=.15f;
        const int w=int(std::ceil(p.spanU/c))+1,h=int(std::ceil(p.spanV/c))+1;
        if(w<8||h<10||w>350||h>80)continue;
        std::vector<uint8_t> wall(size_t(w)*h),off(size_t(w)*h),seen(size_t(w)*h);
        const float ux=-p.normal.z,uz=p.normal.x;
        for(size_t j=0;j+5<mesh.vertices.size();j+=vertexStep){
            const float x=mesh.vertices[j],y=mesh.vertices[j+1],z=mesh.vertices[j+2];
            if(mesh.vertices[j+3]>.9f&&mesh.vertices[j+4]<.4f)continue;
            int u=int(std::floor((ux*x+uz*z-p.minU)/c)),v=int(std::floor((y-p.minV)/c));
            if(u<0||u>=w||v<0||v>=h)continue;
            float d=std::abs(p.normal.x*x+p.normal.z*z-p.offset);
            if(d<.09f)wall[v*w+u]=1;
            else if(d>.35f&&d<2.5f)off[v*w+u]=1;
        }
        for(int v=0;v<h;++v)for(int u=1;u<w-1;++u){
            int index=v*w+u;if(wall[index]||seen[index])continue;
            std::vector<int> q{index};seen[index]=1;
            int lo=u,hi=u,bottom=v,top=v,count=0,other=0;
            for(size_t k=0;k<q.size();++k){
                int a=q[k]%w,b=q[k]/w;++count;other+=off[q[k]];
                lo=std::min(lo,a);hi=std::max(hi,a);bottom=std::min(bottom,b);top=std::max(top,b);
                for(auto d:std::array<std::array<int,2>,4>{{{{1,0}},{{-1,0}},{{0,1}},{{0,-1}}}}){
                    int x=a+d[0],y=b+d[1];if(x<0||x>=w||y<0||y>=h)continue;int t=y*w+x;
                    if(!wall[t]&&!seen[t]){seen[t]=1;q.push_back(t);}
                }
            }
            int width=hi-lo+1,height=top-bottom+1;
            if(lo==0||hi==w-1||top==h-1||width<4||width>17||height<4||height>19||
                count<float(width*height)*.72f||other<count*.15f)continue;
            int jamb1=0,jamb2=0,lintel=0,sill=0;
            for(int y=bottom;y<=top;++y){jamb1+=wall[y*w+lo-1];jamb2+=wall[y*w+hi+1];}
            for(int x=lo;x<=hi;++x){lintel+=wall[(top+1)*w+x];if(bottom>0)sill+=wall[(bottom-1)*w+x];}
            if(jamb1<height*.60f||jamb2<height*.60f||lintel<width*.60f)continue;
            const float bottomY=p.minV+bottom*c,topY=p.minV+(top+1)*c;
            bool door=hasFloor&&std::abs(bottomY-floor)<.30f&&topY-bottomY>1.65f;
            bool window=hasFloor&&bottomY-floor>.40f&&sill>=width*.60f;
            if(!door&&!window)continue;
            float a=p.minU+lo*c,b=p.minU+(hi+1)*c;
            if(comma)out<<',';comma=true;
            out<<"{\"type\":\""<<(door?"door?":"window?")<<"\",\"a\":["<<p.normal.x*p.offset+ux*a<<','<<p.normal.z*p.offset+uz*a
               <<"],\"b\":["<<p.normal.x*p.offset+ux*b<<','<<p.normal.z*p.offset+uz*b<<"],\"bottom\":"<<bottomY<<",\"top\":"<<topY<<"}";
        }
    }
    out<<"],\"planes\":"<<planes.size()<<"}";
    return out.str();
}
