#pragma once
#include <cstdio>
#include <cstring>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>
#include "RoomMeshLoader.h"
#include "ScanPointCloud.h"

// All content is in a single scan's private Android files directory.
// Atomic rename keeps the previous good checkpoint on unexpected exit.
inline bool AtomicText(const std::string& path,const std::string& value) {
    if(path.empty())return false;
    const std::string temp=path+".tmp";
    std::ofstream out(temp,std::ios::binary|std::ios::trunc);
    if(!out)return false;
    out.write(value.data(),value.size());out.flush();bool ok=out.good();out.close();
    if(ok&&std::rename(temp.c_str(),path.c_str())==0)return true;
    std::remove(temp.c_str());return false;
}
struct ScanArchive {
    std::vector<float> raw;
    RoomMeshData mesh;
    struct Header {char magic[8];uint32_t rawFloats,meshFloats,indices;};
    static constexpr uint32_t maxMeshFloats=600000*6,maxIndices=600000*3;
    bool load(const std::string& dir) {
        if(dir.empty())return false;
        std::ifstream in(dir+"/scan.bin",std::ios::binary|std::ios::ate);
        if(!in)return false;
        const auto size=in.tellg();in.seekg(0);
        Header h{};in.read(reinterpret_cast<char*>(&h),sizeof(h));
        if(!in||std::memcmp(h.magic,"3ESCAN18",8)!=0||h.rawFloats%6||h.meshFloats%6||h.indices%3||
           h.rawFloats>ScanPointCloud::kMaxPoints*6||h.meshFloats>maxMeshFloats||h.indices>maxIndices||
           size!=std::streamoff(sizeof(h)+uint64_t(h.rawFloats+h.meshFloats+h.indices)*4))return false;
        raw.resize(h.rawFloats);mesh.vertices.resize(h.meshFloats);mesh.triangleIndices.resize(h.indices);
        in.read(reinterpret_cast<char*>(raw.data()),raw.size()*4);
        in.read(reinterpret_cast<char*>(mesh.vertices.data()),mesh.vertices.size()*4);
        in.read(reinterpret_cast<char*>(mesh.triangleIndices.data()),mesh.triangleIndices.size()*4);
        if(!in)return false;
        for(float v:raw)if(!std::isfinite(v)||std::abs(v)>10000)return false;
        for(float v:mesh.vertices)if(!std::isfinite(v)||std::abs(v)>10000)return false;
        for(auto i:mesh.triangleIndices)if(i>=mesh.vertexCount())return false;
        return true;
    }
    static bool save(const std::string& dir,const std::vector<float>& raw,const RoomMeshData& mesh) {
        if(dir.empty())return false;
        const auto path=dir+"/scan.bin",temp=path+".tmp";
        Header h{{'3','E','S','C','A','N','1','8'},uint32_t(raw.size()),uint32_t(mesh.vertices.size()),uint32_t(mesh.triangleIndices.size())};
        std::ofstream out(temp,std::ios::binary|std::ios::trunc);
        if(!out)return false;
        out.write(reinterpret_cast<const char*>(&h),sizeof(h));
        out.write(reinterpret_cast<const char*>(raw.data()),raw.size()*4);
        out.write(reinterpret_cast<const char*>(mesh.vertices.data()),mesh.vertices.size()*4);
        out.write(reinterpret_cast<const char*>(mesh.triangleIndices.data()),mesh.triangleIndices.size()*4);
        out.flush();bool ok=out.good();out.close();
        if(ok&&std::rename(temp.c_str(),path.c_str())==0)return true;
        std::remove(temp.c_str());return false;
    }
};
