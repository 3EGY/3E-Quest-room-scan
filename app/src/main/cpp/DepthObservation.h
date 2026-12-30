#pragma once
#include <algorithm>
#include <cmath>
#include "Math3D.h"

// The actual depth-camera transform and projection, in scan coordinates.
struct DepthObservation {
    Mat4 cameraFromScan=Mat4Identity();
    XrVector3f origin{};
    float left=0,right=0,bottom=0,top=0;
    bool valid=false;
    static DepthObservation make(const XrPosef& pose,const XrFovf& fov,const Mat4* scanFromReference) {
        DepthObservation o;
        o.cameraFromScan=Mat4ViewFromPose(pose);
        o.origin=pose.position;
        if(scanFromReference) {
            const auto& m=*scanFromReference;
            Mat4 referenceFromScan=Mat4Identity();
            for(int i=0;i<3;++i)for(int j=0;j<3;++j)referenceFromScan.m[i*4+j]=m.m[j*4+i];
            for(int j=0;j<3;++j)referenceFromScan.m[12+j]=-(referenceFromScan.m[j]*m.m[12]+referenceFromScan.m[4+j]*m.m[13]+referenceFromScan.m[8+j]*m.m[14]);
            o.cameraFromScan=Mat4Multiply(o.cameraFromScan,referenceFromScan);
            o.origin={m.m[0]*pose.position.x+m.m[4]*pose.position.y+m.m[8]*pose.position.z+m.m[12],
                      m.m[1]*pose.position.x+m.m[5]*pose.position.y+m.m[9]*pose.position.z+m.m[13],
                      m.m[2]*pose.position.x+m.m[6]*pose.position.y+m.m[10]*pose.position.z+m.m[14]};
        }
        o.left=std::tan(fov.angleLeft);o.right=std::tan(fov.angleRight);
        o.bottom=std::tan(fov.angleDown);o.top=std::tan(fov.angleUp);
        o.valid=o.right>o.left&&o.top>o.bottom;
        return o;
    }
    bool project(XrVector3f p,int w,int h,int& x,int& y,float& z) const {
        if(!valid)return false;
        const auto* m=cameraFromScan.m;
        z=-(m[2]*p.x+m[6]*p.y+m[10]*p.z+m[14]);
        if(z<.2f||z>6.f)return false;
        const float u=((m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12])/z-left)/(right-left);
        const float v=((m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13])/z-bottom)/(top-bottom);
        if(!(u>=0&&u<1&&v>=0&&v<1))return false;
        x=int(u*w);y=int(v*h);
        return x>=1&&x<w-1&&y>=1&&y<h-1;
    }
};
