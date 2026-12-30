#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
namespace Gonzo3 {
struct Attitude {float w,x,y,z,roll,pitch;};
inline int16_t signed16(const uint8_t* p){return int16_t(uint16_t(p[0]) | uint16_t(p[1])<<8);}
inline bool decodeTilt(const uint8_t *b,Attitude &a){
    float w=signed16(b)/16384.f,x=signed16(b+2)/16384.f;
    float y=signed16(b+4)/16384.f,z=signed16(b+6)/16384.f;
    float norm=sqrtf(w*w+x*x+y*y+z*z);
    if(norm<0.9f || norm>1.1f) return false;
    w/=norm;x/=norm;y/=norm;z/=norm;
    a={w,x,y,z,atan2f(2*(w*x+y*z),1-2*(x*x+y*y))*57.29578f,
        asinf(fmaxf(-1,fminf(1,2*(w*y-z*x))))*57.29578f};
    return true;
}
struct Grid {
    int16_t mm[64];
    uint8_t count[64],status[64];
    bool valid(unsigned i) const {return count[i]==1 && status[i]==5 && mm[i]>0;}
};
// Same byte grouping and quarter-mm units as ST's vl53l5cx_get_ranging_data.
// Walk only complete blocks and require all three arrays for this frame.
inline bool decodeGrid(uint8_t *p,size_t size,Grid &result){
    if(size<16 || size%4) return false;
    for(size_t i=0;i<size;i+=4){
        uint8_t a=p[i],b=p[i+1];
        p[i]=p[i+3];p[i+1]=p[i+2];p[i+2]=b;p[i+3]=a;
    }
    unsigned found=0;
    Grid g{};
    for(size_t i=16;i+4<=size;){
        unsigned type=p[i]&15, count=(p[i]>>4)|(unsigned(p[i+1])<<4);
        uint16_t id=p[i+2]|(uint16_t(p[i+3])<<8);
        size_t bytes=count*((type>1 && type<13)?type:1);
        i+=4;
        if(bytes>size-i) return false;
        if(id==VL53L5CX_NB_TARGET_DETECTED_IDX){
            if(bytes!=64 || (found&1))return false;
            memcpy(g.count,p+i,64); found|=1;
        }else if(id==VL53L5CX_DISTANCE_IDX){
            if(bytes!=128 || (found&2))return false;
            for(unsigned j=0;j<64;j++) g.mm[j]=signed16(p+i+2*j)/4;
            found|=2;
        }else if(id==VL53L5CX_TARGET_STATUS_IDX){
            if(bytes!=64 || (found&4))return false;
            memcpy(g.status,p+i,64); found|=4;
        }
        if(found==7){ result=g; return true; }
        i+=bytes;
    }
    return false;
}
}
