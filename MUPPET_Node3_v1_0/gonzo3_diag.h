#pragma once
// Gonzo Node 3 bench profile. Sensor coordinates only, no terrain decisions.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "muppet_can.h"
#include "muppet_can_ids.h"
#include "muppet_version.h"
#include "gonzo3_decode.h"

namespace Gonzo3 {
constexpr uint8_t imuAddr=0x28, tofAddr=0x29, rate=5;
constexpr uint16_t heightMm=180;
constexpr uint32_t busHz=400000;
static_assert(VL53L5CX_NB_TARGET_PER_ZONE==1, "Expected one target per zone");
Adafruit_MCP2515 can(PIN_CAN_CS);
SparkFun_VL53L5CX_IO io;
VL53L5CX_Configuration dev{};
Grid grid{};
Attitude attitude{};
bool canOK, imuOK, tofOK, haveTilt, haveGrid, busSeen;
uint32_t tiltAt, gridAt, busAt, frames, badFrames, readUs, maxGap, lastTiltRead;
uint32_t nextTof, nextImu;
uint8_t validZones, calibration;
using BNO=Adafruit_BNO055;

bool imuWrite(uint8_t reg,uint8_t v){
    Wire.beginTransmission(imuAddr);
    Wire.write(reg); Wire.write(v);
    return Wire.endTransmission()==0;
}
bool imuRead(uint8_t reg,uint8_t *out,uint8_t n){
    Wire.beginTransmission(imuAddr); Wire.write(reg);
    if(Wire.endTransmission(false)!=0 || Wire.requestFrom(imuAddr,n)!=n) return false;
    for(uint8_t i=0;i<n;i++) out[i]=Wire.read();
    return true;
}
// Use checked reads and bounded configuration instead of waiting forever
// for a reset in Adafruit_BNO055 1.6.4 begin().
bool startImu(){
    uint8_t id=0, mode=0;
    if(!imuRead(BNO::BNO055_CHIP_ID_ADDR,&id,1) || id!=0xa0) return false;
    if(!imuWrite(BNO::BNO055_PAGE_ID_ADDR,0) ||
       !imuWrite(BNO::BNO055_OPR_MODE_ADDR,OPERATION_MODE_CONFIG)) return false;
    delay(30);
    if(!imuWrite(BNO::BNO055_PWR_MODE_ADDR,0)) return false;
    delay(10);
    if(!imuWrite(BNO::BNO055_OPR_MODE_ADDR,OPERATION_MODE_IMUPLUS)) return false;
    delay(30);
    return imuRead(BNO::BNO055_OPR_MODE_ADDR,&mode,1) && mode==OPERATION_MODE_IMUPLUS;
}
bool readTilt(){
    uint8_t q[8],state[6];
    // 0x35 through 0x3A include calibration, system status and error.
    if(!imuRead(BNO::BNO055_CALIB_STAT_ADDR,state,6) || state[4]!=5 || state[5] ||
       !imuRead(BNO::BNO055_QUATERNION_DATA_W_LSB_ADDR,q,8) || !decodeTilt(q,attitude)) return false;
    calibration=state[0];
    uint32_t now=millis();
    if(haveTilt && now-tiltAt>maxGap) maxGap=now-tiltAt;
    tiltAt=now;
    return true;
}
bool startTof(){
    // Reuse static storage on retries. SparkFun begin() allocates each time.
    dev={};
    dev.platform.VL53L5CX_i2c=&io;
    io.setMaxPacketSize(32);
    uint8_t alive=0,zones=0,hz=0;
    return io.begin(tofAddr,Wire) && !vl53l5cx_is_alive(&dev,&alive) && alive &&
        !vl53l5cx_init(&dev) &&
        !vl53l5cx_set_resolution(&dev,VL53L5CX_RESOLUTION_8X8) &&
        !vl53l5cx_get_resolution(&dev,&zones) && zones==64 &&
        !vl53l5cx_set_ranging_frequency_hz(&dev,rate) &&
        !vl53l5cx_get_ranging_frequency_hz(&dev,&hz) && hz==rate &&
        !vl53l5cx_start_ranging(&dev) && dev.data_read_size<=sizeof(dev.temp_buffer);
}
// SparkFun 1.0.3 can return success for a truncated read. Match its
// auto-increment chunking but require every byte before parsing a block.
bool readTof(uint8_t *dest,size_t total){
    Wire.beginTransmission(tofAddr);
    Wire.write(uint8_t(0)); Wire.write(uint8_t(0));
    if(Wire.endTransmission(false)) return false;
    while(total){
        uint8_t n=total>32?32:total;
        if(Wire.requestFrom(tofAddr,n)!=n || Wire.available()!=n) return false;
        for(unsigned i=0;i<n;i++) *dest++=Wire.read();
        total-=n;
    }
    return true;
}
void pollGrid(){
    uint8_t header[4];
    if(!readTof(header,4)){ haveGrid=false; ++badFrames; return; }
    if(header[0]==dev.streamcount || header[0]==255 || header[1]!=5 ||
       (header[2]&5)!=5 || !(header[3]&16)) return;
    const uint32_t observed=millis(),start=micros();
    uint8_t *p=dev.temp_buffer;
    const size_t bytes=dev.data_read_size;
    if(!readTof(p,bytes) || memcmp(p,header,4) || !decodeGrid(p,bytes,grid)){
        haveGrid=false; ++badFrames; return;
    }
    dev.streamcount=header[0];
    readUs=micros()-start;
    gridAt=observed;
    haveGrid=true;
    ++frames;
    validZones=0;
    for(unsigned i=0;i<64;i++) validZones+=grid.valid(i);
    if(!Serial) return;
    Serial.printf("[GRID] %lu ms seq=%u good=%u/64 read=%lu us raw index 0..63\n",
        (unsigned long)observed,header[0],validZones,(unsigned long)readUs);
    for(unsigned i=0;i<64;i++){
        if(grid.valid(i)) Serial.printf("%5d",grid.mm[i]);
        else Serial.printf("  -- ");
        if(i%8==7) Serial.println();
    }
}
uint8_t faults(uint32_t now){
    return ((!imuOK || !haveTilt || now-tiltAt>=150)?1:0) |
           ((!tofOK || !haveGrid || now-gridAt>=500)?2:0);
}
void serviceCan(){
    if(!canOK) return;
    for(unsigned i=0;i<4;i++){
        uint16_t id=0;
        uint8_t buf[8],n=muppet_can_receive(can,id,buf,8);
        if(can.packetId()<0) break;
        if(!n || can.packetExtended() || can.packetRtr()) continue;
        busAt=millis(); busSeen=true;
        if(id==CAN_NODE_QUERY){
            uint8_t reply[8];
            if(MuppetVersion::respond(3,buf,n,reply)){
                // Service bit 0 = IMU2. Legacy 4x2 capability stays clear.
                reply[3]=1; reply[4]=(faults(millis())&1)?0:1;
                reply[2]=faults(millis())?2:1;
                muppet_can_send(can,CAN_NODE_REPLY,reply,8);
            }
        }
    }
    // Passive USB-only bench until a CAN peer is observed.
    uint32_t now=millis();
    if(!busSeen || now-busAt>=1200) return;
    static uint32_t hb,diag;
    if(now-hb>=300){
        hb=now; uint8_t one=1;
        muppet_can_send(can,0x470,&one,1);
    }
    if(now-diag>=500){
        diag=now;
        uint8_t mask=imuOK?1:0, f=faults(now);
        muppet_can_send(can,0x473,&mask,1);
        muppet_can_send(can,0x475,&f,1);
    }
}
void begin(){
    Serial.begin(115200);
    canOK=muppet_can_begin(can);
    Wire.begin(); Wire.setClock(busHz);
    nextTof=millis()+500;
    nextImu=millis()+900;
}
void tick(){
    serviceCan();
    uint32_t now=millis();
    if(!tofOK && int32_t(now-nextTof)>=0){
        tofOK=startTof();
        now=millis(); gridAt=now; nextTof=now+5000;
        if(Serial) Serial.printf("[TOF] init=%d bytes=%lu\n",tofOK,(unsigned long)dev.data_read_size);
    }
    if(!imuOK && int32_t(now-nextImu)>=0){
        imuOK=startImu(); now=millis(); nextImu=now+3000;
    }
    if(imuOK && now-lastTiltRead>=20){
        static uint8_t failures;
        lastTiltRead=now;
        haveTilt=readTilt();
        if(haveTilt) failures=0;
        else if(++failures>=10){ imuOK=false; failures=0; nextImu=millis()+2000; }
    }
    static uint32_t lastCheck,summary;
    now=millis();
    if(tofOK && now-lastCheck>=10){
        lastCheck=now; pollGrid();
        now=millis();
        if(now-gridAt>1500){
            tofOK=haveGrid=false;
            if(io.isConnected()) vl53l5cx_stop_ranging(&dev);
            nextTof=millis()+3000;
        }
    }
    serviceCan();
    now=millis();
    if(now-summary>=1000 && Serial){
        summary=now;
        constexpr unsigned fw=MuppetVersion::code;
        Serial.printf("[Node3] FW=%u.%u.%u CAN=%d BNO055@28=%d L5CX@29=%d 8x8 %uHz h=%umm faults=%02X frames=%lu bad=%lu\n",
          fw>>12,(fw>>8)&15,fw&255,canOK,imuOK,tofOK,rate,heightMm,faults(now),(unsigned long)frames,(unsigned long)badFrames);
        if(!(faults(now)&1)) Serial.printf("[IMU2] roll=%.2f pitch=%.2f cal=%02X age=%lu ms maxGap=%lu ms\n",
          attitude.roll,attitude.pitch,calibration,(unsigned long)(now-tiltAt),(unsigned long)maxGap);
        maxGap=0;
    }
}
}
