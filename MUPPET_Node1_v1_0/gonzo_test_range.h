#pragma once
#include <stdint.h>

// TEST-only range tracker. Atomic v1 preferred; legacy measured distance
// is usable, but unidentifiable split frames cannot qualify weak/no-return.
namespace GonzoTestRange {
constexpr uint16_t clearance=150;
constexpr uint32_t pairMs=250, measuredMs=500, noReturnMs=250, recoverMs=250, armWaitMs=200, singleHoldMs=150, settleMs=2000;
struct Tracker {
    uint32_t statusAt=0, pendingSince=0, sampleAt=0, clearAt=0, failureSerial=0;
    uint16_t mm=0, sequence=0;
    uint8_t quality=255, raw=255, failures=0;
    bool statusPending=false, statusCounted=false, haveSample=false, noReturn=false, haveClear=false, near=false, atomic=false, singleHold=false;
    void bad(){if(failures<255) ++failures; ++failureSerial;}
    void status(uint32_t now,uint8_t version,uint8_t q,uint8_t r) {
        if (atomic || version!=2 || q>3) return;
        if (!statusPending) pendingSince=now;
        statusAt=now; quality=q; raw=r; statusPending=true;
        // Do not let a later healthy status erase a previously observed bad status.
        const bool badStatus=q>=2 || (q==1 && r!=2 && r!=12) || (q==0 && r!=0);
        if (badStatus) {statusCounted=true; bad();}
    }
    bool pendingBad(uint32_t now) const {
        return statusPending && (now-pendingSince>pairMs || statusCounted);
    }
    void commit(uint32_t now,uint16_t value,bool measured,bool healthyNoReturn,bool alreadyCounted=false) {
        statusPending=statusCounted=false; sampleAt=now; mm=value; haveSample=true; noReturn=healthyNoReturn;
        // A plausible measured near value is never masked by inconsistent quality.
        if (value>0 && value<=clearance) {near=true;haveClear=false;}
        if (measured) {
            failures=0; near=value<=clearance;
            if (!near) {haveClear=true;clearAt=now;}
            else haveClear=false;
        } else if (healthyNoReturn && !near) {
            failures=0;haveClear=true;clearAt=now;
        } else if (!alreadyCounted) bad();
    }
    void distance(uint32_t now,uint16_t value) {
        if (atomic) {
            // Legacy telemetry never renews an atomic sample. A near measurement
            // may conservatively veto motion even if the corresponding atomic frame was lost.
            if (value>0 && value<=clearance) {near=true;haveClear=false;}
            return;
        }
        const bool paired=statusPending && now-pendingSince<=pairMs;
        const bool measured=value>0 && value<4000 && !statusCounted &&
            (!statusPending || (paired && quality==0 && raw==0));
        // No matching sequence in 414/418. Never borrow a status to qualify FFFF.
        commit(now,value,measured,false,statusCounted);
    }
    bool sample(uint32_t now,uint8_t version,uint16_t value,uint8_t q,uint8_t r,uint16_t seq,
                uint8_t reserved,bool allowRebase) {
        if (version!=1 || reserved!=0 || q>3) return false;
        if (atomic) {
            const uint16_t delta=uint16_t(seq-sequence);
            // Rebase a restarted transmitter only when motion is inactive and old
            // stream has expired. Keep atomic mode latched until Node 1 reset.
            if (delta==0 || (delta>=0x8000 && !(allowRebase && now-sampleAt>measuredMs))) return false;
        }
        // Only a consecutive atomic FFFF fault after a recent measured clear
        // sample earns one bounded hold. Never borrow split status or weak return.
        singleHold=atomic && uint16_t(seq-sequence)==1 && clear(now) && !noReturn &&
            now-sampleAt<=singleHoldMs && value==0xffff && q==3;
        atomic=true; sequence=seq; quality=q; raw=r; statusAt=now;
        const bool measured=q==0 && r==0 && value>0 && value<4000;
        const bool healthyNoReturn=q==1 && (r==2||r==12) && value==0xffff;
        commit(now,value,measured,healthyNoReturn);
        return true;
    }
    bool clear(uint32_t now) const {
        return haveSample && !pendingBad(now) && !near && failures==0 &&
            now-sampleAt<=(noReturn?noReturnMs:measuredMs) && (noReturn || (mm>clearance && mm<4000));
    }
    bool holdAllowed(uint32_t now) const {
        return atomic && singleHold && failures==1 && !near &&
            now-sampleAt<singleHoldMs && now-clearAt<recoverMs;
    }
    bool armClear(uint32_t now) const { return !statusPending && clear(now); }
    bool armWait(uint32_t now) const {
        const bool healthyStatus=(quality==0 && raw==0) || (quality==1 && (raw==2 || raw==12));
        return statusPending && healthyStatus && !statusCounted &&
            haveSample && haveClear && !near && failures==0 &&
            (noReturn || (mm>clearance && mm<4000)) &&
            now-sampleAt<=(noReturn?noReturnMs:measuredMs) && now-pendingSince<armWaitMs;
    }
    bool mayPause(uint32_t now) const {
        // A second explicit failure or a missing successor enters zero-only
        // recovery, never a second command-hold window. No restart on more bad samples.
        return haveClear && !near && now-clearAt<=measuredMs &&
            (failures || mm==0xffff || pendingBad(now));
    }
};
struct Pause {
    bool active=false, settling=false;
    uint32_t since=0, settleAt=0, sampleL=0, sampleR=0, recoveryFailure=0;
    void reset(){*this=Pause{};}
    void start(uint32_t now,const Tracker &) {
        if(!active){active=true;since=now;}
    }
    void recovered(uint32_t now,const Tracker &r,uint32_t l,uint32_t rr) {
        if(active && !settling && !expired(now) && r.clear(now)){
            settling=true;settleAt=now;sampleL=l;sampleR=rr;recoveryFailure=r.failureSerial;
        }
    }
    bool lostAgain(uint32_t now,const Tracker &r) const {
        return settling && (!r.clear(now) || r.failureSerial!=recoveryFailure);
    }
    bool freshPair(uint32_t l,uint32_t r) const {
        return settling && l!=sampleL && r!=sampleR;
    }
    bool expired(uint32_t now) const {
        return active && (settling ? now-settleAt>=settleMs : now-since>=recoverMs);
    }
};
// During a one-sample hold, motion supervision can reduce (or zero) a
// previous output, never raise it, change sign or start from zero.
inline float heldCommand(float previous,float requested) {
    if (!(previous>0 && requested>0) && !(previous<0 && requested<0)) return 0;
    return previous>0 ? (requested<previous?requested:previous) :
                        (requested>previous?requested:previous);
}
}
