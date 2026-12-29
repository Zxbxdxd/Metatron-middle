#pragma once
#include "submission_review.hpp"

// Timing-only extraction from live20-coldseed-20261225-r2/site/owner.cpp
// (c26cc391428e945f8e5512c2c7f864353dc81190164e1e9dd35e80d0e42ba3cf),
// request/write/drop_late and the three run() watchdogs. SubmissionReview is
// the byte-identical R2 header. No R2 policy, joints, gains, phases or IK.
// Adapter-local R1 real-host copy: the policy liveness heartbeat is 9 periods
// (180 ms) instead of 3 (60 ms). Measured TensorRT inference is 10 ms p50 and
// occasionally 20-34 ms under desktop GPU load; two late forecasts within the
// old 60 ms window stopped otherwise healthy motions. The hold writer, input
// and write freshness limits, policy 20 ms basis deadline, physical guards and
// all other watchdogs are unchanged. If policy really stops, native still
// aborts after 180 ms while holding the last committed position.
namespace field {
struct R2Clock {
    static constexpr Ns period_ns=2500000LL, policy_ns=20000000LL;
    static constexpr Ns heartbeat_ns=9*policy_ns;
    // A 20 ms gap without a write can come from a single host/DDS scheduling
    // stall (ntrcrsua measured a 42 ms feedback read while the last committed
    // target stayed active). Keep the stale-sample hardware age unchanged;
    // only the fatal feedback-gap watchdog is relaxed to three policy periods.
    static constexpr Ns feedback_gap_ns=3*policy_ns;
    static_assert(period_ns==slot && policy_ns==period);
    Ns begin=0,last_sent=0,deadline=0,last_step=0,next_sample=0,next_write=0;
    Ns request_seq=0,accepted=0,drops=0;
    Ns inference_cost=0,request_time=0;
    chair1::SubmissionReview window;
    void start(Ns t){begin=next_sample=t;}
    void supervise(Ns t)const{
        if(last_sent)check(t-last_sent<feedback_gap_ns,"no_fresh_feedback_for_control_cycle");
        if(last_step)check(t-last_step<heartbeat_ns,"policy_heartbeat_lost");
        if(!last_sent)check(t-begin<policy_ns,"first_command_timed_out");
    }
    Ns stop()const{
        const Ns motor=(last_sent?last_sent:begin)+policy_ns;
        return last_step?std::min(motor,last_step+heartbeat_ns):motor;
    }
    void request(const Sample& f,Ns t){
        check(f.seq>request_seq && f.mapped>0 && f.ready<=t && t-f.mapped<policy_ns,"policy_request_order");
        request_seq=f.seq;
        request_time=t;
        deadline=f.mapped+policy_ns;
        // Keep a single outstanding request. Don't bank ticks during a slow
        // expansion of the eight mandatory 3.0 substeps.
        next_sample=std::max(next_sample+policy_ns,t);
    }
    bool hold_due(Ns t)const{return accepted && t>=next_write;}
    void returned(Ns t){
        last_sent=t;
        next_write=last_sent+period_ns;
    }
    void commit(){
        check(last_sent>last_step,"missing_policy_endpoint");
        last_step=last_sent;
        ++accepted;
    }
    void drop_late(Ns t,Ns confirmed){
        // Only an unopened S0 forecast. Not even a latency row was issued.
        check(accepted>0 && accepted==confirmed,"drop_count_mismatch");
        ++drops;
        request_new_input(t);
    }
    void request_new_input(Ns t){next_sample=t;}
    void response_seen(Ns t){
        if(request_time && t>=request_time)inference_cost=t-request_time;
    }
    // During steady state the old endpoint is still serviced. If the less
    // recent hand cannot cover even the previous inference, wait for the
    // lagging stream instead of immediately spending another inference.
    // The heartbeat bounds the wait. A fixed-time fallback would start a
    // calculation even when the old pair is almost out of time.
    bool next_pair(const Sample& f,Ns t,Ns since)const{
        if(preferred(f,t))return true;
        if(t-since<2*slot)return false;
        const Ns cost=std::min(inference_cost,period-2*slot-reserve);
        return t+cost+7*slot+reserve<std::min(f.hand[0],f.hand[1])+hand_limit;
    }
    // Also used without an actuator to measure actual inference arrivals.
    static bool timely(const Sample& sample,Ns t){
        return sample.mapped>0 && t>=sample.ready && t-sample.mapped<policy_ns &&
               t-std::min(sample.hand[0],sample.hand[1])<hand_limit && t-sample.pose<motion_pose_limit;
    }
    struct Budget{
        Ns at,body,left,right,vio,key,writer,heartbeat,mask=0,least=0;
        bool ok() const{return !mask;}
    };
    // Only subtract from the original epochs. A future LowState is never
    // allowed to refresh the lifetime of an existing S0 proposal.
    static Budget opening(const Sample& f,Ns checked,Ns not_before=0,Ns pressed=0,
                          Ns last_return_or_start=0,Ns last_cycle=0){
        const Ns t=std::max(checked,not_before);
        Budget v{t,f.mapped+policy_ns-t-2*slot-reserve,
                 f.hand[0]+hand_limit-t-7*slot-reserve,f.hand[1]+hand_limit-t-7*slot-reserve,
                 f.pose+pose_limit-t-7*slot-reserve,pressed?pressed+period-t:INT64_MAX,
                 last_return_or_start?last_return_or_start+period-t:INT64_MAX,
                 last_cycle?last_cycle+heartbeat_ns-t-7*slot:INT64_MAX};
        const Ns limits[]={v.body,v.left,v.right,v.vio,v.key,v.writer,v.heartbeat};
        for(int j=0;j<7;++j){
            if(limits[j]<=0)v.mask|=Ns(1)<<j;
            if(limits[j]<limits[v.least])v.least=j;
        }
        if(f.mapped<=0 || f.ready>checked || f.hand[0]<=0 || f.hand[1]<=0 || f.pose<=0)v.mask|=128;
        return v;
    }
    static bool can_open(const Sample& sample,Ns earliest){
        return opening(sample,earliest).ok();
    }
    // Prefer a genuinely new hand pair with room for the full batch. Wait
    // for a better input only while two latency intervals of the 20 ms
    // response budget still allow it. Never extend the 8 ms handover.
    static bool prefer_pair(const Sample& sample,Ns t,Ns since){
        return t-since>=2*slot || preferred(sample,t);
    }
    static bool preferred(const Sample& f,Ns t){
        return t+period+5*slot<std::min(f.hand[0],f.hand[1])+hand_limit;
    }
};
} // namespace field
