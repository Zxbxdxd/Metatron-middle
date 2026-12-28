// Only reviews timing fields. No DDS participant, control object or GPU engine.
#include <cassert>
#include <filesystem>
#include "axes.hpp"
#include "feedback.hpp"
#include "r2_clock.hpp"
#include "feedback_budget.hpp"
#include "hold_schedule.hpp"
#include "write_observer.hpp"
#include "checked_write.hpp"

namespace fs = std::filesystem;
using namespace field;
using namespace station;
using TraceHeader = std::array<Ns,13>;
struct DryReceipt {
    bool accepted=false;bool unknown=false;
    Ns api=0,returned=0;CallEvent e{};
    std::string failure;
};
Sample test_sample(Ns at,Ns seq){
    Sample v{};v.seq=seq;v.mapped=v.pose=v.pose_arrival=v.arrival=v.ready=at;
    v.hand[0]=v.hand[1]=at;v.aligned=true;return v;
}
Sample recorded(const TraceHeader& h){
    auto s=test_sample(h[5],h[2]);
    s.hand[0]=h[7];s.hand[1]=h[8];s.pose=s.pose_arrival=h[9];
    // The data file stores ready, not separate arrival. The identity
    // arrival - queue == mapped is invariant in SubmissionReview.
    s.arrival=s.ready=h[6];return s;
}
DryReceipt inject(chair1::SubmissionReview& window,const Sample& basis,const Sample& latest,
                  Ns previous,Ns stop,Ns start,Ns end,Ns pre_delay=0,
                  bool fail_in_write=false,bool break_after=false){
    DryReceipt r;Ns t=start;
    try {
        r.accepted=CheckedWrite::run(window,basis,latest,previous,stop,r.e,
            [&]{return t;},[&]{
                if(!r.api)t+=pre_delay;
                return !break_after||!r.api;
            },[&]{
                ++r.api;
                if(fail_in_write)throw std::runtime_error("injected_transport_loss");
                t=end;
            },[&](Ns at){++r.returned;assert(at==end);});
    }catch(const std::exception& error){
        r.unknown=r.api!=0;
        r.failure=error.what();
    }
    return r;
}
void guards(){
    constexpr Ns t=1'000'000'000;
    auto s=test_sample(t,105);
    auto b=s; b.seq=101;
    auto act=[&](Ns start, Ns end,Ns delay=0,bool fail=false,bool lost=false){
        chair1::SubmissionReview state;
        return inject(state,b,s,t-ms,t+19*ms,start,end,delay,fail,lost);
    };
    auto fast=act(t+ms,t+ms+40000);
    assert(fast.accepted && !fast.unknown && fast.api==1 && fast.returned==1);
    auto last=act(t+ms,t+hardware_age-1);
    assert(last.accepted && !last.unknown);
    auto edge=act(t+ms,t+hardware_age);
    assert(!edge.accepted && edge.unknown && edge.api==1 && edge.returned==1);
    auto expired=act(t+hardware_age-reserve,t+hardware_age);
    assert(!expired.api && !expired.unknown && !expired.accepted);
    auto preempted=act(t+ms,t+hardware_age,hardware_age-ms-reserve);
    assert(!preempted.api && !preempted.unknown && !preempted.accepted);
    auto fault=act(t+ms,t+2*ms,0,true);
    assert(fault.unknown && !fault.accepted && fault.api==1 && !fault.returned);
    auto lost=act(t+ms,t+2*ms,0,false,true);
    assert(lost.unknown && !lost.accepted && lost.api==1 && lost.returned==1);
    // A new body packet cannot renew any original policy input.
    for(int i=0;i<4;++i){
        b=test_sample(t,101);
        if(!i)b.mapped=t-period+2*ms;
        if(i==1 || i==2)b.hand[i-1]=t-hand_limit+2*ms;
        if(i==3)b.pose=t-FeedbackBudget::motion_pose_limit+2*ms;
        auto old=act(t+ms,t+2*ms);
        assert(old.unknown && !old.accepted && old.api==1);
        auto refused=act(t+2*ms,t+3*ms);
        assert(!refused.api && !refused.accepted);
    }
    b=test_sample(t,101);
    for(auto flag: {0,1,2,3,4,5}){
        s=test_sample(t,105);
        if(flag==0)s.aligned=false;
        if(flag==1)s.hand[0]=t-hand_limit;
        if(flag==2)s.hand[1]=t-hand_limit;
        if(flag==3)s.ready=t+2*ms;
        if(flag==4)s.pose=t-FeedbackBudget::motion_pose_limit;
        if(flag==5)s.mapped=t-hardware_age;
        auto bad=act(t+ms,t+ms+1);
        assert(!bad.accepted && !bad.api);
    }
    s=test_sample(t,105);
    chair1::SubmissionReview z;
    auto late=inject(z,b,s,t-ms,t+19*ms,t+ms,t+10*ms);
    assert(late.unknown && z.fault);
    auto blocked=inject(z,b,s,t,t+19*ms,t+2*ms,t+3*ms);
    assert(!blocked.api && !blocked.accepted && z.fault);
    R2Clock c; c.start(t-ms);c.returned(t);c.commit();
    HoldSchedule optional;
    auto f=test_sample(t-3*ms,104);
    assert(!optional.ready(c,f,103,t+slot-1));
    assert(!optional.ready(c,f,103,t+slot));
    assert(!optional.ready(c,f,103,t+slot+100));
    f=test_sample(t+2*ms,105);
    assert(optional.ready(c,f,103,t+3*ms));
    assert(c.accepted==1 && c.last_sent==t && c.last_step==t);
    {
        HoldSchedule blocked;
        auto vs=test_sample(t+3*ms,203);
        vs.ready=vs.arrival=t+9*ms;
        assert(!blocked.ready(c,vs,100,t+9*ms));
        assert(!blocked.ready(c,vs,100,t+9*ms+reserve-1));
        assert(blocked.ready(c,vs,100,t+9*ms+reserve));
        assert(blocked.drain_windows==1);
        blocked.returned(t,t+10*ms);
        assert(blocked.drain_until==0);
    }
    bool timeout=false;
    try{c.supervise(t+period);}catch(...){timeout=true;}
    assert(timeout);
    c.returned(t+59*ms);timeout=false;
    try{c.supervise(t+60*ms);}catch(...){timeout=true;}
    assert(timeout);
    std::cout<<"PASS timing edges, no-dispatch, uncertain delivery, held history, unchanged watchdogs\n";
}
void replay(const std::string& name,Ns expected_count,Ns expected_accepted,bool delay_expected){
    std::ifstream file(name+"/writes.bin",std::ios::binary);
    assert(file);
    std::vector<TraceHeader> rows;
    std::array<char,1208> storage;
    while(file.read(storage.data(),storage.size())){
        TraceHeader h;std::memcpy(h.data(),storage.data(),sizeof h);
        rows.push_back(h);
    }
    assert(!file.gcount() && Ns(rows.size())==expected_count);
    R2Clock clock;
    HoldSchedule gate;
    clock.start(rows.front()[5]);
    Ns prev_seq=0,extra=0,policy=0;
    for(Ns j=0;j<expected_count;++j){
        const auto& h=rows[j];const auto s=recorded(h);
        assert(s.seq>prev_seq && h[12]==1);
        if(h[0]==2){
            assert(h[1]==clock.accepted && clock.hold_due(h[10]));
            auto replay=inject(clock.window,s,s,clock.last_sent,clock.stop(),h[10],h[11]);
            if(j+1==expected_count){
                assert(!replay.accepted && replay.unknown && replay.api==1 && replay.returned==1);
                const auto before=clock.last_sent;
                const bool would_send=gate.ready(clock,s,prev_seq,h[10]);
                assert(would_send!=delay_expected);
                assert(clock.accepted==expected_accepted && clock.last_sent==before);
                assert(std::string(clock.window.fault)=="write returned after deadline, delivery unknown");
                std::cout<<fs::path(name).filename().string()<<" row="<<j+1
                         <<" confirmed="<<policy<<" extra="<<extra
                         <<" last_slack_ns="<<replay.e.predicted_room<<" elapsed_ns="<<h[11]-h[10]
                         <<" review=unknown not_committed=1 gate_would_defer="<<int(!would_send)<<"\n";
                if(delay_expected){
                    assert(!gate.ready(clock,s,prev_seq,h[10]+1000));
                    // Counterfactual timing evidence only. The actual
                    // SubmissionReview has faulted. Never call it again.
                    std::ifstream tail(name+"/feedback-tail.csv");assert(tail);
                    std::string line;std::getline(tail,line);
                    Ns first_ok=0,preferred=0,first_slack=0,selected_slack=0;
                    while(std::getline(tail,line)){
                        std::replace(line.begin(),line.end(),',',' ');
                        std::istringstream row(line);std::array<Ns,13> v{};
                        for(auto& x:v)assert(bool(row>>x));
                        if(v[0]<=s.seq)continue;
                        auto f=test_sample(v[1],v[0]);
                        f.arrival=v[2];f.ready=v[3];f.hand[0]=v[4];f.hand[1]=v[5];
                        f.pose=f.pose_arrival=v[10];
                        if(!first_ok && FeedbackBudget::can_submit(f,f,f.ready,clock.stop())){
                            first_ok=f.seq;first_slack=FeedbackBudget::until(f,f,clock.stop())-f.ready;
                        }
                        if(!gate.ready(clock,f,prev_seq,f.ready))continue;
                        preferred=f.seq;selected_slack=FeedbackBudget::until(f,f,clock.stop())-f.ready;
                        break;
                    }
                    assert(preferred>first_ok && first_ok>s.seq && gate.drain_windows==1);
                    assert(selected_slack>first_slack && selected_slack>=3*ms);
                    assert(clock.window.fault && clock.last_sent==before && clock.accepted==expected_accepted);
                    std::cout<<"  timing_only first_eligible="<<first_ok<<" slack_ns="<<first_slack
                             <<" next_candidate="<<preferred<<" slack_ns="<<selected_slack
                             <<" no_dispatch=1 still_faulted=1\n";
                }
                continue;
            }
            assert(replay.accepted && replay.returned==1 && !replay.unknown);
            ++extra;
        }else{assert(h[0]==1);++policy;}
        gate.returned(clock.last_sent,h[11]);
        clock.returned(h[11]);if(h[0]==1)clock.commit();
        prev_seq=s.seq;
    }
    assert(clock.accepted==expected_accepted && policy+extra==expected_count-1);
}
int main(int argc,char**argv){
    assert(argc==3);
    guards();
    replay(argv[1],2576,346,true);
    replay(argv[2],6332,845,true);
}

