// Deterministic event-time test for R2 timing, never constructs a sender.
// Input files contain timestamps only. No poses or action vectors.
#include <cassert>
#include <filesystem>
#include <iostream>
#include <numeric>
#include <iomanip>
#include "axes.hpp"
#include "feedback.hpp"
#include "r2_clock.hpp"
#include "feedback_budget.hpp"
#include "hold_schedule.hpp"
#include "write_observer.hpp"
#include "checked_write.hpp"
using namespace station;
using namespace field;
using Timing=std::array<Ns,6>;
struct Totals {
    Ns proposals=0,accepted=0,holds=0,delayed=0,old=0,deferrals=0,drops=0,failures=0;
    Ns calls=0,missed=0,overruns=0,largest=0,max_policy_gap=0;
    Ns bursts=0;
    long double age=0;
    void json(){
        std::cout<<"{\"requests\":"<<proposals<<",\"accepted\":"<<accepted<<",\"holds\":"<<holds
                 <<",\"scheduled_deferrals\":"<<delayed<<",\"unissued\":"<<drops<<",\"checks\":"<<calls
                 <<",\"guard_stops\":"<<failures<<",\"unknown_stops\":"<<overruns
                 <<",\"room_below_3ms\":"<<old<<",\"max_write_gap_ms\":"<<largest/1.e6
                 <<",\"burst_windows\":"<<bursts
                 <<",\"max_policy_gap_ms\":"<<max_policy_gap/1.e6
                 <<",\"mean_dispatch_state_age_ms\":"<<(calls?double(age/calls/1.e6):0.)<<"}";
    }
};
struct Case {
    std::vector<Sample> sensors;
    std::vector<Ns> inference;
    std::vector<Ns> cost;
    std::string name;
    explicit Case(const char* path){
        std::ifstream stream(path);assert(stream.good());
        size_t n;
        stream>>name>>n;assert(n>=100&&n<=20000);
        for(size_t i=0;i<n;i++){
            Sample f{};
            stream>>f.seq>>f.mapped>>f.ready>>f.hand[0]>>f.hand[1]>>f.pose;
            f.aligned=true;f.arrival=f.ready;f.pose_arrival=f.pose;
            assert(stream.good() && f.seq>0 && f.mapped<=f.ready);
            assert(sensors.empty() || (f.seq>sensors.back().seq && f.ready>=sensors.back().ready));
            sensors.push_back(f);
        }
        for(auto* durations:{&inference,&cost}){
            stream>>n;assert(n>0 && n<50000);
            for(size_t i=0;i<n;i++){Ns t;stream>>t;assert(t>0 && t<500*ms);durations->push_back(t);}
        }
    }
    void run(bool candidate, int offset,Totals& total)const{
        size_t index=0,it=offset,tx=offset;
        R2Clock clock;HoldSchedule gate;InputSchedule inputs;
        Ns last=0,prior=0,release=0;
        bool pending=false,available=false;
        Sample basis;
        const Ns t0=sensors.front().ready;
        const Ns step=100000;
        Ns time=t0;
        clock.start(time);
        auto dispatch=[&](const Sample& src,const Sample& s,bool extra){
            assert(s.seq>last && (!extra||clock.accepted>0));
            auto before=clock.accepted;
            const auto previous=clock.last_sent;
            CallEvent ev{};int calls=0;
            bool issued=CheckedWrite::run(clock.window,src,s,previous?previous:t0,clock.stop(),ev,
                [&]{return time;},[]{return true;},
                [&]{
                    ++calls;assert(calls==1);
                    ++total.calls;
                    if(ev.predicted_room<3*ms)++total.old;
                    total.age+=time-s.mapped;
                    time+=cost[(tx++)%cost.size()];
                },[](Ns){});
            if(!issued){assert(calls==0);return false;}
            assert(calls==1 && ev.returned && time<ev.limit);
            if(previous)total.largest=std::max(total.largest,time-previous);
            gate.returned(previous,time);
            clock.returned(time);
            if(!extra){
                if(clock.last_step)total.max_policy_gap=std::max(total.max_policy_gap,time-clock.last_step);
                clock.commit();
                ++total.accepted;
            }else{
                ++total.holds;
                assert(before==clock.accepted);
            }
            last=s.seq;
            return true;
        };
        try{
            while(time<sensors.back().ready){
                clock.supervise(time);
                while(index+1<sensors.size() && sensors[index+1].ready<=time)++index;
                const Sample& s=sensors[index];
                if(pending && time>=release)available=true;
                if(available && (time+reserve>=FeedbackBudget::policy_until(basis) ||
                   (s.seq>last && s.good(time,reserve)))){
                    if(!FeedbackBudget::can_submit(basis,s,time,clock.stop())||s.seq<=last||
                       !dispatch(basis,s,false)){
                        check(clock.accepted,"first_unavailable");++total.drops;
                        clock.drop_late(time,clock.accepted);
                    }
                    pending=available=false;
                }
                if(clock.accepted && !available && clock.hold_due(time) && s.seq>last && s.good(time,reserve)){
                    if(!candidate || gate.ready(clock,s,last,time,!pending))dispatch(s,s,true);
                }
                if(!pending && time>=clock.next_sample && s.seq>prior && FeedbackBudget::can_start(s,time)
                   && (!candidate || inputs.ready(clock,s,time))){
                    basis=s;prior=s.seq;
                    clock.request(s,time);++total.proposals;
                    release=time+inference[(it++)%inference.size()];pending=true;
                }
                time+=step;
            }
        }catch(const std::runtime_error&){
            if(clock.window.fault && clock.window.returned)++total.overruns;
            else ++total.failures;
        }
        total.delayed+=gate.delayed;
        total.bursts+=gate.drain_windows;
    }
};
int main(int argc,char**argv){
    assert(argc>1);
    for(int i=1;i<argc;++i){
        Case input(argv[i]);
        std::cout<<"{\"case\":\""<<input.name<<"\",\"trials\":32";
        for(bool candidate:{false,true}){
            Totals total;
            for(int j=0;j<32;j++)input.run(candidate,37*j,total);
            std::cout<<(candidate?",\"candidate\":" : ",\"baseline\":");total.json();
        }
        std::cout<<"}\n";
    }
}

