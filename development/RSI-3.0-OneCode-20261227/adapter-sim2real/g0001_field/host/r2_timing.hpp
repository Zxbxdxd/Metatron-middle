#pragma once
#include "r2_clock.hpp"

namespace field {
// No console, file I/O or formatting on the release path. Extra diagnostics
// are bounded and any truncation is explicit. The motor journals stay intact.
struct ReleaseLog {
    using Open=std::array<Ns,24>;
    using Step=std::array<Ns,28>;
    std::vector<Open> openings;
    std::vector<Step> steps;
    std::vector<std::array<Ns,10>> invalid;
    Ns lost=0,invalid_events=0,invalid_mask=0,last_bad_seq=0,last_bad_mask=0;
    Ns fail_batch=0,fail_row=0,fail_limit=0,fail_time=0,first_fault_ns=0;
    Ns wait_start=0,selected=0,first_policy_input=0;
    ReleaseLog(){
        openings.reserve(16384);
        steps.reserve(32768);
        invalid.reserve(512);
    }
    void note_fault(Ns when){if(!first_fault_ns)first_fault_ns=when;}
    void bad(const Sample& s,Ns t,Ns stage){
        const Ns flags=s.invalid(t);
        if(!flags)return;
        note_fault(t);
        invalid_mask|=flags;
        if(s.seq==last_bad_seq && flags==last_bad_mask){
            if(!invalid.empty() && invalid.back()[0]==s.seq && invalid.back()[4]==flags){
                invalid.back()[2]=t;++invalid.back()[3];
            }
            return;
        }
        last_bad_seq=s.seq;last_bad_mask=flags;
        ++invalid_events;
        if(invalid.size()<invalid.capacity())invalid.push_back({s.seq,t,t,1,flags,stage,
            s.mapped,s.hand[0],s.hand[1],s.pose});
        else ++lost;
    }
    R2Clock::Budget budget(const Sample& f,Ns stage,Ns checked,Ns due,Ns request,
                           Ns reply,Ns key=0,Ns prior=0,Ns cycle=0){
        const auto v=R2Clock::opening(f,checked,due,key,prior,cycle);
        if(openings.size()<openings.capacity()){
            openings.push_back({stage,f.seq,f.mapped,f.hand[0],f.hand[1],f.pose,
                f.hand_seq[0],f.hand_seq[1],f.hand_rx[0],f.hand_rx[1],
                request,reply,checked,v.at,v.body,v.left,v.right,v.vio,
                v.key,v.writer,v.heartbeat,v.mask,v.least,R2Clock::preferred(f,request)});
        }else ++lost;
        return v;
    }
    void step(const Sample& origin,const Sample& input,int index,Ns earliest,Ns start,Ns decision,
              Ns finish,Ns code,Ns phase,Ns first_due,Ns key=0,Ns watch=INT64_MAX){
        const Ns policy=index==2?origin.mapped+period:INT64_MAX;
        const Ns cuts[]={policy,origin.hand[0]+hand_limit,origin.hand[1]+hand_limit,
            origin.pose+pose_limit,earliest+hardware_age,input.mapped+slot,
            input.hand[0]+hand_limit,input.hand[1]+hand_limit,input.pose+pose_limit,
            key?key+period:INT64_MAX,watch};
        const auto limit=std::min_element(std::begin(cuts),std::end(cuts));
        if(code && !fail_time){
            fail_batch=origin.seq;fail_row=index+1;fail_limit=limit-cuts;fail_time=finish;
            note_fault(finish);
        }
        if(steps.size()<steps.capacity()){
            steps.push_back({phase,origin.seq,index+1,earliest,start,decision,finish,code,
                origin.mapped,origin.hand[0],origin.hand[1],origin.pose,origin.hand_seq[0],origin.hand_seq[1],
                input.seq,input.mapped,input.hand[0],input.hand[1],input.pose,input.hand_seq[0],input.hand_seq[1],
                finish-origin.hand[0],finish-origin.hand[1],finish-input.hand[0],finish-input.hand[1],
                finish-first_due-index*slot,limit-cuts,*limit});
        }else ++lost;
    }
    template<class Table> void save(Table& table)const{
        table("r2-budget.csv","stage,batch,basis_ns,left_ns,right_ns,vio_ns,left_seq,right_seq,left_rx,right_rx,"
              "request,reply,checked,earliest,body_margin,left_margin,right_margin,vio_margin,key_margin,"
              "write_margin,heartbeat_margin,short_mask,least,preferred_at_request",openings);
        table("r2-steps.csv","phase,batch,row,earliest,wake,decision,finish,code,basis_ns,basis_left,basis_right,"
              "basis_pose,basis_left_seq,basis_right_seq,fresh_seq,fresh_ns,fresh_left,fresh_right,fresh_pose,"
              "fresh_left_seq,fresh_right_seq,basis_left_age,basis_right_age,fresh_left_age,fresh_right_age,"
              "cumulative_delay,least,cutoff",steps);
        table("r2-invalid.csv","seq,first,last,polls,mask,stage,body,left,right,vio",invalid);
    }
};
} // namespace field
