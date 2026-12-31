#pragma once
// Bidirectional hand guard for g0001. Neither the rig nor the listen executable
// can manufacture a load source. This layer cannot change a Metatron body row.
#include "contract.hpp"
namespace field {
struct SupportRow {
    Ns substep=0,body_seq=0,basis_ns=0,left_ns=0,right_ns=0;
    double left_n=0,right_n=0;
};
struct SupportWindow {
    std::array<SupportRow,8> rows{};
    bool valid(Ns seq,Ns t)const{
        if(t<=0 || seq<=0 || rows.back().body_seq!=seq || t<rows.back().basis_ns ||
                t-rows.back().basis_ns>=slot)return false;
        for(size_t i=0;i<rows.size();++i){
            const auto& x=rows[i];
            if(x.substep<0 || x.body_seq<=0 || x.basis_ns<=0 ||
               std::min(x.left_ns,x.right_ns)<=0 ||
               std::max(x.left_ns,x.right_ns)>x.basis_ns ||
               x.basis_ns-std::min(x.left_ns,x.right_ns)>=slot ||
               !std::isfinite(x.left_n) || !std::isfinite(x.right_n) ||
               x.left_n<=0 || x.right_n<=0)return false;
            if(i>0){
                const auto& old=rows[i-1];
                if(x.substep!=old.substep+1 || x.body_seq<=old.body_seq ||
                   x.basis_ns<=old.basis_ns || x.basis_ns-old.basis_ns>=2*slot ||
                   x.left_ns<=old.left_ns || x.right_ns<=old.right_ns)return false;
            }
        }
        return true;
    }
};
struct GripPermit {
    Ns nonce=0,expires=0,issued=0;
    std::array<Ns,5> lengths{};
};
struct HandTrace {
    Ns seq=0,phase=0,index=0,side=0,before=0,after=0,returned=0,in_time=0;
    std::array<float,6> values{};
};
class GripOrder {
    enum class State{new_session,active,awaiting,paired,done,stopped,unknown};
    State state=State::new_session;
    GripPermit permit{};
    Ns phase=1,index=1,seq=0,load_at=0;
    bool started=false;
    Hands previous{};
public:
    bool holding()const{return state==State::done;}
    bool locked()const{return state==State::stopped||state==State::unknown;}
    void stop(){if(state!=State::unknown)state=State::stopped;}
    void approve(const GripPermit& p,const SupportWindow& window,Ns at,Ns sensor_seq){
        check(state==State::new_session,"grip_cannot_rearm");
        state=State::stopped;
        check(p.nonce>0 && p.issued>0 && p.issued<=at && p.expires>at &&
              p.expires-p.issued<=handover_valid &&
              std::all_of(p.lengths.begin(),p.lengths.end(),[](Ns x){return x>0;}),
              "grip_permission_invalid");
        check(window.valid(sensor_seq,at),"independent_foot_load_missing");
        permit=p;
        seq=sensor_seq;
        load_at=window.rows.back().basis_ns;
        state=State::active;
    }
    void begin(const Batch& b,const Sample& sensor,const SupportWindow& window,Ns at){
        check(state==State::active,"grip_inactive");
        state=State::stopped;
        check(b.nonce==permit.nonce && b.expires==permit.expires && (started||at<permit.expires)
            && b.seq>seq && b.seq==sensor.seq && b.phase==phase && b.index==index &&
            b.length==permit.lengths[phase-1],"grip_order");
        check(window.valid(b.seq,at) && window.rows.back().basis_ns==sensor.mapped &&
              sensor.mapped>load_at,"grip_support_lost");
        load_at=sensor.mapped;
        for(int j=0;j<12;j++){
            check(b.hand[j]>=0. && b.hand[j]<=1. &&
                  std::abs(b.hand[j]-(started?previous[j]:sensor.fingers[j]))<=(started?.051:.08),
                  "grip_finger_jump");
            if(phase==5)check(b.hand[j]==previous[j],"grip_secure_changed_digits");
        }
        seq=b.seq;
        previous=b.hand;
        state=State::awaiting;
    }
    // Writer and post-write audit callbacks are private to the owner. If only
    // one side returns, preserve its bit and never dispatch either side again.
    template<class Valid,class Write,class Save>
    void pair(const Batch& b,Ack& ack,Valid valid,Write write,Save save){
        check(state==State::awaiting,"grip_inactive");
        state=State::unknown;
        check(ack.seq==seq && ack.accepted==3 && !ack.fault && !ack.hands &&
              b.seq==seq && b.phase==phase && b.index==index && b.hand==previous &&
              b.nonce==permit.nonce && b.expires==permit.expires && b.length==permit.lengths[phase-1],
              "grip_packet_changed");
        const auto both=std::array{glove(previous,0),glove(previous,1)};
        for(int side=0;side<2;++side){
            const auto& m=both[side];
            HandTrace item{seq,phase,index,side};
            for(int i=0;i<6;i++)item.values[i]=m.cmds()[i].q();
            item.before=now();
            check(valid(item.before),"hand_dispatch_no_longer_allowed");
            try{write(side,m);}catch(...){save(item);throw;}
            item.after=now();
            item.returned=1;
            ack.hands|=Ns(1)<<side;
            item.in_time=valid(item.after);
            save(item);
            check(item.in_time,"hand_return_stale");
        }
        state=State::paired;
    }
    void finish(const Ack& ack){
        if(state==State::awaiting)state=State::unknown;
        check(state==State::paired,"grip_inactive");
        state=State::unknown;
        check(ack.seq==seq && ack.accepted==8 && ack.hands==3 && !ack.fault,"grip_partial_return");
        started=true;
        if(index<permit.lengths[phase-1])++index;
        else if(phase<5){index=1;++phase;}
        else {state=State::done;return;}
        state=State::active;
    }
};

inline void check_grip(){
    const auto now0=now();
    auto window=[&](Ns seq){
        SupportWindow w;
        for(int j=0;j<8;j++){
            const Ns t=now0+(seq-22)*period-(7-j)*slot;
            w.rows[j]={j,seq-7+j,t,t-100,t-300,123.,99.};
        }
        return w;
    };
    auto refused=[](auto fn){
        try{fn();}catch(const std::runtime_error&){return;}
        throw std::runtime_error("missing_grip_interlock");
    };
    GripPermit p{151,now0+period+ms,now0,{1,1,1,1,1}};
    check(!SupportWindow{}.valid(22,now0),"missing_load_default");
    for(int k=0;k<8;k++){
        auto bad=window(22);
        bad.rows[k].left_n=0;
        check(!bad.valid(22,now0),"accepted_zero_load");
        bad=window(22);bad.rows[k].right_n=NAN;
        check(!bad.valid(22,now0),"accepted_NaN_load");
        bad=window(22);bad.rows[k].left_ns++;
        bad.rows[k].right_ns=bad.rows[k].basis_ns+100;
        check(!bad.valid(22,now0),"accepted_future_load");
    }
    const Ns first=22;
    GripOrder order;
    order.approve(p,window(first),now0,first);
    Sample sample;sample.seq=first;
    int sides=0,records=0;
    auto valid=[](Ns){return true;};
    auto write=[&](int side,const Hand& msg){
        check(side==sides%2 && msg.cmds().size()==6,"wrong_side");
        for(int j=0;j<6;j++){
            const auto& x=msg.cmds()[j];
            check(x.mode()==0 && x.dq()==.2f && x.q()==float(.001*(1+j+side*6)) &&
                  !x.kp() && !x.kd() && !x.tau(),"revo2_wire");
        }
        ++sides;
    };
    auto saved=[&](const HandTrace& r){if(r.returned)++records;};
    Batch b;
    for(int j=0;j<12;j++)b.hand[j]=.001*(j+1);
    b.length=b.index=1;b.nonce=p.nonce;b.expires=p.expires;
    for(int phase=1;phase<=5;phase++){
        b.seq=++sample.seq;b.phase=phase;
        sample.mapped=now0+phase*period;
        order.begin(b,sample,window(sample.seq),sample.mapped);
        Ack a{};a.seq=b.seq;a.accepted=3;
        order.pair(b,a,valid,write,saved);
        a.accepted=8;order.finish(a);
    }
    check(order.holding() && sides==10 && records==10,"grip_progression");
    refused([&]{order.begin(b,sample,window(sample.seq),now0);});
    for(int scenario=0;scenario<6;scenario++){
        GripOrder abort;
        abort.approve(p,window(first),now0,first);
        sample.seq=b.seq=first+1;b.phase=1;sample.mapped=now0+period;
        if(scenario==0){
            abort.stop();
            refused([&]{abort.begin(b,sample,window(sample.seq),now0);});
        }else if(scenario==1){
            auto changed=b;changed.nonce++;
            refused([&]{abort.begin(changed,sample,window(sample.seq),now0);});
        }else if(scenario==2){
            refused([&]{abort.begin(b,sample,window(sample.seq),p.expires);});
        }else{
            abort.begin(b,sample,window(sample.seq),sample.mapped);
            Ack a{};a.seq=b.seq;a.accepted=3;
            int calls=0;
            auto partial=[&](int side,const Hand&){calls++;if(side==1)throw std::runtime_error("half_pair");};
            if(scenario==3){
                refused([&]{abort.pair(b,a,valid,partial,saved);});
                check(a.hands==1 && calls==2,"lost_half_pair");
            }else if(scenario==4){
                refused([&]{abort.pair(b,a,[](Ns){return false;},partial,saved);});
                check(!a.hands && !calls,"expired_hand_attempt");
            }else{
                refused([&]{abort.finish(a);});
            }
            refused([&]{abort.pair(b,a,valid,partial,saved);});
        }
        check(abort.locked(),"grip_fault_not_latched");
        refused([&]{abort.approve(p,window(first),now0,first);});
    }
}
} // namespace field

