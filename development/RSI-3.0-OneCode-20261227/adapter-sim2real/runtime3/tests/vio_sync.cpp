// No DDS participant, camera or policy. Exercise the exact field parser and gate.
#include "axes.hpp"
#include "feedback.hpp"
#include <cassert>
#include <iomanip>
using namespace field;

struct Stream {
    Vio v;
    Ns stamp=10'000*ms, sent=1000*ms, received=3000*ms;
    void push(Ns src=5*ms,Ns rx=5*ms,double x=0,Ns age=8*ms,Ns send_delta=-1){
        stamp+=src;
        received+=rx;
        sent+=send_delta<0?std::max<Ns>(1,src):send_delta;
        std::ostringstream line;
        line<<"V1 "<<stamp<<" "<<stamp+age<<" "<<sent<<" "<<x<<" 0 0 0 0 0 1";
        v.push(line.str(),received);
    }
    void begin(){v.begin_alignment(received);}
    void take(int n){while(n-->0)push();}
    bool ready(){return v.pairable(received);}
    void commit(){assert(ready());v.anchored(44);}
};

template<class Fn> void must_fail(const char* why,Fn fn){
    try{fn();}catch(const std::runtime_error& err){assert(std::string(err.what())==why);return;}
    throw std::runtime_error(std::string("missing VIO protection: ")+why);
}

int main(int argc,char** argv){
    // ev87zjsh logged aggregate gaps, not the native raw stream. Inject the
    // reported timing after four observations. Do not claim a device replay.
    Stream s;s.begin();s.take(4);assert(!s.ready());
    s.push(87'500'000,675'785,.01);
    assert(!s.ready() && s.v.gap_resets==1 && s.v.streak==0 && s.v.count==4);
    s.push(5*ms,5*ms,.013);assert(s.v.last.v[0]==0.);
    s.push(0,1,.013);assert(s.v.repeats==1 && s.v.streak==1);
    s.take(3);assert(!s.ready() && s.v.streak==4);
    s.push();s.commit();assert(s.v.anchor_seq==44 && s.v.streak==5);
    must_fail("vio_discontinuity",[&]{s.push(87'500'000,675'785);});
    must_fail("vio_reanchor",[&]{s.begin();});
    std::cout<<"source gap 87.5 ms after four: reset, 4 insufficient, 5 ready, post-anchor rejected\n";
    Stream rx;rx.take(8);assert(!rx.ready());rx.begin();rx.push(5*ms,81*ms);
    assert(!rx.ready());rx.take(2);rx.push(81*ms,5*ms);
    assert(rx.v.gap_resets==2 && !rx.ready());rx.take(5);rx.commit();
    must_fail("vio_discontinuity",[&]{rx.push(5*ms,81*ms);});
    Stream e;e.begin();e.take(4);e.push(80*ms,80*ms);e.commit();
    e.push(80*ms,80*ms);assert(e.v.gap_resets==0);
    Stream b;b.begin();b.take(3);
    for(int j=0;j<30;++j){b.push(81*ms,81*ms);b.take(4);assert(!b.ready());}
    assert(b.v.gap_resets==30 && !b.v.commissioned);
    Stream lag;lag.begin();lag.push(5*ms,5*ms,0,pose_limit);
    assert(!lag.ready() && lag.v.stale_drops==1 && lag.v.count==0);
    lag.push(80*ms,10*ms,0,50*ms,10*ms);
    lag.push(80*ms,38*ms,0,8*ms,38*ms);lag.take(3);lag.commit();
    must_fail("vio_age_over_limit",[&]{lag.push(5*ms,5*ms,0,pose_limit,117*ms);});
    Stream bad;bad.begin();bad.take(2);
    must_fail("vio_clock",[&]{bad.push(-1,5*ms);});
    Stream duplicate;duplicate.begin();duplicate.take(2);
    must_fail("vio_clock_duplicate",[&]{duplicate.push(0,5*ms,.1);});
    Stream shift;shift.begin();shift.take(4);
    must_fail("vio_position_jump",[&]{shift.push(90*ms,90*ms,5.);});
    Stream map;map.begin();map.take(4);map.push(5*ms,1,0,10*ms,7*ms);
    assert(!map.ready() && map.v.projection_drops==1);
    map.push(5*ms,3*ms,0,8*ms,3*ms);map.take(4);map.commit();
    must_fail("vio_mapped_clock_regression",[&]{map.push(5*ms,1,0,10*ms,7*ms);});
    std::cout<<"receive gap, repeated gaps, boundary, staleness, source/pose/clock checks: passed\n";
    if(argc==2){
        Vio v;std::ifstream f(argv[1]);assert(f);
        std::string line;Ns at=0;
        while(f>>at && std::getline(f,line)){
            if(!v.align_from)v.begin_alignment(at);
            v.push(line,at);
            if(!v.commissioned && v.pairable(at))v.anchored(1);
        }
        assert(v.commissioned && v.count>5);
        std::cout<<"recorded preflight frames="<<v.count<<" startup_resets="<<v.gap_resets<<"\n";
    }
}
