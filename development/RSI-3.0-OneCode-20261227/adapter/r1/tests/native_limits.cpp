// Exercise the native controller-side authority checks in a binary with no DDS.
#include <cassert>
#include <filesystem>
#include "axes.hpp"
#include "feedback.hpp"
#include "r2_clock.hpp"
#include "feedback_budget.hpp"
#include "hold_schedule.hpp"
#include "write_observer.hpp"
#include "checked_write.hpp"
#include "owner_io.hpp"
namespace station {
using namespace field;
constexpr Ns Raise=1,Spread=8;
using Five=std::array<double,80>;
#include "fixed_support.hpp"
}
using namespace station;

static void support_tests(){
    using V=FixedSupport::Verdict;
    using XY=FixedSupport::PoseXY;
    auto origin=[](){
        XY b{};b.paired=true;b.mapped=100*ms;b.pose=60*ms;return b;
    };
    auto sample=[&](int i){
        XY v{};v.paired=true;v.mapped=(100+20*i)*ms;v.pose=v.mapped-6*ms;
        v.lo=v.pose-ms/2;v.hi=v.pose+ms/2;return v;
    };
    auto set_common=[&](XY& v,double x,double y=0.){
        v.at_pose[0]={x,y};v.at_pose[1]={x+.0003,y-.0001};
        v.xy[2]=v.at_pose[0];v.xy[3]=v.at_pose[1];
    };
    auto baseline=[&](FixedSupport& m){
        m.start(Raise,1,origin());
        XY v=sample(1);set_common(v,.009);v.xy[0]={.009,0};v.xy[1]={.009,0};v.tilt=.02;
        assert(m.assess(101,v,122*ms)==V::pass);
    };
    // Recorded trigger shapes (18:10/18:11, 18:32, 18:54): paired ankle
    // estimates move together by ~10-12 mm with <1 mm relative change and
    // no vertical step. Shared Insight9/VIO drift must not stop the raise.
    for(auto run:{0,1}){
        FixedSupport m;m.start(Raise,1,origin());
        for(int i=1;i<=8;++i){
            XY v=sample(i);
            if(!run)set_common(v,.01227814946,-.00199574935);
            else{
                v.at_pose[0]={.00568861225,-.00556349548};
                v.at_pose[1]={.00843059690,-.00623932567};
                v.xy[2]=v.at_pose[0];v.xy[3]=v.at_pose[1];
            }
            v.xy[0]={.012,0};v.xy[1]={.012,0};v.tilt=.02;
            v.ankle_z={run?.001788:.001,run?.00190944:.001};
            assert(m.assess(2+i,v,v.mapped+2*ms)==V::pass);
        }
        assert(m.paired_samples==8 && m.raw_peak>.010 && m.common_peak>.009 &&
               m.difference_peak<.005 && m.confirmed==0);
    }
    // 278dmyd5: both ankles drift ~9 mm vertically together with the common
    // horizontal drift; no relative vertical change, so it is allowed.
    {
        FixedSupport m;m.start(Raise,1,origin());
        XY v=sample(1);set_common(v,.0122,-.002);v.xy[0]={.012,0};v.xy[1]={.012,0};
        v.tilt=.01;v.ankle_z={.00903,.00866};
        assert(m.assess(102,v,122*ms)==V::pass);
        assert(m.raw_peak>.012 && m.last_vertical>.009);
    }
    // 098vky_z: common drift ~19 mm with 2.9 mm differential and a 6.4 mm
    // relative ankle height residual stayed under the paired residual limits.
    {
        FixedSupport m;baseline(m);
        XY v=sample(2);set_common(v,.019,0);v.xy[0]={.019,0};v.xy[1]={.019,0};
        v.tilt=.02;v.ankle_z={.00643,0};
        assert(m.assess(102,v,142*ms)==V::pass);
    }
    // 4bvbhf4f: common ~7 mm with a 5.9 mm differential and 7.3 mm relative
    // height residual. Removing the shared component leaves small residuals.
    {
        FixedSupport m;baseline(m);
        XY v=sample(2);
        v.at_pose[0]={.010,0};v.at_pose[1]={.004,0};
        v.xy[2]=v.at_pose[0];v.xy[3]=v.at_pose[1];
        v.xy[0]={.010,0};v.xy[1]={.010,0};v.tilt=.02;v.ankle_z={.00734,0};
        assert(m.assess(102,v,142*ms)==V::pass);
    }
    // 8y8uxyzk-style mixed estimates around 10 mm still pass when the paired
    // difference and vertical height stay small.
    {
        FixedSupport m;m.start(Raise,17091,origin());
        XY v=sample(8);
        v.xy[2][0]=.010083;v.xy[3][0]=.00990;
        v.at_pose[0][0]=.009349;v.at_pose[1][0]=.009307;
        assert(m.assess(25639,v,v.mapped+ms)==V::pass);
    }
    // 89x0v70f: 30.5 mm pelvis estimate drift passed, 51 mm still stops.
    {
        FixedSupport m;baseline(m);
        XY v=sample(2);set_common(v,.009);v.xy[0]={.031,0};v.xy[1]={.032,0};v.tilt=.03;
        assert(m.assess(102,v,142*ms)==V::pass);
        XY bad=sample(3);set_common(bad,.009);bad.xy[0]={.051,0};bad.xy[1]={.032,0};bad.tilt=.03;
        assert(m.assess(103,bad,162*ms)==V::stop && m.reason &&
               std::string(m.reason)=="planted_pelvis_shift");
    }
    // Counterexamples: real differential motion, one-sided motion, vertical
    // change and drift beyond max_common still stop.
    for(int fault=0;fault<5;++fault){
        FixedSupport m;baseline(m);
        XY v=sample(2);
        if(fault==0)set_common(v,.036);                    // >35 mm common drift
        else if(fault==1){set_common(v,.012);v.at_pose[1]={.001,0};v.xy[3]=v.at_pose[1];}
        else if(fault==2){v.at_pose[0]={.0105,0};v.at_pose[1]={0,0};v.xy[2]=v.at_pose[0];v.xy[3]=v.at_pose[1];}
        else if(fault==3){set_common(v,.012);v.ankle_z[0]=.012;}
        else {set_common(v,.009);v.xy[0][0]=.051;}
        v.xy[0][0]=fault==4?.051:(fault<4?.012:.009);
        v.xy[1][0]=fault<4?.012:.009;v.tilt=.02;
        auto r=m.assess(102,v,142*ms);
        assert(r==V::stop && m.reason);
    }
    // Mixed-time raw estimate above max_common while the paired estimate is
    // small still stops (no new pose may be invented).
    {
        FixedSupport m;baseline(m);
        XY v=sample(2);set_common(v,.009);
        v.xy[2]={.036,0};v.xy[3]={.036,0};v.xy[0]={.009,0};v.xy[1]={.009,0};v.tilt=.02;
        assert(m.assess(102,v,142*ms)==V::stop && m.reason &&
               std::string(m.reason)=="planted_ankle_shift");
    }
    // An unpaired elevated sample cannot be certified.
    {
        FixedSupport m;baseline(m);
        XY v=sample(2);set_common(v,.012);v.paired=false;
        v.xy[0]={.012,0};v.xy[1]={.012,0};v.tilt=.02;
        assert(m.assess(102,v,142*ms)==V::stop && m.reason &&
               std::string(m.reason)=="planted_time_unpaired");
    }
    // A stale pose is withheld; it cannot pass on the original budget.
    {
        FixedSupport m;baseline(m);
        XY v=sample(12);set_common(v,.009);v.mapped=300*ms;v.pose=140*ms;
        v.lo=v.pose-ms/2;v.hi=v.pose+ms/2;
        v.xy[0]={.009,0};v.xy[1]={.009,0};v.tilt=.02;
        assert(m.assess(102,v,300*ms)==V::wait);
        assert(m.assess(103,v,326*ms)==V::stop && m.reason);
    }
    // Chest and tilt counterexamples.
    for(int fault=0;fault<2;++fault){
        FixedSupport m;baseline(m);
        XY v=sample(2);set_common(v,.009);v.xy[0]={.009,0};v.xy[1]={.009,0};
        if(!fault){v.xy[1]={.061,0};v.tilt=.02;}
        else v.tilt=8.6*M_PI/180.;
        assert(m.assess(102,v,142*ms)==V::stop && m.reason &&
               (std::string(m.reason)=="planted_torso_shift" ||
                std::string(m.reason)=="planted_tilt_change"));
    }
    // Interpolated source brackets at the VIO stamp still work.
    for(Ns delay:{54'827'373LL,62'008'308LL,70'469'736LL}){
        FixedSupport::History cache;
        struct {std::mutex mu;std::array<Sample,256> recent;} rx{};
        Sample s{};s.aligned=true;
        for(int j=1;j<=230;++j){
            s.seq=j;s.mapped=(150+j)*ms;s.pose=s.mapped-delay;
            rx.recent[j%256]=s;
            if(j%4==2)cache.ingest(rx,s);
        }
        FixedSupport::History::Frame l,r;
        assert(cache.bracket(s,l,r) && l.stamp<=s.pose && r.stamp>=s.pose &&
               r.seq==l.seq+1 && r.stamp-l.stamp==ms);
        s.pose=s.mapped-100*ms;
        assert(!cache.bracket(s,l,r));
    }
    FixedSupport::History ring;
    Sample s;s.aligned=true;s.seq=1;s.mapped=100*ms;s.pose=100*ms;
    ring.push(s);
    FixedSupport::History::Frame a,b;
    assert(ring.bracket(s,a,b) && a.stamp==s.pose && b.stamp==s.pose);
    s.seq++;s.mapped+=ms;s.pose+=ms/2;ring.push(s);
    assert(ring.bracket(s,a,b) && a.stamp<s.pose && b.stamp>s.pose);
    s.seq++;s.mapped+=3*ms;s.pose+=ms;ring.push(s);
    assert(!ring.bracket(s,a,b)); // no interpolation across a receive gap
    s.seq++;s.source_gap_epoch++;s.mapped+=ms;ring.push(s);
    assert(!ring.bracket(s,a,b));
}
static void io_tests(const std::filesystem::path& dir){
    auto fails=[](auto fn){try{fn();}catch(const std::exception&){return;}assert(false);};
    auto temp=dir/"queued";std::filesystem::create_directories(temp);
    {
        ReturnLog<> sink(temp);
        std::array<unsigned char,1208> row{};
        std::array<unsigned char,984> policy{};
        for(int i=0;i<1500;++i){
            sink.available();row.fill(i%251);sink.push(row,true);
            if(!(i%10)){policy.fill(i%251);sink.push(policy,false);}
        }
        sink.finish();assert(sink.tail.load()==1650);
        std::ifstream w(temp/"writes.bin",std::ios::binary),p(temp/"policy.bin",std::ios::binary);
        for(int i=0;i<1500;++i){
            w.read(reinterpret_cast<char*>(row.data()),row.size());
            for(auto x:row)assert(x==i%251);
            if(!(i%10)){
                p.read(reinterpret_cast<char*>(policy.data()),policy.size());
                for(auto x:policy)assert(x==i%251);
            }
        }
        assert(w.good() && p.good() && w.peek()==EOF && p.peek()==EOF);
        LinkHealth health;
        health.began.store(1);
        health.verify(99*ms);fails([&]{health.verify(100*ms+1);});
        health.lost.store(true);fails([&]{health.verify(2);});
        OwnerTiming timing;timing.mark(OwnerTiming::sleep);
        timing.mark(OwnerTiming::task);timing.save(temp,health,sink);
    }
    {
        // Simulate a consumer that cannot drain a single record. Keep all
        // returned records, stop before the queue is full, never overwrite.
        ReturnLog<64> sink(temp);sink.writer.request_stop();sink.writer.join();
        for(int i=0;i<32;++i){sink.available();sink.push(i,true);}
        fails([&]{sink.available();});
        assert(sink.high_water==32 && sink.tail.load()==0);
        fails([&]{sink.finish();});
    }
    {
        ReturnLog<64> sink(temp);sink.failure.store(true);
        fails([&]{sink.available();});fails([&]{sink.finish();});
    }
    {
        LinkHealth guard;std::atomic<int> calls=0;
        guard.start([&]{if(++calls>1)throw std::runtime_error("simulated_link_loss");});
        while(!guard.lost.load() && now()-guard.began.load()<2'000*ms)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        assert(guard.lost.load());fails([&]{guard.verify(now());});
    }
    {
        // Controlled external-status stall. No actual power/device access.
        std::atomic<unsigned> calls=0;
        std::atomic<bool> release=false;
        LinkHealth guard;
        guard.start([&]{
            if(++calls==2)while(!release.load())std::this_thread::yield();
        });
        const auto begin=now();
        while(calls<2 && now()-begin<2'000*ms)std::this_thread::sleep_for(std::chrono::milliseconds(1));
        assert(calls==2);
        const Ns check_at=guard.began.load();
        for(int i=40;i<=72;i++)assert(guard.current(check_at+i*ms));
        assert(!guard.current(check_at+100*ms));
        release.store(true);
    }
}

int main(int argc,char**argv) {
    assert(argc==2);
    support_tests();io_tests(argv[1]);
    Five start{};
    for(int j=0;j<5;j++)for(int k=0;k<4;k++)start[j*16+k*5]=1.;
    const Ns count=296;
    for(auto kind:{Spread,Raise}){
        TerminalBounds limit;
        assert(!limit.permits(start,start,kind,count-180,count));
        limit.accepted(start,count-181,count);
        assert(limit.permits(start,start,kind,count-180,count));
        auto q=start;
        q[55]+=.0002;q[71]-=.0002;
        assert(!limit.permits(start,q,kind,count-175,count));
        assert(limit.permits(start,q,kind,count-174,count));
        assert(!limit.permits(start,q,kind,count-100,count));
        assert(limit.permits(q,q,kind,count-100,count));
        auto wrong=start;wrong[3]+=.0001;
        assert(!limit.permits(start,wrong,kind,count-174,count));
        wrong=start;wrong[49]+=.0001;
        assert(!limit.permits(start,wrong,kind,count-174,count));
        wrong=start;wrong[55]+=.001;
        assert(!limit.permits(start,wrong,kind,count-174,count));
        wrong=start;wrong[55]+=(kind==Spread?.0091:.0371);
        assert(!limit.permits(wrong,wrong,kind,count-174,count));
        wrong=start;wrong[55]-=.0001;
        assert(limit.permits(start,wrong,kind,count-174,count)==(kind==Raise));
        wrong=start;wrong[51]+=.0002;
        assert(limit.permits(start,wrong,kind,count-174,count)==(kind==Raise));
        assert(!limit.permits(start,start,kind,count,count));
        wrong=start;wrong[51]=std::numeric_limits<double>::quiet_NaN();
        assert(!limit.permits(start,wrong,kind,count-174,count));
    }
    for(int j=0;j<5;++j){
        FixedSupport monitor;
        FixedSupport::PoseXY origin{};
        monitor.start(Spread,100,origin);
        assert(monitor.observe(101,origin));
        auto changed=origin;
        if(j<4)changed.xy[j][0]=(j>=2?.0351:j==0?.0501:.0601);
        else changed.tilt=8.01*M_PI/180.;
        assert(!monitor.observe(102,changed));
        assert(monitor.failed_seq==102 && monitor.reason);
        bool latched=false;
        try{monitor.observe(103,origin);}catch(...){latched=true;}
        assert(latched);
    }
    WriteObserver observer{};
    HoldSchedule schedule{};
    for(int i=0;i<145;++i){
        CallEvent e{};e.start=10;e.before_api=20;e.end=600020;e.returned=true;
        CallSample a{};a.cpu=100;a.voluntary=0;a.preemptions=0;a.faults=0;a.processor=1;
        CallSample b=a;b.cpu+=12345;b.preemptions=1;b.processor=4;b.wall=e.end;
        observer.finish(e,a,b,2000,16,i!=144);
    }
    assert(observer.count==145 && observer.last.cpu_ns==12345 && observer.migrations==145);
    assert(observer.last.preemptions==1 && !observer.last.within_window);
    observer.save(std::filesystem::path(argv[1]),schedule,1);
    std::cout<<"PASS native fixed support, timestamp brackets, independent VIO confirmation, slip limits, "
                "terminal XYZ, hold latch, asynchronous log (1650 records), stalled consumer, disk error, "
                "link failure, blocked probe and bounded writer trace\n";
}

