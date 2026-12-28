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
    for(int i=0;i<12;++i){
        FixedSupport monitor;
        XY start{},p{};
        start.paired=true;start.mapped=60*ms;start.pose=55*ms;
        monitor.start(Raise,100,start);
        p.paired=true;p.mapped=100*ms;p.pose=94*ms;
        p.at_pose[0][0]=.007;p.at_pose[1][0]=.0099;
        p.xy[2][0]=.007;p.xy[3][0]=.01025;
        if(i==1)p.paired=false;
        if(i==2)p.xy[2][0]=.01025; // common slip
        if(i==3)p.xy[2][0]=0; // single-side motion
        if(i==4)p.at_pose[1][0]=.0101;
        if(i==5)p.ankle_z[1]=.006;
        if(i==6)p.tilt=.1;
        if(i==7)p.xy[0][0]=.031;
        if(i==8)p.xy[1][0]=.041;
        const auto first=monitor.assess(101,p,101*ms);
        if(i>=1 && i<=8){assert(first==V::stop && monitor.reason && !monitor.confirmed);continue;}
        assert(first==V::wait && !monitor.samples && monitor.pending_seq==101);
        assert(monitor.assess(102,p,102*ms)==V::wait && !monitor.confirmed);
        p.pose=102*ms;p.mapped=106*ms;
        if(i!=9)p.xy[3][0]=.0098;
        if(i==10)p.paired=false;
        const auto check=monitor.assess(104,p,i==11?121*ms:107*ms);
        if(i){
            assert(check==V::stop && monitor.reason && !monitor.confirmed);
        }else{
            assert(check==V::pass && !monitor.reason && monitor.confirmed==1 &&
                   monitor.samples==1 && monitor.raw_peak>.010 && monitor.peak[3]<.010);
        }
    }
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
        if(j<4)changed.xy[j][0]=(j>=2?.0101:j==0?.0301:.0401);
        else changed.tilt=5.01*M_PI/180.;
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

