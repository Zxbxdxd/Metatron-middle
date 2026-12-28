// Exercise the unmodified key/offer/stage/stop code. No sockets, DDS or physical writer.
// Transport-only members are replaced by private memory sinks at compile time.
#include <cassert>
#include <filesystem>
#include <iomanip>
#include <string_view>
#include <iostream>
#include <vector>
#include <algorithm>
#include "axes.hpp"
#include "feedback.hpp"
#include <protomotions/deployment/metatron_v1_contract.hpp>

namespace testbus {
std::vector<unsigned char> request;
std::vector<std::array<int64_t,6>> replies;
int photos=0;
int pairs=0;
int fail_at=-1;
int64_t virtual_ns=10'000'000'000;
int64_t current(){return virtual_ns;}
ssize_t inbox(int,void* p,size_t n,int){
    if(request.empty()){errno=EAGAIN;return -1;}
    auto length=request.size();
    std::memcpy(p,request.data(),std::min(length,n));
    request.clear();
    return length;
}
ssize_t reply(int,const msghdr* m,int){
    std::array<int64_t,6> h{};
    std::memcpy(h.data(),m->msg_iov[0].iov_base,sizeof h);
    replies.push_back(h);
    size_t n=0;
    for(size_t j=0;j<m->msg_iovlen;j++)n+=m->msg_iov[j].iov_len;
    return n;
}
ssize_t shutter(int,const void*,size_t n,int){++photos;return n;}
int end(int,int){return 0;}
}
namespace station {
using namespace field;
namespace mt=protomotions::deployment::metatron_v1;
namespace fs=std::filesystem;
#include "reference.hpp"
struct Stats{Ns accepted=150,first_return=1;};
struct Feedback{};
std::pair<Sample,Ns> associate(Feedback&,const Header&,Ns,const fs::path&){
    throw std::logic_error("no test camera");
}
struct Finger{void mode(int){} void q(float){} void dq(float){} void kp(float){} void kd(float){} void tau(float){}};
struct Hand{std::vector<Finger> values;auto& cmds(){return values;}};
struct Bus{
    struct {int topic=0,own=0,registered=0;} gl,gr;
    struct {bool bad=false;} rx;
    bool exclusive=true;
    void ownership(){assert(exclusive);}
};
bool quit=false;
struct Reliability{static int Reliable(int){return 0;}};
struct History{static int KeepLast(int){return 0;}};
namespace dds {
namespace core {struct Duration{static int from_millisecs(int){return 0;}};}
namespace pub {
struct Publisher{unsigned default_datawriter_qos(){return 0;}};
template<class T> struct DataWriter{
    DataWriter(Publisher&,int,unsigned){}
    int instance_handle(){return 1;}
    DataWriter& publication_matched_status(){return *this;}
    int current_count(){return 2;}
    void write(const T&){
        // This sink is an integer counter. Never attach an interface.
        if(testbus::pairs==testbus::fail_at)throw std::logic_error("synthetic_hand_fault");
        ++testbus::pairs;
    }
};
}
}
#define recv testbus::inbox
#define sendmsg testbus::reply
#define send testbus::shutter
#define shutdown testbus::end
#define now testbus::current
#include "entry_session.hpp"
#undef now
#undef recv
#undef sendmsg
#undef send
#undef shutdown
}
using namespace station;
#include "handoff_gate.hpp"

struct Case{
    Sample s{};
    Reference r{};
    Stats stats;
    EntrySession op;
    Projection& k;
    Case(Projection& projection,bool spread,bool tracked=false):k(projection){
        testbus::request.clear();testbus::replies.clear();testbus::photos=0;
        testbus::pairs=0;testbus::fail_at=-1;
        s.imu[0]=1.;s.aligned=true;
        op.spread_required=spread;op.track_palms=tracked;
        op.started=true;
        for(int j=0;j<5;j++)for(int i=0;i<4;i++)r.committed.anchor[j*16+i*5]=1.;
        r.draft=r.committed;
        tick();
    }
    void refresh(){
        ++s.seq;
        testbus::virtual_ns+=ms;
        s.arrival=s.ready=s.mapped=s.pose=s.pose_arrival=s.hand[0]=s.hand[1]=testbus::current();
    }
    void tick(){refresh();op.update(s,stats,r,k);}
    void submit(Ns kind,Ns count=296,Ns token=0){
        const bool query=kind==6 || kind==5;
        Header header{kind,kind==6?0:token?token:18+kind,count,op.shot.load(),testbus::current()+54'900*ms,s.seq};
        std::array<double,48> basis{};
        basis[32]=1.;
        testbus::request.resize(sizeof header+(query?0:sizeof basis));
        std::memcpy(testbus::request.data(),header.data(),sizeof header);
        if(!query)std::memcpy(testbus::request.data()+sizeof header,basis.data(),sizeof basis);
        tick();
    }
    void key(char key){op.key(key);tick();}
    void approve(){
        submit(Spread);assert(op.waiting && !op.busy);
        key('o');assert(!op.waiting && op.busy && op.approved==s.seq);
        refresh();op.stage(r,s);
        assert(r.kind==Spread && r.index==0);
        r.draft.header={s.seq,Spread,r.nonce,0,0,op.track_palms?4:0};
    }
    void serial(Bus& bus,Ns kind,char permission,Ns n){
        submit(kind,n);
        assert(op.waiting && !op.frozen);
        assert(op.prompts[kind]==testbus::current() && op.expires[kind]-op.prompts[kind]==50'000*ms);
        testbus::virtual_ns+=49'898*ms;
        tick();assert(op.waiting && !op.busy && !op.counts[kind]);
        key(permission);
        assert(op.busy && op.kind==kind);
        if(kind==Spread||kind==Raise){
            auto msg=testbus::replies.back();
            assert(msg[0]==9 && msg[1]==op.nonce && msg[2]==kind && msg[3]==s.seq &&
                   msg[4]==n && msg[5]==op.keys[kind] && !op.counts[kind]);
        }
        for(Ns step=0;step<n;step++){
            testbus::virtual_ns+=18*ms;
            refresh();
            op.stage(r,s);
            assert(r.kind==kind && r.nonce==18+kind && r.index==step);
            Ns phase=kind!=Grip?0:step<136?1:step<305?2:step<374?3:step<406?4:5;
            r.draft.header={s.seq,kind,r.nonce,step,phase,
                kind==Grip?2:kind==Walk?1:op.track_palms&&(kind==Spread||kind==Raise)?4:0};
            assert(op.before(r,s));
            r.committed=r.draft;r.ack=s.seq;
            const auto stamp=testbus::current();
            op.finish_step(r,s,s,stamp,bus);
            assert(op.post && op.cursor==step+1);
            if(op.gripped){
                tick();assert(op.post && !op.hold_samples);
                testbus::virtual_ns+=50*ms;
            }
            tick();assert(!op.post);
            auto h=testbus::replies.back();
            assert(h[0]==kind && h[1]==op.nonce && h[2]==step && h[3]==s.seq && h[4]==n && h[5]==stamp);
        }
        assert(!op.busy && !op.waiting && op.counts[kind]==n);
        if(kind!=Grip){
            // A successful, uncoupled static prompt is now committed.
            refresh();r.ack=s.seq;r.committed.header={r.ack,Hold,0,0,0,0};
        }
    }
};
// Exercise the real startup state machine with two counter sinks and a virtual clock.
void test_opening(Projection& k,const fs::path& out){
    auto fails=[](auto run){
        try{run();}
        catch(const std::exception&){return;}
        assert(false);
    };
    auto setup=[](Case& x,Bus& bus,dds::pub::Publisher& pub,int profile=0){
        x.op.started=false;x.op.to_view=true;x.op.opening.enabled=true;
        for(auto& hand:x.op.finger)hand.cmds().resize(6);
        x.s.fingers={0,.006f,0,0,0,0,.299f,.74f,.224f,.338f,.326f,.24f};
        if(profile==2)x.s.fingers.fill(1);
        for(int i=0;i<=20;++i){
            testbus::virtual_ns+=9*ms;x.refresh();
            x.op.opening.inspect(x.s,testbus::current(),true);
            assert(!x.op.opening.attempted && x.op.opening.drive_needed==(i==20));
        }
        x.op.readers(bus,pub);
    };
    auto step=[](Case& x){testbus::virtual_ns+=19*ms;x.refresh();};
    {
        Case x(k,true);Bus bus;dds::pub::Publisher pub;
        x.op.started=false;x.op.to_view=true;
        fails([&]{x.op.readers(bus,pub);});
        fails([&]{x.op.opening.start(x.s,testbus::current());});
        assert(!testbus::pairs && !x.op.linked());
    }
    for(double q:{0.,.004,.043,.08}){
        Case x(k,true);Bus bus;dds::pub::Publisher pub;
        x.op.started=false;x.op.to_view=true;
        auto& op=x.op.opening;op.enabled=true;
        x.s.fingers[7]=q;
        for(int i=0;i<10;++i){op.inspect(x.s,testbus::current(),true);step(x);}
        assert(!op.verified && !op.drive_needed);
        op.inspect(x.s,testbus::current(),true);
        assert(op.already_open && op.verified && !op.drive_needed && !op.started);
        fails([&]{x.op.readers(bus,pub);});
        fails([&]{op.start(x.s,testbus::current());});
        fails([&]{x.op.send_open(x.s,bus);});
        assert(!testbus::pairs && op.trace.empty() && !x.op.linked());
        if(q==.004){
            std::ofstream file(out/"startup_skip_fixture.json");
            file<<std::boolalpha<<std::setprecision(17);
            op.save(file);assert(file.good());
        }
    }
    for(int reason=0;reason<4;++reason){
        Case x(k,true);auto& op=x.op.opening;op.enabled=true;
        for(int i=0;i<=15;++i){
            step(x);
            if(reason==0 && i>=9)x.s.hand[1]-=(i-8)*20*ms;
            if(reason==1 && i==8)x.s.fingers[8]=.15;
            else x.s.fingers[8]=0;
            if(reason==2 && i==8)x.s.aligned=false;
            if(reason==2 && i==9)x.s.aligned=true;
            op.inspect(x.s,testbus::current(),reason!=3||i!=8);
        }
        assert(!op.verified && !op.drive_needed && !op.attempted);
    }
    for(int profile:{0,2,3}){
        Case x(k,true);Bus bus;dds::pub::Publisher pub;setup(x,bus,pub,profile);
        auto& op=x.op.opening;
        op.start(x.s,testbus::current());
        for(int i=0;i<350 && !op.verified;i++){
            const auto prior=op.target;
            if(op.advance(x.s,testbus::current())){
                for(int j=0;j<12;++j)
                    assert(op.target[j]>=0 && op.target[j]<=x.s.fingers[j] &&
                           op.target[j]<=prior[j] && prior[j]-op.target[j]<=.004001);
                x.op.send_open(x.s,bus);
                fails([&]{x.op.send_open(x.s,bus);});
                x.s.fingers=op.target;
                if(profile==3 && op.target[6]==0)x.s.fingers[6]=.05;
            }
            step(x);
        }
        assert(op.verified && op.checked_ns-op.last_ns>=200*ms && op.pairs>0 && !op.unknown);
        assert(op.pairs==(profile==2?250:186));
        assert(op.trace.size()==size_t(op.pairs) && op.returned==op.attempted && op.returned==testbus::pairs);
        assert(!x.op.attempts && !x.op.returns && !x.op.shot && !x.op.busy && !testbus::photos);
        if(!profile){
            std::ofstream file(out/"startup_open_fixture.json");
            file<<std::boolalpha<<std::setprecision(17);
            op.save(file);assert(file.good());
        }
        fails([&]{op.start(x.s,testbus::current());});
        fails([&]{op.advance(x.s,testbus::current());});
        fails([&]{x.op.send_open(x.s,bus);});
    }
    // j18lmh83: body receipt gap 8.120104ms, source delta 1.000418ms.
    // Poll a stale sample during reset. Both hands must update *after*
    // the pause and no command is repeated, including at the 174th pair.
    for(int fault=0;fault<4;++fault){
        Case x(k,true);Bus bus;dds::pub::Publisher pub;setup(x,bus,pub);
        auto& op=x.op.opening;
        op.start(x.s,testbus::current());
        for(int j=0;j<174;++j){
            assert(op.advance(x.s,testbus::current()));
            x.op.send_open(x.s,bus);x.s.fingers=op.target;
            if(j<173)step(x);
        }
        testbus::virtual_ns+=15'500'000;x.refresh();
        testbus::virtual_ns+=8'120'104;
        const auto stale=testbus::current();
        assert(!op.advance(x.s,stale) && op.paused && op.invalid_mask==4);
        assert(!op.verified && !op.prepared && op.pairs==174);
        fails([&]{x.op.send_open(x.s,bus);});
        if(fault==1){
            testbus::virtual_ns+=12*ms;
            fails([&]{op.advance(x.s,testbus::current());});
        }else if(fault==2){
            x.refresh();x.s.hand[0]-=hand_limit;
            fails([&]{op.advance(x.s,testbus::current());});
        }else if(fault==3){
            testbus::virtual_ns+=hand_limit;x.refresh();
            fails([&]{op.advance(x.s,testbus::current());});
        }else{
            x.refresh();x.s.hand[1]=stale;
            assert(!op.advance(x.s,testbus::current()) && op.paused);
            x.refresh();
            assert(op.advance(x.s,testbus::current()) && !op.paused && op.waits==1);
            assert(op.target[7]<op.trace.back().command[7]);
            x.op.send_open(x.s,bus);
            for(int i=0;i<30 && !op.verified;++i){
                x.s.fingers=op.target;step(x);
                if(op.advance(x.s,testbus::current()))x.op.send_open(x.s,bus);
            }
            assert(op.verified && op.pairs==186 && op.longest_wait==2*ms);
        }
        assert(testbus::pairs==(fault?348:372));
    }
    for(int fault=0;fault<10;fault++){
        Case x(k,true);Bus bus;dds::pub::Publisher pub;setup(x,bus,pub);
        auto& op=x.op.opening;
        op.start(x.s,testbus::current());
        assert(op.advance(x.s,testbus::current()));
        if(fault==0)x.op.started=true;
        if(fault==1)x.op.key('x');
        if(fault==2)bus.rx.bad=true;
        if(fault==3)testbus::fail_at=1;
        if(fault==4)testbus::virtual_ns+=20*ms;
        if(fault<=4){
            fails([&]{x.op.send_open(x.s,bus);});
            assert(testbus::pairs==(fault==3));
            if(fault==3){
                assert(op.attempted==2 && op.returned==1 && op.unknown && !op.pairs);
                fails([&]{x.op.send_open(x.s,bus);});
                assert(op.trace.back().begin[1] && !op.trace.back().finish[1]);
            }
        }else if(fault==5){
            fails([&]{op.pair(x.s,[]{},[](int,const Hands&){testbus::virtual_ns+=slot;},testbus::current);});
            assert(op.unknown && op.attempted==1 && !op.pairs);
        }else{
            x.op.send_open(x.s,bus);
            step(x);
            if(fault==6){
                x.s.hand[1]=op.seen[1];
                assert(!op.advance(x.s,testbus::current()));
                step(x);x.s.hand[1]=op.seen[1];
            }else if(fault==7)x.s.fingers[7]=.94;
            else if(fault==8)x.s.rates[0]=NAN;
            else{
                for(int j=0;j<48;++j){
                    if(op.advance(x.s,testbus::current()))x.op.send_open(x.s,bus);
                    else break;
                    step(x);
                }
                assert(op.pairs>1 && op.pairs<13);
                testbus::virtual_ns+=600*ms;x.refresh();
            }
            fails([&]{op.advance(x.s,testbus::current());});
        }
        assert(!op.verified && !x.op.busy && !x.op.shot && !x.op.attempts);
    }
}
int main(int argc,char**argv){
    assert(argc==2 || argc==3);
    Projection k;
    if(argc==3){
        std::ifstream input(argv[2]);
        Opening op;op.enabled=true;
        Sample s;s.aligned=true;
        while(input>>s.seq>>s.mapped>>s.hand[0]>>s.hand[1]){
            for(auto& q:s.fingers){input>>q;assert(input.good());}
            s.arrival=s.ready=s.pose=s.pose_arrival=s.mapped;
            op.inspect(s,s.ready,true);
            if(op.drive_needed || op.verified)break;
        }
        assert(!op.attempted && op.trace.empty() && (op.drive_needed || op.already_open));
        std::cout<<std::boolalpha<<std::setprecision(17);
        op.save(std::cout);return 0;
    }
    test_opening(k,argv[1]);
    {
        // A pending support verification cannot produce a proposal or an
        // acknowledgement. The old readback is not retimestamped.
        Case x(k,true,true);x.approve();
        x.op.post=true;x.op.post_after=testbus::current();x.op.post_seq=x.s.seq;
        auto& m=x.op.supports[0];
        m.pending_at=testbus::current();m.pending_pose=x.s.pose;
        m.pending_seq=x.s.seq;m.last_check.stamp=x.s.mapped;
        auto sent=testbus::replies.size();
        x.refresh();x.s.pose=m.pending_pose;
        x.op.update(x.s,x.stats,x.r,k);
        assert(x.op.awaiting_step_readback() && x.op.post && testbus::replies.size()==sent);
        testbus::virtual_ns+=19*ms;x.tick();
        assert(x.op.frozen && x.op.rejected==9 && !x.op.counts[Spread]);
        assert(std::string(m.reason)=="planted_shift_unconfirmed");
    }
    {
        Case x(k,false);
        x.submit(Spread);
        assert(x.op.frozen && x.op.rejected==3 && !x.op.busy);
    }
    {
        Case x(k,true);
        x.submit(6,1);assert(x.op.rejected==3 && !testbus::photos);
    }
    {
        Case x(k,true);
        x.key('o');x.submit(Spread);x.tick();
        assert(!x.op.busy && !x.op.requested);
        x.key('s');x.key('a');x.key('v');
        assert(!x.op.busy && !testbus::photos && !x.op.keys[Spread]);
        testbus::virtual_ns=x.op.expires[Spread]-ms;
        x.key('o');assert(x.op.rejected==4 && !x.op.busy);
        assert(!x.op.keys[Spread] && !x.op.counts[Spread]);
    }
    {
        Case x(k,true);x.submit(Spread);testbus::virtual_ns+=43'000*ms;
        x.s.q[18]+=.02;x.key('o');
        assert(x.op.retired_spread && !x.op.keys[Spread] && !x.op.counts[Spread]);
        assert(x.op.retired_expires-x.op.retired_prompt==50'000*ms);
        x.s.q[18]=0.;x.tick();x.submit(Spread,296,81);
        assert(x.op.waiting && x.op.prompts[Spread]>x.op.retired_prompt);
        x.op.key('h');assert(x.op.frozen && !x.op.busy);
    }
    {
        Case x(k,true);
        x.submit(Spread);x.s.q[18]=.027;x.key('o');
        assert(x.op.retired_spread && x.op.retired_delta.axis==18 && !x.op.frozen);
        assert(!x.op.busy && !x.op.waiting && !x.op.permits[Spread] && !x.op.keys[Spread]);
        assert(testbus::replies.back()[0]==-2 && testbus::replies.back()[2]==5);
        x.key('o');x.op.stage(x.r,x.s);assert(x.r.kind==Hold);
        x.s.q[18]=0;x.submit(Spread);
        assert(x.op.rejected==3 && x.op.frozen); // old token cannot be loaded
    }
    {
        Case x(k,true);x.submit(Spread);x.s.root[1]=.006;x.key('o');
        assert(x.op.retired_spread && !x.op.busy && x.op.retired_delta.translation==.006);
        x.key('o');
        x.s.root[1]=0;
        x.submit(Spread,296,81);
        x.tick();assert(x.op.waiting && !x.op.requested && !x.op.busy);
        x.key('o');assert(x.op.busy && x.op.permits[Spread]==81);
    }
    {
        Case x(k,true);x.submit(Spread);x.s.fingers[0]=.12;x.key('o');
        assert(x.op.retired_spread && !x.op.busy);
        x.s.fingers[0]=0;x.tick();x.submit(Spread,296,89);
        x.s.q[18]=.02;x.key('o');
        assert(!x.op.frozen && x.op.withdrawn_tokens.size()==2 && !x.op.permits[Spread]);
        x.s.q[18]=0;x.tick();x.submit(Spread,296,90);
        assert(x.op.waiting && !x.op.busy && !x.op.counts[Spread]);
        x.key('o');assert(x.op.permits[Spread]==90 && !x.op.counts[Spread]);
    }
    {
        Case x(k,true);
        x.s.root[0]=.022;x.submit(Spread);
        assert(!x.op.frozen && x.op.withdrawn_tokens.size()==1 && !x.op.permits[Spread]);
        x.s.root[0]=0;x.tick();x.submit(Spread,296,87);
        x.s.root[0]=.105;x.key('o');
        assert(!x.op.frozen && x.op.withdrawn_tokens.size()==2 && !x.op.permits[Spread]);
        x.s.root[0]=0;x.tick();x.submit(Spread);
        assert(x.op.frozen && x.op.rejected==3 && !x.op.counts[Spread]);
    }
    {
        Case x(k,false);HandoffGate g;
        x.s.dq[4]=.201;
        assert(!g.observe(x.s,testbus::current()) && g.axis==4);
        x.s.dq[4]=0;
        for(int i=0;i<150;++i){x.refresh();assert(!g.observe(x.s,testbus::current()));}
        x.refresh();assert(g.observe(x.s,testbus::current()));
        g.probed(1,22*ms);assert(!g.hot(22*ms));
        g.probed(23*ms,34*ms);assert(g.hot(35*ms) && !g.hot(135*ms));
        x.s.imu[4]=.41;assert(!g.observe(x.s,testbus::current()));
    }
    {
        Case x(k,true,true);x.approve();
        x.r.draft.header[5]=0;
        assert(!x.op.before(x.r,x.s) && x.op.rejected==8 && x.op.freeze_required);
    }
    {
        Case x(k,true,true);x.approve();
        x.r.draft.anchor[3]=.0005;
        assert(!x.op.before(x.r,x.s) && x.op.rejected==8);
    }
    {
        Case x(k,true,true);x.approve();
        assert(x.op.before(x.r,x.s));
        x.op.history.open(std::filesystem::path(argv[1])/"fake-progress.bin",std::ios::binary);
        Bus bus;
        x.r.committed=x.r.draft;
        x.op.finish_step(x.r,x.s,x.s,testbus::current(),bus);
        assert(x.op.awaiting_step_readback() && x.op.counts[Spread]==1);
        auto b=x.s;
        b.mapped=x.op.post_after-1;
        x.op.update(b,x.stats,x.r,k);
        assert(x.op.awaiting_step_readback());
        x.s.root[0]=.012;
        x.tick();
        assert(x.op.frozen && x.op.rejected==9 && !x.op.awaiting_step_readback());
        assert(x.op.supports[0].reason && x.op.freeze_required);
        x.op.stage(x.r,x.s);assert(x.r.kind==Freeze);
    }
    {
        Case x(k,true);x.approve();
        x.key('h');assert(x.op.frozen && x.op.withdrawn(x.r));
        x.op.stage(x.r,x.s);assert(x.r.kind==Freeze);
    }
    {
        Case x(k,false);x.submit(6,1);x.key('v');
        assert(testbus::photos==1);
        x.submit(6,2);assert(x.op.rejected==3 && testbus::photos==1);
    }
    {
        Case x(k,true);x.op.spread_done=true;x.op.permits[8]=4;
        x.submit(Spread);assert(x.op.rejected==3 && !x.op.busy);
    }
    {
        Case x(k,true);x.op.spread_done=true;x.op.permits[8]=4;
        x.submit(6,1);x.key('v');x.submit(Raise,514);
        assert(x.op.waiting);x.key('o');assert(!x.op.busy);
        x.key('a');assert(x.op.busy && x.op.kind==Raise && x.op.keys[1]);
        x.key('x');assert(x.op.frozen && !x.op.busy);
    }
    {
        Case x(k,false);x.op.raised=true;x.op.shot=2;
        x.r.ack=31;x.r.committed.header={31,Compact,29,404,0,0};
        x.submit(5,0);
        assert(testbus::replies.back()[0]==5 && testbus::replies.back()[5]==0);
        x.submit(Walk,162);
        assert(x.op.rejected==3 && x.op.frozen && !x.op.permits[Walk]);
    }
    for(auto denied:{Compact,Walk,Grip}){
        Case x(k,false);x.op.raised=true;x.op.shot=2;x.op.to_view=true;
        x.r.ack=32;x.r.committed.header={32,Hold,0,0,0,0};
        x.submit(denied,162);
        assert(x.op.rejected==3 && !x.op.busy && !x.op.waiting && !x.op.left && !x.op.right);
    }
    {
        Case x(k,true);x.op.to_view=true;x.op.spread_done=true;
        x.submit(6,1);x.key('v');assert(testbus::photos==1);
        x.op.raised=true;x.submit(6,2);x.key('v');assert(testbus::photos==2);
        x.op.walked=true;x.submit(6,3);assert(x.op.rejected==3 && testbus::photos==2);
        Bus a;dds::pub::Publisher publisher;
        bool blocked=false;
        try{x.op.readers(a,publisher);}catch(...){blocked=true;}
        assert(blocked && !x.op.left && !x.op.right && !a.gl.own && !a.gr.own);
    }
    {
        Case x(k,false);x.op.raised=true;x.op.shot=2;
        x.r.ack=32;x.r.committed.header={32,Hold,0,0,0,2};
        assert(!x.r.stationary_prompt());
        x.r.committed.header={32,Hold,0,0,0,0};
        x.submit(5,0);
        assert(testbus::replies.back()[0]==5 && testbus::replies.back()[5]==1);
        x.submit(Walk,162);
        assert(x.op.waiting && !x.op.busy && !x.op.permits[Walk]);
        x.key('w');assert(x.op.busy && x.op.permits[Walk]);
    }
    // Both positive paths and the restricted view path use private
    // files, a deterministic clock, and no publisher implementation.
    {
        Case x(k,false);x.op.raised=true;x.op.shot=2;x.op.permits[Compact]=88;
        x.submit(Grip,510);
        assert(x.op.rejected==3 && x.op.frozen && !x.op.gripped && !testbus::pairs);
    }
    {
        Case x(k,false);x.op.raised=true;x.op.walked=true;x.op.shot=2;
        x.submit(Grip,510);
        assert(x.op.rejected==3 && !x.op.gripped && !testbus::pairs);
    }
    for(int test:{0,1,2,3}){
        Case x(k,true,true);
        auto prefix=fs::path(argv[1])/("simulated-"+std::to_string(test));
        x.op.history.open(prefix.string()+"-progress.bin",std::ios::binary);
        x.op.ledger.open(prefix.string()+"-fingers.bin",std::ios::binary);
        for(auto& h:x.op.finger)h.cmds().resize(6);
        x.op.to_view=test==2;
        Bus bus;dds::pub::Publisher pub;
        if(!x.op.to_view)x.op.readers(bus,pub);
        x.serial(bus,Spread,'o',296);
        x.submit(6,1);x.key('v');assert(testbus::photos==1);
        x.serial(bus,Raise,'a',498);
        x.submit(6,2);x.key('v');assert(testbus::photos==2);
        assert(!testbus::pairs && x.op.supports[0].samples==296 && x.op.supports[1].samples==498);
        if(test==2){
            x.submit(Grip,424);
            assert(x.op.frozen && !testbus::pairs && !x.op.left && !x.op.right);
            continue;
        }
        if(test==1){
            x.serial(bus,Compact,'p',405);
            x.serial(bus,Walk,'w',162);
            x.submit(6,3);x.key('v');assert(testbus::photos==3);
        }
        if(test==3){
            testbus::fail_at=1;
            try{x.serial(bus,Grip,'g',424);assert(false);}
            catch(const std::logic_error& e){assert(std::string(e.what())=="synthetic_hand_fault");}
            assert(testbus::pairs==1 && x.op.hand_unknown && x.op.counts[Grip]==0 && x.op.attempts==2);
            continue;
        }
        x.serial(bus,Grip,'g',424);
        assert(x.op.gripped && x.op.hold_samples && x.op.counts[Grip]==424 && testbus::pairs==848);
        std::array<Ns,5> approved{136,169,69,32,18};
        assert(x.op.phases==approved && !x.op.hand_unknown);
        x.key('g');assert(!x.op.busy && testbus::pairs==848);
        x.key('x');assert(x.op.frozen);
    }
    std::cout<<"PASS isolated O/V/A/P/W/V/G, 848 finger events, partial pair, view-only, H/X, drift, stale and no retry\n";
}

