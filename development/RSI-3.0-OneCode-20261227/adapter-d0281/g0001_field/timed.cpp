// Row and CRC layout exactly match stationary/states.cpp. Use ready timestamps only after validation.
// Passive diagnostic only. No LowCmd type, motor publisher, mode client or image data.
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <dds/dds.hpp>
#include <sys/file.h>
#include <sys/stat.h>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>
#include <iomanip>
#include <optional>
#include <thread>
#include <vector>
#include "statecrc.inc"  // existing field CRC, compiled read-only

using Body = unitree_hg::msg::dds_::LowState_;
using Hand = unitree_go::msg::dds_::MotorStates_;
using namespace std::chrono_literals;
using namespace dds::core::policy;

static int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

static uint32_t checksum(const Body& m) {
    static_assert(sizeof(Body) % 4 == 0);
    std::array<uint32_t, sizeof(Body)/4 - 1> v;
    std::memcpy(v.data(), &m, sizeof(v));
    return crc32(v.data(), v.size());
}

struct Row {
    char lane;
    int64_t arrived, stamp;
    int conflict;
    uint32_t tick=0, mode=0, pr=0, crc=0, computed=0;
    size_t length=0;
    std::array<float, 7> imu{};
    std::array<float, 29> q{}, dq{}, tau{};
    std::array<uint32_t, 29> status{};

    void take(const Body& b) {
        length=29; tick=b.tick(); mode=b.mode_machine(); pr=b.mode_pr();
        crc=b.crc(); computed=checksum(b);
        std::copy_n(b.imu_state().quaternion().begin(),4,imu.begin());
        std::copy_n(b.imu_state().gyroscope().begin(),3,imu.begin()+4);
        for (int j=0; j<29; ++j) {
            const auto& s=b.motor_state()[j];
            q[j]=s.q(); dq[j]=s.dq(); tau[j]=s.tau_est(); status[j]=s.motorstate();
        }
    }
    void take(const Hand& h) {
        length=h.states().size();
        if (length!=6) return;
        for (int j=0; j<6; ++j) {
            const auto& s=h.states()[j];
            q[j]=s.q(); dq[j]=s.dq(); tau[j]=s.tau_est(); status[j]=s.lost();
        }
    }
    void print() const {
        std::cout<<lane<<' '<<arrived<<' '<<stamp<<' '<<conflict<<' '<<length;
        if (lane=='B') {
            std::cout<<' '<<tick<<' '<<mode<<' '<<pr<<' '<<crc<<' '<<computed;
            for (auto v:imu) std::cout<<' '<<v;
        }
        if (length==(lane=='B'?29u:6u)) for (size_t j=0;j<length;++j)
            std::cout<<' '<<q[j]<<' '<<dq[j]<<' '<<tau[j]<<' '<<status[j];
        std::cout<<'\n';
    }
};


#include <atomic>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <limits>
#include <unistd.h>

using ns=int64_t;
static constexpr ns period=2500000, reserve_ns=500000, hand_limit=40000000;
static constexpr int windows=2400;
static bool finite(const Row& v){
    for(size_t i=0;i<v.length;i++)
        if(!std::isfinite(v.q[i]) || !std::isfinite(v.dq[i]) || !std::isfinite(v.tau[i]) ||
           v.status[i] || (v.lane!='B' && (v.q[i]<0 || v.q[i]>1))) return false;
    if(v.lane!='B')return true;
    double norm=0.;
    for(size_t j=0;j<v.imu.size();j++){
        if(!std::isfinite(v.imu[j]))return false;
        if(j<4)norm+=double(v.imu[j])*v.imu[j];
    }
    return std::abs(std::sqrt(norm)-1.)<=.01 && v.pr==0 && v.crc==v.computed;
}

struct Sample {Row row{};ns callback=0,mapped=0;bool advancing=false;};
static bool fresh(const Sample* s, ns t, ns limit){
    return s && s->advancing && s->row.arrived<=t && t>=s->mapped && t-s->mapped<limit;
}
template<class M> struct Lane final: dds::sub::NoOpDataReaderListener<M>{
    const char name;
    std::optional<dds::core::InstanceHandle> writer;
    std::atomic_flag inside=ATOMIC_FLAG_INIT;
    std::atomic<bool> failure{false};
    std::vector<Sample> rows;
    size_t count=0;
    std::atomic<size_t> latest{0};
    ns best=std::numeric_limits<ns>::max();
    explicit Lane(char c):name(c),rows(c=='B'?16000:4000){}
    const Sample* current()const{
        auto r=latest.load(std::memory_order_acquire);
        return r ? &rows[r-1] : nullptr;
    }
    void on_data_available(dds::sub::DataReader<M>& reader) override {
        if(inside.test_and_set(std::memory_order_acquire)){
            failure.store(true);return;
        }
        try{
            auto batch=reader.take();
            for(const auto& item:batch)if(item.info().valid()){
                const auto t=now_ns();
                if(count>=rows.size())throw std::runtime_error("receive_capacity");
                const auto &info=item.info();
                if(!writer)writer=info.publication_handle();
                const auto ts=info.timestamp();
                if(ts.sec()<=0 || ts.sec()>=INT64_MAX/1000000000)throw std::runtime_error("clock");
                Sample &s=rows[count];
                s.callback=t;
                Row &r=s.row;
                r.lane=name;r.stamp=ts.sec()*1000000000LL+ts.nanosec();
                r.conflict=*writer!=info.publication_handle();
                r.take(item.data());
                if(r.length!=(name=='B'?29u:6u) || !finite(r) || r.conflict ||
                   (count && rows[count-1].row.stamp>=r.stamp))failure.store(true);
                const auto step=count ? uint32_t(r.tick-rows[count-1].row.tick) : 1U;
                if(name=='B' && count && (step>=0x80000000U || r.mode!=rows[0].row.mode))failure.store(true);
                s.advancing=name!='B' || step>0;
                best=std::min(best,t-r.stamp);
                s.mapped=r.stamp+best;
                r.arrived=now_ns();
                ++count;
                if(s.advancing && !failure.load()) latest.store(count,std::memory_order_release);
            }
        }catch(...){failure.store(true);}
        inside.clear(std::memory_order_release);
    }
};

struct Slot {
    ns due=0,first=0,done=0;
    ns body=-1,left=-1,right=-1;
    bool first_available=false,available=false;
};
static void collect(std::vector<Row>& rows,std::vector<Slot>& log,int fd) {
    Lane<Body> body('B');
    Lane<Hand> left('L'),right('R');
    const std::string cfg=R"xml(<CycloneDDS><Domain Id="any"><General><Interfaces>
      <NetworkInterface name="enp130s0"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex>
      <Peers><Peer Address="192.168.123.164:7400"/></Peers></Discovery></Domain></CycloneDDS>)xml";
    bool complete=false;
    bool unhealthy=false;
    {
        dds::domain::DomainParticipant dp(0,dds::domain::DomainParticipant::default_participant_qos(),
            nullptr,dds::core::status::StatusMask::none(),cfg);
        dds::sub::Subscriber sub(dp);
        auto qos=sub.default_datareader_qos();
        qos<<Reliability::BestEffort()<<History::KeepLast(64)<<Durability::Volatile();
        dds::topic::Topic<Hand> lt(dp,"rt/brainco/left/state"),rt(dp,"rt/brainco/right/state");
        dds::topic::Topic<Body> bt(dp,"rt/lowstate");
        const auto mask=dds::core::status::StatusMask::data_available();
        dds::sub::DataReader<Hand> l(sub,lt,qos,&left,mask),r(sub,rt,qos,&right,mask);
        dds::sub::DataReader<Body> b(sub,bt,qos,&body,mask);
        const ns end=now_ns()+5000000000LL;
        while(now_ns()<end && !(body.current() && left.current() && right.current()))
            std::this_thread::sleep_for(1ms);
        complete=body.current() && left.current() && right.current();
        if(complete){
            const ns start=now_ns()+10000000;
            ns previous=-1,previous_first=-1;
            for(int i=0;i<windows;i++){
                Slot slot;
                slot.due=start+i*period;
                const ns cutoff=slot.due+period-reserve_ns;
                const auto deadline=std::chrono::steady_clock::time_point(std::chrono::nanoseconds(slot.due));
                std::this_thread::sleep_until(deadline);
                while(true){
                    auto a=body.current();
                    auto x=left.current();
                    auto y=right.current();
                    const ns now=now_ns();
                    const bool ok=now<=cutoff && fresh(a,now,period) &&
                        fresh(x,now,hand_limit) && fresh(y,now,hand_limit) &&
                        !body.failure.load() && !left.failure.load() && !right.failure.load();
                    if(!slot.first){
                        slot.first=now;
                        slot.first_available=ok && a->row.stamp>previous_first;
                        if(slot.first_available)previous_first=a->row.stamp;
                    }
                    slot.done=now;
                    if(ok && a->row.stamp>previous){
                        previous=slot.body=a->row.stamp;
                        slot.left=x->row.stamp;slot.right=y->row.stamp;
                        slot.available=true;
                        break;
                    }
                    if(now>=cutoff)break;
                    // Only wait inside this slot. No catch-up, extrapolation or duplicate tick.
                    std::this_thread::sleep_for(20us);
                }
                log.push_back(slot);
            }
            std::this_thread::sleep_for(10ms);
        }
        const auto fault=[](auto& reader){
            return reader.sample_lost_status().total_count()!=0 ||
                   reader.sample_rejected_status().total_count()!=0 ||
                   reader.requested_incompatible_qos_status().total_count()!=0;
        };
        unhealthy=fault(b) || fault(l) || fault(r);
        b.close();l.close();r.close();
    }
    // No logging or file I/O on the DDS callback or deadline path.
    const auto finish=[&](const auto& src){
        if(src.failure.load() || src.inside.test())unhealthy=true;
        for(size_t i=0;i<src.count;++i){
            const auto& s=src.rows[i];rows.push_back(s.row);
            if(dprintf(fd,"S %c %ld %ld %ld %ld %d\n",s.row.lane,s.row.stamp,s.callback,
                       s.row.arrived,s.mapped,int(s.advancing))<0)throw std::runtime_error("sensor log");
        }
    };
    finish(body);finish(left);finish(right);
    std::stable_sort(rows.begin(),rows.end(),[](const Row&a,const Row&b){return a.arrived<b.arrived;});
    for(const auto& x:log)
        if(dprintf(fd,"T %ld %ld %ld %ld %ld %ld %d %d\n",x.due,x.first,x.done,
                   x.body,x.left,x.right,int(x.first_available),int(x.available))<0)
            throw std::runtime_error("slot log");
    if(unhealthy)throw std::runtime_error("reader fault, date, publisher, CRC or status");
    if(!complete)throw std::runtime_error("incomplete stream discovery");
}
int main(int argc,char**argv) try{
    Body b{};
    b.crc(checksum(b));
    if(b.crc()!=checksum(b)) return 3;
    b.tick(1);
    if(b.crc()==checksum(b))return 3;
    if(argc==2 && std::string(argv[1])=="--check"){
        Sample s;s.advancing=true;s.row.arrived=2;s.mapped=1;
        return fresh(&s,2,period) && !fresh(&s,1,period) && !fresh(&s,period+1,period) &&
            !fresh(nullptr,2,period) && windows*int64_t(period)==6000000000LL ? 0:4;
    }
    if(argc!=4 || std::string(argv[1])!="--observe-timing")return 2;
    const int lock=std::stoi(argv[2]),fd=std::stoi(argv[3]);
    struct stat a{},ref{},bstat{};
    if(lock<3 || fd<3 || lock==fd || fstat(lock,&a) || lstat(OPERATOR_LOCK,&ref) ||
       !S_ISREG(a.st_mode) || !S_ISREG(ref.st_mode) || a.st_dev!=ref.st_dev || a.st_ino!=ref.st_ino ||
       flock(lock,LOCK_EX|LOCK_NB) || fstat(fd,&bstat) || !S_ISREG(bstat.st_mode) ||
       bstat.st_size || bstat.st_uid!=geteuid() || bstat.st_nlink!=1 || (bstat.st_mode&077)) return 4;
    std::vector<Row> rows;rows.reserve(24000);
    std::vector<Slot> log;log.reserve(windows);
    int rc=0;
    try{collect(rows,log,fd);}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';rc=1;}
    std::cout<<std::setprecision(9);
    for(const auto& row:rows)row.print();
    std::cout.flush();
    return std::cout.good()?rc:1;
} catch(...) {return 6;}
