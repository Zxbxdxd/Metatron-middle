#pragma once
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/go2/MotorCmds_.hpp>
#include <dds/dds.hpp>
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <poll.h>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <sys/file.h>
#include <sys/resource.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include "statecrc.inc"

namespace field {
using namespace std::chrono_literals;
using namespace dds::core::policy;
using State=unitree_hg::msg::dds_::LowState_;
using HandState=unitree_go::msg::dds_::MotorStates_;
using Low=unitree_hg::msg::dds_::LowCmd_;
using Hand=unitree_go::msg::dds_::MotorCmds_;
using Ns=int64_t;
using Vec=std::array<double,3>;
using Row=std::array<double,29>;
using Hands=std::array<double,12>;
using Stamp=dds::core::InstanceHandle;
constexpr Ns ms=1000000, slot=2500000, period=20*ms, pose_limit=300*ms, hand_limit=40*ms;
// Motion writes keep the original 100 ms odometry freshness; stationary Hold
// writes tolerate a bounded VIO transport pause (camera capture on G1 shares
// the Insight9/SSH datapath). See FeedbackBudget::hold_until.
constexpr Ns motion_pose_limit=100*ms;
constexpr Ns hardware_age=8*ms; // upper bound of the registered G1 position interface
constexpr Ns reserve=500000;
constexpr double tilt=29.79*M_PI/180.;
constexpr auto xml=R"xml(<CycloneDDS><Domain Id="any"><General><Interfaces><NetworkInterface name="enp130s0"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex><Peers><Peer Address="192.168.123.164:7400"/></Peers></Discovery></Domain></CycloneDDS>)xml";

inline Ns now(){return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();}
inline void check(bool ok,const char* label){if(!ok)throw std::runtime_error(label);}
inline void pause_poll(){
#if defined(__x86_64__)
    __builtin_ia32_pause();
#else
    std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
}
inline void wait_until(Ns due){
    // Sleep through the bulk of the wait on this thread only. Avoid two
    // continuously busy cores competing with the policy and receive threads.
    const Ns alarm=due-300000;
    if(now()<alarm){
        timespec absolute{alarm/1000000000L,alarm%1000000000L};
        int rc;
        do{rc=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&absolute,nullptr);}while(rc==EINTR);
        check(rc==0,"timer_failure");
    }
    while(now()<due)pause_poll();
}
// Pick the least-busy cores for this process's real-time threads at startup.
// The shared workstation can carry unrelated parallel jobs; fixed CPU numbers
// (the former 5/6/7 inference and 10/11 writer groups) can then be saturated
// and preempt a DDS write or feedback read for tens of milliseconds. Threads
// still receive disjoint small groups; scheduling policy and other processes
// are never changed.
inline const std::vector<int>& ranked_cpus(){
    static const std::vector<int> ranking=[]{
        auto read=[]{
            std::vector<std::array<unsigned long long,2>> out;
            std::ifstream f("/proc/stat");
            std::string line;
            while(std::getline(f,line)){
                if(line.rfind("cpu",0)!=0 || line.size()<4 || line[3]==' ')continue;
                std::istringstream s(line);
                std::string name; s>>name;
                if(name.size()<=3)continue;
                const int id=std::atoi(name.c_str()+3);
                std::vector<unsigned long long> vals;
                unsigned long long v=0;
                while(s>>v)vals.push_back(v);
                if(vals.size()<4 || id<0)continue;
                unsigned long long total=0,idle=0;
                for(size_t i=0;i<vals.size() && i<8;++i){
                    total+=vals[i];
                    if(i==3 || i==4)idle+=vals[i];
                }
                if(id>=(int)out.size())out.resize(id+1,{0,0});
                out[id]={total,idle};
            }
            return out;
        };
        const auto a=read();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        const auto b=read();
        std::vector<std::pair<double,int>> scored;
        for(size_t i=0;i<a.size() && i<b.size();++i){
            if(a[i][0]==0 || b[i][0]<=a[i][0] || b[i][1]<a[i][1])continue;
            const double busy=1.-double(b[i][1]-a[i][1])/double(b[i][0]-a[i][0]);
            scored.push_back({busy,(int)i});
        }
        std::sort(scored.begin(),scored.end());
        std::vector<int> result;
        for(const auto& item:scored)result.push_back(item.second);
        return result;
    }();
    return ranking;
}
inline std::vector<int> cpu_group(size_t offset,size_t count){
    const auto& rank=ranked_cpus();
    std::vector<int> out;
    for(size_t i=0;i<count && !rank.empty();++i)out.push_back(rank[(offset+i)%rank.size()]);
    return out;
}
// Affinity is private to the calling thread. The receiver pool is created
// before the clock thread, never on the dedicated NIC or display IRQ core.
struct CpuScope {
    cpu_set_t original{};
    bool saved=false;
    explicit CpuScope(const std::vector<int>& desired){
        if(sched_getaffinity(0,sizeof original,&original))return;
        cpu_set_t group;
        CPU_ZERO(&group);
        for(int i:desired)if(CPU_ISSET(i,&original))CPU_SET(i,&group);
        saved=CPU_COUNT(&group)>=2 && !sched_setaffinity(0,sizeof group,&group);
    }
    explicit CpuScope(std::initializer_list<int> desired):
        CpuScope(std::vector<int>(desired)){}
    void restore(){
        if(saved)check(!sched_setaffinity(0,sizeof original,&original),"restore_process_affinity");
        saved=false;
    }
    ~CpuScope(){if(saved)(void)sched_setaffinity(0,sizeof original,&original);}
};
inline void timer_setup(bool pacing=false){
    // Only this thread. Leave IRQ, DDS, SSH, other tasks and global scheduling unchanged.
    check(!prctl(PR_SET_TIMERSLACK,1UL,0,0,0),"timer_slack");
    if(!pacing)return;
    CpuScope timer(cpu_group(0,2));
    timer.saved=false;  // stays with this thread until its termination
}
inline bool online(const char* path){int value=0;return (std::ifstream(path)>>value)&&value==1;}
inline void hardware(){
    check(online("/sys/class/power_supply/ADP0/online"),"external_power_lost");
    check(online("/sys/class/net/enp130s0/carrier"),"G1_link_lost");
}
template<class M> uint32_t checksum(const M& msg) {
    static_assert(sizeof(M)%4==0);
    std::array<uint32_t,sizeof(M)/4-1> words;
    std::memcpy(words.data(),&msg,sizeof(words));
    return crc32(words.data(),words.size());
}
template<typename T> bool finite(const T& a){
    for(auto x:a)if(!std::isfinite(x))return false;
    return true;
}
template<typename T> double squared(const T& x){double r=0;for(auto a:x)r+=a*a;return r;}
inline double yaw(const double* q){
    return std::atan2(2*(q[0]*q[3]+q[1]*q[2]),1.-2*(q[2]*q[2]+q[3]*q[3]));
}
inline Vec rotate(const Vec& p,double a){
    return {std::cos(a)*p[0]-std::sin(a)*p[1],std::sin(a)*p[0]+std::cos(a)*p[1],p[2]};
}

// A complete sample accompanies every policy request. All times are nanoseconds
// in the host monotonic domain except the original DDS source stamp.
struct Sample {
    Ns seq=0,tick=0,mode=0,arrival=0,stamp=0,mapped=0,ready=0;
    Ns hand[2]{},pose=0,pose_arrival=0,flags=0;
    Row q{},dq{},tau{};
    std::array<double,7> imu{};
    Vec root{},velocity{};
    Hands fingers{},rates{},current{};
    bool aligned=false; // outside the IPC prefix
    Ns gap_epoch=0,source_gap_epoch=0;
    Ns hand_seq[2]{},hand_rx[2]{};
    Ns invalid(Ns t,Ns hold=0)const{
        // 1 unaligned, 2 clock/order, 4 body, 8 left, 16 right, 32 VIO.
        Ns issues=aligned?0:1;
        if(mapped>arrival || arrival>ready || ready>t || pose>pose_arrival ||
           pose_arrival>arrival || std::max(hand[0],hand[1])>arrival)issues|=2;
        if(seq<=0 || mapped<=0 || t+hold-mapped>=hardware_age)issues|=4;
        if(hand[0]<=0 || t+hold-hand[0]>=hand_limit)issues|=8;
        if(hand[1]<=0 || t+hold-hand[1]>=hand_limit)issues|=16;
        if(pose<=0 || t+hold-pose>=pose_limit)issues|=32;
        return issues;
    }
    bool good(Ns t,Ns hold=0)const{return invalid(t,hold)==0;}
};
constexpr size_t frame_bytes=offsetof(Sample,aligned);
static_assert(frame_bytes==8*(12+87+7+6+36));
struct Pose {
    Ns stamp=0,received=0,mapped=0,wall=0,sent=0;
    Vec p{},v{};
    std::array<double,4> quat{};
};
#include "vio_startup.hpp"
struct Source {
    std::optional<Stamp> id;
    Ns stamp=0,offset=INT64_MAX;
    Ns update(const dds::sub::SampleInfo& info,Ns t){
        auto ts=info.timestamp();
        if(!id)id=info.publication_handle();
        check(*id==info.publication_handle() && ts.sec()>0 && ts.sec()<INT64_MAX/1000000000,"publisher_or_stamp");
        Ns value=ts.sec()*1000000000LL+ts.nanosec();
        check(value>stamp,"source_clock_regressed");
        stamp=value;
        offset=std::min(offset,t-value);
        return stamp+offset;
    }
};

#include "robot.hpp"
struct Feedback {
    std::mutex mu;
    std::atomic<Ns> announced{0};
    std::atomic<int> body_cpu{-1};
    std::condition_variable fresh;
    std::atomic<bool> bad{false};
    std::exception_ptr cause;
    Source body,glove[2];
    std::array<Ns,2> hand_packets{};
    Vio vio;
    Projection pose;
    std::array<Sample,256> recent{};
    Sample hand{},latest{};
    Ns previous=0,skips=0,duplicates=0,same_tick_updates=0,advanced_at=0;
    Ns max_body_source_gap=0,max_body_arrival_gap=0;
    Ns body_source_gaps=0;
    std::atomic<Ns> body_gaps{0};
    std::vector<std::array<Ns,9>> ingress;
    std::jthread reader;
    explicit Feedback(int fd) {
        ingress.reserve(24576);
        reader=std::jthread([this,fd](std::stop_token stop){
            try{
                pollfd p{fd,POLLIN,0};
                std::string lines;
                char buf[4096];
                while(!stop.stop_requested()){
                    int result=poll(&p,1,20);
                    if(result<0 && errno==EINTR)continue;
                    check(result>=0,"vio_poll");
                    if(!result)continue;
                    ssize_t n=read(fd,buf,sizeof(buf));
                    check(n>0,"vio_closed");
                    lines.append(buf,n);
                    while(true){
                        auto end=lines.find('\n');
                        if(end==std::string::npos)break;
                        const auto line=lines.substr(0,end);
                        lines.erase(0,end+1);
                        if(line.starts_with("V1 ")){
                            std::lock_guard l(mu);
                            vio.push(line,now());
                        }else if(line.starts_with("E1 ")){
                            // Only fixed reason codes go into the native JSON.
                            if(line.find("发布者为 0")!=std::string::npos)
                                throw std::runtime_error("vio_no_publisher");
                            if(line.find("没有收到首帧")!=std::string::npos)
                                throw std::runtime_error("vio_no_first_frame");
                            if(line.find("收帧中断")!=std::string::npos)
                                throw std::runtime_error("vio_stream_interrupted");
                            throw std::runtime_error("vio_reader_error");
                        }
                    }
                    check(lines.size()<1024,"vio_line");
                }
            }catch(...){fault();}
        });
    }
    void fault(){
        std::lock_guard l(mu);
        if(!bad)cause=std::current_exception();
        bad=true;
        fresh.notify_one();
    }
    void add(int i,const HandState& msg,const dds::sub::SampleInfo& info){
        std::lock_guard l(mu);
        const auto t=now();
        const auto stamp=glove[i].update(info,t);
        check(stamp>hand.hand[i] && msg.states().size()==6,"Revo2_layout_or_clock");
        hand.hand[i]=stamp;
        for(size_t j=0;j<6;j++){
            const auto& s=msg.states()[j];
            check(!s.lost() && s.q()>=0 && s.q()<=1 && std::isfinite(s.dq()) &&
                    std::isfinite(s.tau_est()),"Revo2_feedback");
            hand.fingers[6*i+j]=s.q();hand.rates[6*i+j]=s.dq();hand.current[6*i+j]=s.tau_est();
        }
        hand.hand_seq[i]=++hand_packets[i];
        hand.hand_rx[i]=t;
    }
    void add(int,const State& msg,const dds::sub::SampleInfo& info){
        std::lock_guard l(mu);
        body_cpu.store(sched_getcpu(),std::memory_order_relaxed);
        Sample s=hand;
        s.arrival=now();s.mapped=body.update(info,s.arrival);s.stamp=body.stamp;
        s.mode=msg.mode_machine();s.tick=msg.tick();
        check(checksum(msg)==msg.crc() && msg.mode_pr()==0,"body_crc_or_mode");
        auto& imu=msg.imu_state();
        const auto& q=imu.quaternion();
        double norm=std::sqrt(squared(q));
        check(std::abs(norm-1)<1e-4 && finite(imu.gyroscope()) && finite(imu.accelerometer()),"bad_IMU");
        for(int j=0;j<4;j++)s.imu[j]=q[j]/norm;
        std::copy_n(imu.gyroscope().begin(),3,s.imu.begin()+4);
        for(int j=0;j<29;j++){
            auto& a=msg.motor_state()[j];
            check(a.motorstate()==0 && std::isfinite(a.q())&&std::isfinite(a.dq())&&
                    std::isfinite(a.tau_est()),"bad_joint_state");
            s.q[j]=a.q();s.dq[j]=a.dq();s.tau[j]=a.tau_est();
        }
        // Source::update has already required a strictly newer DDS stamp
        // from the same writer. A millisecond tick can span two samples.
        // Validate every packet, including repeats, before deduplication.
        if(previous){
            const auto& old=latest;
            check(s.mode==old.mode,"mode_changed");
            const auto delta=uint32_t(s.tick-old.tick);
            check(delta<0x80000000U,"tick_regression");
            if(!delta){
                check(s.stamp-advanced_at<hardware_age,"body_tick_stalled");
                if(s.q==old.q && s.dq==old.dq && s.tau==old.tau && s.imu==old.imu){
                    ++duplicates;
                    if(ingress.size()<ingress.capacity())ingress.push_back({0,s.tick,s.stamp,s.mapped,s.arrival,
                        now(),s.hand[0],s.hand[1],vio.last.mapped});
                    return; // No age refresh for a repeated measurement.
                }
                ++same_tick_updates;
            }else{
                advanced_at=s.stamp;
                skips+=delta-1;
            }
            const Ns ds=s.stamp-old.stamp,dr=s.arrival-old.arrival;
            max_body_source_gap=std::max(max_body_source_gap,ds);
            max_body_arrival_gap=std::max(max_body_arrival_gap,dr);
            if(ds>=hardware_age)++body_source_gaps;
            if(ds>=hardware_age || dr>=hardware_age)++body_gaps;
        }else advanced_at=s.stamp;
        s.gap_epoch=body_gaps.load();
        s.source_gap_epoch=body_source_gaps;
        s.seq=++previous;
        const auto& p=vio.last;
        if(vio.pairable(s.arrival)){
            if(!pose.aligned){
                for(Ns j=previous-1;j>0 && previous-j<Ns(recent.size());--j){
                    const auto& a=recent[j%recent.size()];
                    if(a.seq==j && a.mapped<=p.mapped && a.arrival<=p.received && p.mapped-a.mapped<=slot){
                        pose.anchor(a,p);vio.anchored(a.seq);break;
                    }
                }
            }
            if(pose.aligned)pose.place(s,p);
        }
        s.ready=now();
        recent[s.seq%recent.size()]=s;
        latest=s;
        announced.store(s.seq,std::memory_order_release);
        if(ingress.size()<ingress.capacity())ingress.push_back({s.seq,s.tick,s.stamp,s.mapped,s.arrival,s.ready,
            s.hand[0],s.hand[1],s.pose});
        fresh.notify_one();
    }
    Sample paced(Ns seq,Ns until){
        // Don't hold the DDS callback mutex or repeatedly acquire it while
        // waiting. No old sample is given a new timestamp.
        while(announced.load(std::memory_order_acquire)<=seq && !bad && now()<until)pause_poll();
        return get();
    }
    Sample after(Ns seq,Ns until){
        std::unique_lock lock(mu);
        if(latest.seq<=seq && !bad)
            fresh.wait_until(lock,std::chrono::steady_clock::time_point(std::chrono::nanoseconds(until)),
                [&]{return bad||latest.seq>seq;});
        if(bad)std::rethrow_exception(cause);
        return latest;
    }
    std::pair<Sample,Ns> exposure(const std::array<Ns,4>& stamp,Ns earliest,Ns t){
        std::lock_guard l(mu);
        if(bad)std::rethrow_exception(cause);
        const auto [rgb,depth,wall,mono]=stamp;
        check(vio.commissioned && std::min(rgb,depth)>0 && std::max(rgb,depth)<=wall &&
            mono>0 && std::abs(rgb-depth)<=5*ms && wall-std::min(rgb,depth)<250*ms &&
            std::abs((wall-mono)-vio.epoch)<5*ms,"RGBD_clock_unpaired");
        const Ns reference=std::min(rgb,depth)-(wall-mono)+vio.best;
        check(reference>=earliest && t>=reference && t-reference<250*ms,"RGBD_stale_or_future");
        // Use the most recent source time preceding the earlier exposure.
        // No interpolation, no sample from the future, no fallback to latest.
        for(Ns j=previous;j>0 && previous-j<Ns(recent.size());--j){
            const auto& s=recent[j%recent.size()];
            if(s.seq!=j || s.mapped>reference)continue;
            check(s.aligned && s.mapped>=earliest && s.mapped>0 &&
                reference-s.mapped<slot && s.pose>0 && s.pose<=reference &&
                reference-s.pose<pose_limit && std::max(s.hand[0],s.hand[1])<=reference &&
                reference-std::min(s.hand[0],s.hand[1])<hand_limit &&
                s.ready>=s.arrival && s.ready<=t,"RGBD_no_synchronous_feedback");
            return {s,reference};
        }
        throw std::runtime_error("RGBD_no_paired_body");
    }
    Sample get(){
        std::lock_guard l(mu);
        if(bad)std::rethrow_exception(cause);
        return latest;
    }
};
template<class Msg> struct Listener:dds::sub::NoOpDataReaderListener<Msg>{
    int side;
    Feedback& bus;
    Listener(int s,Feedback& f):side(s),bus(f){}
    void on_data_available(dds::sub::DataReader<Msg>& reader) override {
        try{
            auto batch=reader.take();
            for(auto& msg:batch)if(msg.info().valid())bus.add(side,msg.data(),msg.info());
        }catch(...){bus.fault();}
    }
};
template<class Msg> struct Watch {
    dds::topic::Topic<Msg> topic;
    dds::sub::DataReader<Msg> reader;
    std::optional<Stamp> own;
    int registered=0;
    explicit Watch(dds::domain::DomainParticipant& dp,dds::sub::Subscriber& sub,const char* name):
        topic(dp,name),reader(sub,topic,sub.default_datareader_qos()<<Reliability::BestEffort()<<History::KeepLast(64)){}
    bool clean(bool bound){
        bool result=true;
        auto batch=reader.take();
        for(auto& m:batch)if(m.info().valid() && (!own||m.info().publication_handle()!=*own))result=false;
        auto status=reader.subscription_matched_status();
        int n=status.current_count()-(own?1:0);
        if(!bound)registered=n;
        return result && n<=1 && n==registered && status.current_count()==status.total_count() &&
            !reader.sample_lost_status().total_count() && !reader.sample_rejected_status().total_count() &&
            !reader.requested_incompatible_qos_status().total_count();
    }
};
struct Bus {
    Feedback rx;
    Listener<State> b;
    Listener<HandState> l,r;
    dds::domain::DomainParticipant dp;
    dds::sub::Subscriber sub;
    dds::topic::Topic<HandState> lt,rt;
    dds::topic::Topic<State> bt;
    dds::sub::DataReader<HandState> left,right;
    dds::sub::DataReader<State> low;
    Watch<Low> body,arm;
    Watch<Hand> gl,gr;
    bool exclusive=true,latched=false;
    explicit Bus(int fd):rx(fd),b(-1,rx),l(0,rx),r(1,rx),
      dp(0,dds::domain::DomainParticipant::default_participant_qos(),nullptr,
        dds::core::status::StatusMask::none(),xml),
      sub(dp),lt(dp,"rt/brainco/left/state"),rt(dp,"rt/brainco/right/state"),bt(dp,"rt/lowstate"),
      left(sub,lt,qos(),&l,dds::core::status::StatusMask::data_available()),
      right(sub,rt,qos(),&r,dds::core::status::StatusMask::data_available()),
      low(sub,bt,qos(),&b,dds::core::status::StatusMask::data_available()),
      body(dp,sub,"rt/lowcmd"),arm(dp,sub,"rt/arm_sdk"),
      gl(dp,sub,"rt/brainco/left/cmd"),gr(dp,sub,"rt/brainco/right/cmd"){}
    dds::sub::qos::DataReaderQos qos(){
        auto q=sub.default_datareader_qos();
        return q<<Reliability::BestEffort()<<History::KeepLast(64)<<Durability::Volatile();
    }
    ~Bus(){
        for(auto* p:{&left,&right})p->listener(nullptr,dds::core::status::StatusMask::none());
        low.listener(nullptr,dds::core::status::StatusMask::none());
    }
    void ownership(){
        exclusive=false;
        check(body.clean(latched)&&arm.clean(latched)&&gl.clean(latched)&&gr.clean(latched),
              "foreign_writer_or_incomplete_command_coverage");
        exclusive=true;
    }
    void links(){
        auto single=[](auto& r){
            auto status=r.subscription_matched_status();
            return status.current_count()==1 && status.total_count()==1 &&
                !r.sample_rejected_status().total_count() && !r.requested_incompatible_qos_status().total_count();
        };
        check(single(low)&&single(left)&&single(right),"feedback_source_changed");
    }
};
} // namespace field

namespace field {
#include "gains.hpp"
constexpr Ns warmup_timeout=250*ms;
struct Position{Row q{},kp{},kd{};};
struct Checks{
    Projection k;
    Row low{},high{};
    double peak_step=0,peak_effort=0,peak_tilt=0,peak_drift=0;
    std::array<Vec,2> feet{};
    bool anchored=false;
    Checks(){
        for(int i=0;i<29;i++){
            int j=k.m->actuator_trnid[2*i];
            const auto* name=mj_id2name(k.m,mjOBJ_JOINT,j);
            check(name && std::string_view(name)==axis_name[i],"wrong_axis_name");
            low[i]=k.m->jnt_range[2*j];high[i]=k.m->jnt_range[2*j+1];
        }
    }
    void observe(const Sample& f,bool entry,bool fixed=false){
        k.fk(f,f.q);
        for(int b:{k.pelvis,k.torso}){
            double angle=std::acos(std::clamp(k.d->xmat[b*9+8],-1.,1.));
            peak_tilt=std::max(angle,peak_tilt);
        }
        for(int j=0;j<29;j++){
            check(std::isfinite(f.q[j]) && std::isfinite(f.dq[j]) &&
                  std::abs(f.tau[j])<=Effort[j],"real_effort_or_state");
            if(entry)check(std::abs(f.dq[j])<=.2,"moving_at_handoff");
        }
        if(entry)check(std::hypot(f.imu[4],f.imu[5],f.imu[6])<.4 &&
            std::hypot(f.velocity[0],f.velocity[1])<.15,"moving_root");
        if(!fixed)return;
        for(int s:{0,1}){
            Vec world{};
            for(int j=0;j<3;++j)world[j]=f.root[j]+k.d->xpos[(mj_name2id(k.m,mjOBJ_BODY,s?"right_ankle_roll_link":"left_ankle_roll_link"))*3+j];
            if(!anchored)feet[s]=world;
            double delta=mju_dist3(world.data(),feet[s].data());
            peak_drift=std::max(peak_drift,delta);
            check(delta<.035,"stationary_foot_drift");
        }
        anchored=true;
    }
    void effort(const Position& p,const Sample& f){
        for(int j=0;j<29;j++){
            double r=std::abs(float(p.kp[j])*(float(p.q[j])-f.q[j])-float(p.kd[j])*f.dq[j]);
            check(r<=Effort[j],"measured_effort_guard");
            peak_effort=std::max(peak_effort,r/Effort[j]);
        }
    }
};
inline Low encode(const Position& p,int mode,bool damping=false){
    check(mode>=0 && mode<=255,"wrong_lowcmd_mode");
    Low message{};
    message.mode_machine(uint8_t(mode));message.mode_pr(0);
    for(size_t j=0;j<message.motor_cmd().size();++j){
        auto& x=message.motor_cmd()[j];
        x.mode(j<29?1:0);x.q(0);x.dq(0);x.tau(0);x.kp(0);x.kd(0);
        if(j>=29)continue;
        if(damping)x.kd(8.f);
        else{x.q(p.q[j]);x.kp(p.kp[j]);x.kd(p.kd[j]);}
    }
    message.crc(checksum(message));return message;
}

}
