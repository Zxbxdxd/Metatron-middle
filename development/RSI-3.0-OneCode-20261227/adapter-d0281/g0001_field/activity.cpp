// Subscriber only. Inspect sample metadata and totals, never touch a payload or create a writer.
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/go2/MotorCmds_.hpp>
#include <dds/dds.hpp>
#include <sys/file.h>
#include <sys/stat.h>
#include <chrono>
#include <iostream>
#include <thread>
#include <string>
#include <cstdint>
#include <algorithm>
#include <vector>

using Body = unitree_hg::msg::dds_::LowCmd_;
using Hand = unitree_go::msg::dds_::MotorCmds_;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using namespace dds::core::policy;

struct Count {
    uint64_t samples=0;
    // Process-local handles only. Retain neither identifiers nor command fields.
    std::vector<dds::core::InstanceHandle> active;
    int matched=0, last=0, lost=0, incompatible=0, rejected=0;
    int64_t first_match_us=-1;
    void record(bool valid) { if(valid) ++samples; }
    template<class M>
    void poll(dds::sub::DataReader<M>& reader,Clock::time_point start) {
        auto status=reader.subscription_matched_status();
        matched=status.total_count();
        last=status.current_count();
        if(last>0 && first_match_us<0)
            first_match_us=std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-start).count();
        auto batch=reader.take();
        for(const auto& item:batch) if(item.info().valid()) {
            record(true);
            auto handle=item.info().publication_handle();
            if(std::find(active.begin(),active.end(),handle)==active.end()) {
                if(active.size()>=64) throw std::runtime_error("writer overflow");
                active.push_back(handle);
            }
        }
        lost=reader.sample_lost_status().total_count();
        rejected=reader.sample_rejected_status().total_count();
        incompatible=reader.requested_incompatible_qos_status().total_count();
    }
    void show(const char* side) const {
        std::cout<<side<<" "<<samples<<" "<<matched<<" "<<last<<" "<<first_match_us
                 <<" "<<lost<<" "<<rejected<<" "<<incompatible<<" "<<active.size()<<"\n";
    }
};

int main(int argc,char** argv) try {
    if(argc==2 && std::string(argv[1])=="--check"){
        Count c; c.record(false); c.record(true); c.record(true);
        return c.samples==2 ? 0 : 1;
    }
    if(argc!=3 || std::string(argv[1])!="--count-only")return 2;
    int fd=std::stoi(argv[2]);
    struct stat st{},ref{};
    if(fd<3 || fstat(fd,&st) || lstat(OPERATOR_LOCK,&ref) || !S_ISREG(st.st_mode)
       || !S_ISREG(ref.st_mode) || st.st_ino!=ref.st_ino || st.st_dev!=ref.st_dev
       || flock(fd,LOCK_EX|LOCK_NB))return 4;
    const char* cfg=R"xml(<CycloneDDS><Domain Id="any"><General><Interfaces>
      <NetworkInterface name="enp130s0"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex>
      <Peers><Peer Address="192.168.123.164:7400"/></Peers></Discovery></Domain></CycloneDDS>)xml";
    dds::domain::DomainParticipant dp(0,dds::domain::DomainParticipant::default_participant_qos(),
        nullptr,dds::core::status::StatusMask::none(),cfg);
    dds::sub::Subscriber sub(dp);
    auto qos=sub.default_datareader_qos();
    qos<<Reliability::BestEffort()<<History::KeepLast(64)<<Durability::Volatile();
    dds::topic::Topic<Body> b(dp,"rt/lowcmd"),a(dp,"rt/arm_sdk");
    dds::topic::Topic<Hand> l(dp,"rt/brainco/left/cmd"),r(dp,"rt/brainco/right/cmd");
    dds::sub::DataReader<Body> body(sub,b,qos),arm(sub,a,qos);
    dds::sub::DataReader<Hand> left(sub,l,qos),right(sub,r,qos);
    Count B,A,L,R;
    auto start=Clock::now();
    while(Clock::now()<start+5s) {
        B.poll(body,start); A.poll(arm,start); L.poll(left,start); R.poll(right,start);
        std::this_thread::sleep_for(500us);
    }
    B.show("body"); A.show("arm"); L.show("left"); R.show("right");
    std::cout.flush();
    return std::cout.good()?0:1;
} catch(const std::exception&){
    std::cerr<<"command metadata unavailable\n"; return 1;
}
