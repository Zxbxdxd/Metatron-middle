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

struct Source {
    std::optional<dds::core::InstanceHandle> publisher;
    template<class M>
    void poll(char lane,dds::sub::DataReader<M>& reader,std::vector<Row>& rows) {
        auto samples=reader.take();
        const auto t=now_ns(); // one dequeue time for the entire batch
        for (const auto& s:samples) if (s.info().valid()) {
            if (rows.size()>=30000) throw std::runtime_error("receipt capacity");
            const auto& info=s.info();
            if (!publisher) publisher=info.publication_handle();
            const auto ts=info.timestamp();
            if (ts.sec()<=0 || ts.sec()>=INT64_MAX/1000000000) throw std::runtime_error("source clock");
            Row v{lane,t,ts.sec()*1000000000LL+ts.nanosec(),*publisher!=info.publication_handle()};
            v.take(s.data());
            rows.push_back(v);
        }
    }
};

static void capture(std::vector<Row>& rows) {
    const std::string cfg=R"xml(<CycloneDDS><Domain Id="any"><General><Interfaces>
      <NetworkInterface name="enp130s0"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex>
      <Peers><Peer Address="192.168.123.164:7400"/></Peers></Discovery></Domain></CycloneDDS>)xml";
    dds::domain::DomainParticipant dp(0,dds::domain::DomainParticipant::default_participant_qos(),
        nullptr,dds::core::status::StatusMask::none(),cfg);
    dds::sub::Subscriber sub(dp);
    auto qos=sub.default_datareader_qos();
    qos<<Reliability::BestEffort()<<History::KeepLast(64);
    dds::topic::Topic<Hand> lt(dp,"rt/brainco/left/state"),rt(dp,"rt/brainco/right/state");
    dds::topic::Topic<Body> bt(dp,"rt/lowstate");
    dds::sub::DataReader<Hand> l(sub,lt,qos),r(sub,rt,qos);
    dds::sub::DataReader<Body> b(sub,bt,qos);
    Source body,left,right;
    auto limit=now_ns()+5000000000LL;
    bool ready=false;
    while (now_ns()<limit) {
        body.poll('B',b,rows); left.poll('L',l,rows); right.poll('R',r,rows);
        if (!ready && body.publisher && left.publisher && right.publisher) {
            ready=true;
            limit=now_ns()+6100000000LL;
        }
        std::this_thread::sleep_for(60us);
    }
    if (!ready) throw std::runtime_error("incomplete stream discovery");
}

int main(int argc,char** argv) try {
    Body sample{};
    sample.crc(checksum(sample));
    if (sample.crc()!=checksum(sample)) return 5;
    sample.tick(1024);
    if (sample.crc()==checksum(sample)) return 5;
    if (argc==2 && std::string(argv[1])=="--check") {
        std::cout<<"CRC self-test OK. DDS not opened.\n";
        return 0;
    }
    if (argc!=3 || std::string(argv[1])!="--states-only") return 2;
    const int fd=std::stoi(argv[2]);
    struct stat st{},ref{};
    if (fd<3 || fstat(fd,&st) || stat(OPERATOR_LOCK,&ref) || !S_ISREG(st.st_mode)
            || st.st_ino!=ref.st_ino || st.st_dev!=ref.st_dev || flock(fd,LOCK_EX|LOCK_NB)) return 4;
    std::vector<Row> rows;
    rows.reserve(30000);
    int rc=0;
    try {capture(rows);}
    catch (const std::exception& e) {std::cerr<<e.what()<<'\n';rc=1;}
    std::cout<<std::setprecision(9);
    for (const auto& v:rows) v.print();
    std::cout.flush();
    return std::cout.good()?rc:1;
} catch (const std::exception& e) {std::cerr<<e.what()<<'\n'; return 1;}
