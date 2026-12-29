// One local, read-only exposure pairing service. There is no operator, policy or motor lane.
#include "axes.hpp"
#include "feedback.hpp"
#include <filesystem>
#include <string>
#include <iomanip>
using namespace field;
namespace fs=std::filesystem;

static void post(int fd,const void* data,size_t length){
    check(send(fd,data,length,MSG_NOSIGNAL)==static_cast<ssize_t>(length),"capture_peer_closed");
}

#include "exposure_pair.hpp"

static void acquire(int fd,int poses,const fs::path& out){
    Bus bus(poses);
    Checks guard;
    const Ns limit=now()+12'000*ms;
    {
        std::lock_guard guard(bus.rx.mu);
        bus.rx.vio.begin_alignment(now());
    }
    Sample start;
    for(;;){
        check(now()<limit,"state_alignment_timeout");
        hardware();
        bus.ownership();
        start=bus.rx.get();
        if(start.good(now()))break;
        std::this_thread::sleep_for(2ms);
    }
    bus.links();
    bus.latched=true;
    guard.observe(start,false);
    start.flags=8;
    const Ns earliest=now();
    post(fd,&start,frame_bytes);
    std::array<Ns,6> stamps;
    // Startup can take seconds. Keep the current measurements, never stamp the
    // last pose anew. Stationarity for a preview is evaluated on the paired
    // sample by the caller. A service startup sample is not a camera exposure.
    for(Ns i=0;;++i){
        check(now()-earliest<20'000*ms,"exposure_timeout");
        bus.ownership();
        if(i%40==0){hardware();bus.links();}
        const auto s=bus.rx.get();
        check(s.mode==start.mode,"state_mode_changed");
        guard.observe(s,false);
        const auto n=recv(fd,&stamps,sizeof(stamps),MSG_TRUNC|MSG_DONTWAIT);
        if(n==sizeof(stamps))break;
        check(n<0 && (errno==EAGAIN || errno==EINTR),"camera_marker_missing");
        std::this_thread::sleep_for(1ms);
    }
    auto [sample,time]=associate(bus.rx,stamps,earliest,out);
    guard.observe(sample,false);
    check(sample.seq>start.seq && sample.mode==start.mode,"bad_exposure_epoch");
    bus.ownership();bus.links();hardware();
    sample.flags=8;
    post(fd,&sample,frame_bytes);
    post(fd,&time,sizeof(time));
    std::ofstream data(out/"exposure.bin",std::ios::binary);
    data.write(reinterpret_cast<const char*>(&sample),frame_bytes);
    data.close();check(bool(data),"save_feedback");
}

int main(int argc,char** argv)try{
    check(argc==6 && std::string(argv[1])=="--pair-once","shutter_only");
    const int peer=std::stoi(argv[2]),lock=std::stoi(argv[3]),vio=std::stoi(argv[4]);
    struct stat real{},passed{};
    check(peer>=3 && vio>=3 && lock>=3 && !fstat(lock,&passed) && !lstat(OPERATOR_LOCK,&real) &&
          S_ISREG(real.st_mode) && passed.st_uid==getuid() && passed.st_dev==real.st_dev &&
          passed.st_ino==real.st_ino && !flock(lock,LOCK_EX|LOCK_NB),"operator_lock_required");
    check(!prctl(PR_SET_PDEATHSIG,SIGTERM) && getppid()!=1,"lost_parent");
    const fs::path dir=fs::canonical(argv[5]);
    check(dir.parent_path()==fs::canonical(STORE) &&
          dir.filename().string().starts_with("chair3-preflight-") &&
          !fs::exists(dir/"exposure.bin") && !fs::exists(dir/"reader.json"),"fresh_directory_required");
    bool ok=false;
    std::string reason="exposure_paired_no_authority";
    try{
        acquire(peer,vio,dir);
        ok=true;
    }catch(const std::exception& ex){
        reason=ex.what();
        for(auto& c:reason)if(c<32 || c=='"' || c=='\\')c='_';
    }
    std::ofstream result(dir/"reader.json");
    result<<"{\"schema\":\"rsi3-shutter/1\",\"reason\":\""<<reason
          <<"\",\"paired\":"<<(ok?"true":"false")<<",\"writer_created\":false}\n";
    result.close();check(bool(result),"receipt_failed");
    return ok?0:3;
}catch(const std::exception& ex){
    std::cerr<<"shutter "<<ex.what()<<std::endl;
    return 3;
}

