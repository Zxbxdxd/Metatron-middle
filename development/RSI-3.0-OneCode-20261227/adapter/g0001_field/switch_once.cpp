// One operator-authorized Unitree MotionSwitcher transaction. No motor topics.
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include <iostream>
#include <chrono>
#include <string>
using Clock = std::chrono::steady_clock;

static bool expected(const std::string& form,const std::string& mode) {
    return form=="0" && mode=="ai";
}
int main(int argc,char**argv) try {
    if(argc==2 && std::string(argv[1])=="--check")
        return expected("0","ai") && !expected("0","") && !expected("1","ai") ? 0:1;
    if(argc!=4 || std::string(argv[1])!="--verified-handoff") return 2;
    const int fd=std::stoi(argv[2]), event=std::stoi(argv[3]);
    struct stat st{},ref{},log{};
    if(fd<3 || event<3 || event==fd || fstat(fd,&st) || lstat(OPERATOR_LOCK,&ref) ||
       !S_ISREG(st.st_mode) || !S_ISREG(ref.st_mode) || st.st_dev!=ref.st_dev || st.st_ino!=ref.st_ino ||
       flock(fd,LOCK_EX|LOCK_NB) || fstat(event,&log) || !S_ISREG(log.st_mode) || log.st_size!=0 ||
       log.st_uid!=geteuid() || log.st_nlink!=1 || (log.st_mode&077)!=0 ||
       flock(event,LOCK_EX|LOCK_NB)) return 4;
    const auto start=Clock::now();
    unitree::robot::ChannelFactory::Instance()->Init(0,"enp130s0");
    unitree::robot::b2::MotionSwitcherClient client;
    client.SetTimeout(4.f);
    client.Init();
    std::string form,mode;
    if(client.CheckMode(form,mode) || !expected(form,mode) ||
       Clock::now()-start>=std::chrono::seconds(5)) std::_Exit(5);
    // Durable, single-use intent even if the RPC times out or the operator interrupts.
    static constexpr char note[]="ai release requested once\n";
    if(write(event,note,sizeof(note)-1)!=sizeof(note)-1 || fsync(event)) std::_Exit(6);
    const int rc=client.ReleaseMode();
    std::cout<<"rpc_result="<<rc<<std::endl;
    std::_Exit(rc==0 ? 0:7);
} catch(...) {std::_Exit(10);}
