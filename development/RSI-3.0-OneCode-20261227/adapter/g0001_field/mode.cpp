// Query only. Do not change the MotionSwitcher state.
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <sys/file.h>
#include <sys/stat.h>
#include <iostream>
static bool safe(const std::string &name){
    return name.size()<=56 && name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-.")==std::string::npos;
}
int main(int argc,char** argv) try{
    if(argc==2 && std::string(argv[1])=="--check")return safe("stand") && !safe("invalid mode")?0:1;
    if(argc!=3 || std::string(argv[1])!="--name-only") return 2;
    int fd=std::stoi(argv[2]);
    struct stat st{},ref{};
    if(fd<3 || fstat(fd,&st) || lstat(OPERATOR_LOCK,&ref) || !S_ISREG(ref.st_mode)
            || !S_ISREG(st.st_mode) || st.st_dev!=ref.st_dev || st.st_ino!=ref.st_ino
            || flock(fd,LOCK_EX|LOCK_NB)) return 4;
    unitree::robot::ChannelFactory::Instance()->Init(0,"enp130s0");
    unitree::robot::b2::MotionSwitcherClient client;
    client.SetTimeout(4.f); client.Init();
    std::string form,mode;
    auto rc=client.CheckMode(form,mode);
    if(rc || !safe(mode) || !safe(form)) std::_Exit(5);
    std::cout<<"mode="<<mode<<" form="<<form<<std::endl;
    std::_Exit(0);
} catch(...) {std::_Exit(10);}
