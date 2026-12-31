// RSI 3.0. Query MotionSwitcher and monitor built-in DDS discovery, never open a motor topic.
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <dds/dds.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>

using namespace std::chrono_literals;
static constexpr std::array<const char*,6> labels = {
    "rt/lowstate","rt/brainco/left/state","rt/brainco/right/state",
    "rt/lowcmd","rt/brainco/left/cmd","rt/brainco/right/cmd"};
using Id = dds_instance_handle_t;
struct Endpoints {
    std::map<Id, std::string> active;
    std::map<std::string, std::set<Id>> seen;
    void take(dds_entity_t reader) {
        void* buf[128]{};
        dds_sample_info_t info[128]{};
        int n=dds_take(reader,buf,info,128,128);
        if(n<0) throw std::runtime_error("discovery read");
        for(int i=0;i<n;++i){
            auto key=info[i].instance_handle;
            if(!info[i].valid_data || info[i].instance_state!=DDS_IST_ALIVE) {
                active.erase(key);
                continue;
            }
            auto p=static_cast<dds_builtintopic_endpoint_t*>(buf[i]);
            if(!p || !p->topic_name) continue;
            for(auto name:labels) if(std::string_view(name)==p->topic_name){
                active[key]=name;
                seen[name].insert(key);
            }
        }
        if(n>0 && dds_return_loan(reader,buf,n)<0) throw std::runtime_error("discovery loan");
    }
    int count(const std::string& name) const {
        int n=0;
        for(auto& [k,v]:active) if(v==name) ++n;
        return n;
    }
};

static int topics(){
    const char* cfg=R"xml(<CycloneDDS><Domain Id="any"><General><Interfaces>
      <NetworkInterface name="enp130s0"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex>
      <Peers><Peer Address="192.168.123.164:7400"/></Peers></Discovery></Domain></CycloneDDS>)xml";
    auto domain=dds_create_domain(0,cfg);
    if(domain<0) return 6;
    auto dp=dds_create_participant(0,nullptr,nullptr);
    if(dp<0) return 6;
    auto a=dds_create_reader(dp,DDS_BUILTIN_TOPIC_DCPSPUBLICATION,nullptr,nullptr);
    auto b=dds_create_reader(dp,DDS_BUILTIN_TOPIC_DCPSSUBSCRIPTION,nullptr,nullptr);
    if(a<0 || b<0) return 6;
    Endpoints pub,sub;
    auto until=std::chrono::steady_clock::now()+5s;
    while(std::chrono::steady_clock::now()<until){
        pub.take(a); sub.take(b);
        std::this_thread::sleep_for(10ms);
    }
    pub.take(a); sub.take(b);
    for(auto name:labels)
        std::cout<<name<<' '<<pub.count(name)<<' '<<sub.count(name)<<' '
                 <<pub.seen[name].size()<<' '<<sub.seen[name].size()<<'\n';
    if(dds_delete(domain)<0) return 7;
    return 0;
}

int main(int argc,char** argv) try {
    if(argc==2 && std::string(argv[1])=="--check") {
        Endpoints e; e.active[42]=labels[0];
        return (e.count(labels[0])==1 && !e.count(labels[1])) ? 0 : 1;
    }
    if(argc!=3) return 2;
    int fd=std::stoi(argv[2]);
    struct stat st{}, ref{};
    if(fd<3 || fstat(fd,&st) || lstat(OPERATOR_LOCK,&ref) || !S_ISREG(st.st_mode)
       || !S_ISREG(ref.st_mode) || st.st_dev!=ref.st_dev || st.st_ino!=ref.st_ino
       || flock(fd,LOCK_EX|LOCK_NB)) return 4;
    if(std::string(argv[1])=="--topics") return topics();
    if(std::string(argv[1])!="--query") return 2;
    unitree::robot::ChannelFactory::Instance()->Init(0,"enp130s0");
    unitree::robot::b2::MotionSwitcherClient client;
    client.SetTimeout(4.f); client.Init();
    std::string form,mode;
    int rc=client.CheckMode(form,mode);
    // Empty is meaningful only when the RPC itself succeeded.
    std::cout<<"CHECK "<<rc<<" "<<(rc ? "unknown" : mode.empty() ? "idle" : "occupied")<<std::endl;
    std::_Exit(rc==0 ? 0 : 5);
} catch(const std::exception& e){
    std::cerr<<"inspection failed: "<<e.what()<<std::endl;
    std::_Exit(1);
}
