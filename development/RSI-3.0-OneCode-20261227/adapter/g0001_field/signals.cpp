// G1 field commissioning. Read only built-in DDS publication metadata, never payloads.
#include <dds/dds.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <thread>

using namespace std::chrono_literals;
using Endpoints = std::map<dds_instance_handle_t, std::pair<std::string,std::string>>;
static bool relevant(std::string text) {
    std::transform(text.begin(),text.end(),text.begin(),[](unsigned char c){return std::tolower(c);});
    for (auto id:{"lowstate","lowcmd","brainco","metatron","revo2","sole","foot","feet","load_cell","force","pressure",
                  "touch","contact","tactile","wrench","insole","loadcell","support","strain","presssensor","groundreaction","ankle"})
        if (text.find(id)!=text.npos) return true;
    return false;
}
static bool clean(const std::string& s) {
    return !s.empty() && s.size()<225 && s.find_first_not_of(
        "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ_-./:")==s.npos;
}
static bool read_publishers(dds_entity_t reader,Endpoints& active,Endpoints& seen){
    void* buf[128]{};
    dds_sample_info_t info[128]{};
    auto n=dds_take(reader,buf,info,128,128);
    if(n<0) return false;
    for(int i=0;i<n;++i){
        auto key=info[i].instance_handle;
        if(!info[i].valid_data || info[i].instance_state!=DDS_IST_ALIVE) {
            active.erase(key);
            continue;
        }
        auto p=static_cast<dds_builtintopic_endpoint_t*>(buf[i]);
        if(!p || !p->topic_name || !p->type_name) continue;
        std::string name(p->topic_name),type(p->type_name);
        if(clean(name) && clean(type) && relevant(name+" "+type))
            active[key]=seen[key]={name,type};
    }
    return n==0 || dds_return_loan(reader,buf,n)==DDS_RETCODE_OK;
}
int main(int argc,char**argv) try {
    if(argc==2 && std::string(argv[1])=="--check")
        return relevant("rt/foot_force") && relevant("unitree_hg::PressSensorState_")
            && !relevant("rt/unrelated") && !clean("a b") ? 0:1;
    if(argc!=3 || std::string(argv[1])!="--publication-types") return 2;
    int fd=std::stoi(argv[2]);
    struct stat st{},ref{};
    if(fd<3 || fstat(fd,&st) || lstat(OPERATOR_LOCK,&ref) || !S_ISREG(ref.st_mode)
            || !S_ISREG(st.st_mode) || st.st_dev!=ref.st_dev || st.st_ino!=ref.st_ino
            || flock(fd,LOCK_EX|LOCK_NB)) return 4;
    const char* cfg=R"xml(<CycloneDDS><Domain Id="any"><General><Interfaces>
      <NetworkInterface name="enp130s0"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex>
      <Peers><Peer Address="192.168.123.164:7400"/></Peers></Discovery></Domain></CycloneDDS>)xml";
    auto domain=dds_create_domain(0,cfg);
    if(domain<0) return 5;
    auto dp=dds_create_participant(0,nullptr,nullptr);
    if(dp<0) return 6;
    auto reader=dds_create_reader(dp,DDS_BUILTIN_TOPIC_DCPSPUBLICATION,nullptr,nullptr);
    if(reader<0) return 7;
    Endpoints active,seen;
    auto end=std::chrono::steady_clock::now()+5s;
    while(std::chrono::steady_clock::now()<end) {
        if(!read_publishers(reader,active,seen)) return 8;
        std::this_thread::sleep_for(10ms);
    }
    if(!read_publishers(reader,active,seen) || dds_delete(domain)<0) return 9;
    for(auto& [id,pair]:seen) std::cout<<pair.first<<" "<<pair.second<<" "<<active.count(id)<<"\n";
    return 0;
} catch(...) {return 10;}
