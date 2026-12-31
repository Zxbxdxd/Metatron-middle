// TensorRT binding of the existing robot37 FP32 engine. No DDS or controller logic.
#include "protomotions/deployment/metatron_v1_engine.hpp"
#include <algorithm>
#include <cstdio>
#include <stdexcept>
#include <cstring>
#include <memory>

namespace mt = protomotions::deployment::metatron_v1;
namespace {
using namespace mt;
struct Model {
    Inputs in;
    Engine engine;
    explicit Model(const char* path):engine(path,true) {
        if(!engine.cuda_graph_enabled())throw std::runtime_error("CUDA graph required");
        engine.warmup(8);
    }
};
thread_local char error[512];
constexpr size_t slot(size_t i){return i==0?30:(i<29?i+1:i+2);}
constexpr InputSpec spec(size_t i){
    if(i==0)return {"current_action",{1,29},2,false};
    return kInputs[slot(i)];
}
}
extern "C" {
const char* mt_error(){return error;}
const char* mt_input(int i,int* shape,int* is_bool){
    if(i<0 || i>=37)return nullptr;
    const auto s=spec(i);
    std::copy(s.dimensions.begin(),s.dimensions.end(),shape);
    *is_bool=s.is_bool;
    return s.name;
}
void* mt_load(const char* path) try {
    return new Model(path);
} catch(const std::exception& e){std::snprintf(error,sizeof(error),"%s",e.what());return nullptr;}
void mt_close(void* ptr){delete static_cast<Model*>(ptr);}
int mt_run(void* ptr,const void** data,const size_t* sizes,float* result) try{
    auto& m=*static_cast<Model*>(ptr);
    for(size_t i=0;i<37;++i){
        auto s=spec(i);
        if(!data[i]||sizes[i]!=s.count()*(s.is_bool?1:4))
            throw std::runtime_error("robot37 tensor size");
        auto fill=[&](auto& v){
            if(v.size()!=(i==0?9*29:s.count()))throw std::runtime_error("robot37 engine ABI");
            std::memcpy(v.data(),data[i],sizes[i]);
        };
        if(s.is_bool)fill(m.in.booleans(slot(i)));
        else fill(m.in.floats(slot(i)));
    }
    const auto out=m.engine.run(m.in);
    for(auto* v:{&out.action,&out.stiffness,&out.damping,&out.raw_action}){
        std::copy(v->begin(),v->end(),result);result+=29;
    }
    return 0;
} catch(const std::exception& e){std::snprintf(error,sizeof(error),"%s",e.what());return -1;}
}

#include <csignal>
#include <unistd.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <vector>
#include <iostream>
static void check(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}
int main(int argc,char**argv) try {
    std::string meta;
    size_t all=0;
    size_t sizes[37];
    for(size_t i=0;i<37;++i){
        auto s=spec(i);
        meta+=s.name;meta+=s.is_bool?" b":" f";
        for(int j=0;j<s.rank;j++)meta+=" "+std::to_string(s.dimensions[j]);
        meta+='\n';sizes[i]=s.count()*(s.is_bool?1:4);all+=sizes[i];
    }
    if(argc==2 && std::string(argv[1])=="--layout"){std::cout<<meta;return 0;}
    check(argc==4 && std::string(argv[1])=="--private","private session required");
    int fd=std::stoi(argv[2]),lock=std::stoi(argv[3]),kind=0;
    socklen_t n=sizeof(kind);
    check(!getsockopt(fd,SOL_SOCKET,SO_TYPE,&kind,&n) && kind==SOCK_SEQPACKET,"private socket");
    struct stat a{},b{};
    check(!stat(GPU_LOCK,&a)&&!fstat(lock,&b)&&a.st_dev==b.st_dev&&a.st_ino==b.st_ino&&
          !flock(lock,LOCK_EX|LOCK_NB),"local accelerator unavailable");
    check(getenv("CUDA_VISIBLE_DEVICES")&&std::string(getenv("CUDA_VISIBLE_DEVICES"))==GPU_ID,
          "wrong local controller GPU");
    check(!prctl(PR_SET_PDEATHSIG,SIGTERM)&&getppid()!=1,"orphan process");
    Model engine(PLAN);
    std::vector<char> packed(all);
    const void* src[37];
    for(size_t i=0,k=0;i<37;k+=sizes[i++])src[i]=packed.data()+k;
    check(send(fd,meta.data(),meta.size(),MSG_NOSIGNAL)==(ssize_t)meta.size(),"engine ready");
    for(;;){
        const auto bytes=recv(fd,packed.data(),all,MSG_TRUNC);
        if(!bytes)break;
        check(bytes==(ssize_t)all,"partial 37-input frame");
        float reply[4*29];
        check(!mt_run(&engine,src,sizes,reply),error);
        check(send(fd,reply,sizeof(reply),MSG_NOSIGNAL)==sizeof(reply),"engine lost peer");
    }
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
