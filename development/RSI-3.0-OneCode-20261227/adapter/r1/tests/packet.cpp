// Private local IPC test of the actual C++ receiver. No DDS or GPU linkage.
#include <protomotions/deployment/metatron_v1_contract.hpp>
#include "axes.hpp"
#include <sys/socket.h>
#include <poll.h>
#include <unistd.h>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <array>
#include <chrono>
#include <fstream>
#include <algorithm>
namespace mt=protomotions::deployment::metatron_v1;
using Ns=int64_t;
using Hands=std::array<double,12>;
struct Sample{
    Ns seq,tick,mode,arrival,stamp,mapped,ready,left,right,pose,vio_rx,flags;
    std::array<double,29> q,dq,tau;
    std::array<double,7> imu;
    std::array<double,3> root,v;
    Hands fingers,rates,current;
};
constexpr size_t frame_bytes=sizeof(Sample);
inline void check(bool x,const char* why){if(!x)throw std::runtime_error(why);}
template<class T>bool finite(const T& x){return std::all_of(x.begin(),x.end(),[](auto v){return std::isfinite(v);});}
#include "reference.hpp"
int main(int argc,char** argv)try{
    check(argc==3,"test_args");
    Reference r;r.connect(std::stoi(argv[1]));
    Sample s{};
    std::ifstream f(argv[2],std::ios::binary);
    f.read(reinterpret_cast<char*>(&s),sizeof s);
    check(bool(f),"fixture");
    mt::Inputs in;
    mt::SensorReading state{};
    for(int j=0;j<29;++j)state.dof_pos[j]=float(s.q[j]);
    Ns count=0;
    for(;;){
        Header cmd{};
        if(!std::cin.read(reinterpret_cast<char*>(&cmd),sizeof cmd))break;
        r.kind=cmd[0];r.nonce=cmd[1];r.index=cmd[2];s.seq++;
        in.prepare(state);
        r.apply(in,count,s);
        if(!count){
            for(int j=0;j<29;++j)check(in.floats(30)[j]==r.seed[j] && in.floats(28)[j]==r.seed[j],"initial_action");
        }
        if(cmd[3]){r.commit(s.seq);++count;}else r.drop();
        Header answer{s.seq,count,r.draft.header[4],r.draft.header[5],r.used_cache,r.ack};
        std::cout.write(reinterpret_cast<char*>(&answer),sizeof answer);
        std::cout.write(reinterpret_cast<char*>(r.draft.bytes.data()),r.draft.bytes.size());
        std::cout.flush();
    }
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 3;}
