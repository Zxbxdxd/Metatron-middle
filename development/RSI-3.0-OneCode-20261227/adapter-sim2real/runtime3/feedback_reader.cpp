// Passive preflight daemon child. Reuse the pinned CRC, exact layout, timestamp
// and publication-handle checks. No command type, writer or control RPC.
#define main original_standalone_reader
#include "../stationary/states.cpp"
#undef main
#include <poll.h>
#include <unistd.h>
#include <sys/prctl.h>
#include <signal.h>

int main(int argc,char** argv) try {
    if(argc==2 && std::string(argv[1])=="--check")
        return original_standalone_reader(argc,argv);
    if(argc!=2 || std::string(argv[1])!="--passive" || getppid()<=1 ||
       prctl(PR_SET_PDEATHSIG,SIGTERM))return 2;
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
    // The deployed hand bridge stops streaming with two simultaneous
    // local readers. Create both readers only for the foreground window.
    std::optional<dds::sub::DataReader<Hand>> l,r;
    dds::sub::DataReader<Body> b(sub,bt,qos);
    std::ios::sync_with_stdio(false);
    std::cout<<std::setprecision(9)<<"READY\n"<<std::flush;
    // Bounded snapshot. No state from an earlier session crosses W.
    std::vector<Row> rows;
    rows.reserve(30000);
    Source body,left,right;
    int64_t start=0;
    pollfd input{STDIN_FILENO,POLLIN,0};
    while(std::cout.good()){
        int rc=poll(&input,1,start?0:5);
        if(rc<0 && errno==EINTR)continue;
        if(rc<0)return 3;
        if(rc){
            char key=0;
            if(::read(STDIN_FILENO,&key,1)!=1)return 0;
            if(key=='W' && !start){
                l.emplace(sub,lt,qos);r.emplace(sub,rt,qos);
                b.take();
                body={};left={};right={};rows.clear();
                start=now_ns();
                std::cout<<"BEGIN "<<start<<'\n'<<std::flush;
            }else if(key=='F' && start){
                const auto end=now_ns();
                const auto first=std::max<int64_t>(start,end-6350000000LL);
                l->close();r->close();l.reset();r.reset();
                bool seen_b=false,seen_l=false,seen_r=false;
                for(const auto& v:rows)if(v.arrived>=first){
                    seen_b|=v.lane=='B';seen_l|=v.lane=='L';seen_r|=v.lane=='R';
                }
                const int result=seen_b && seen_l && seen_r?0:1;
                std::cout<<"END "<<first<<' '<<end<<' '<<result<<'\n';
                for(const auto& v:rows)if(v.arrived>=first)v.print();
                std::cout<<"DONE\n"<<std::flush;
                rows.clear();start=0;
            }else return 4;
        }
        if(start){
            if(now_ns()-start>24000000000LL)return 6;
            body.poll('B',b,rows);left.poll('L',*l,rows);right.poll('R',*r,rows);
            std::this_thread::sleep_for(60us);
        }else{
            // The participants stay discovered. Idle samples never enter the evidence stream.
            b.take();
        }
    }
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}

