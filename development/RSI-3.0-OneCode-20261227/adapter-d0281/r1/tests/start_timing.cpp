// Standalone first-request timing. Private pipes and the CPU prompt process
// only. There is no DDS, driver, approval channel or motor submission.
#define NO_TX 1
#define RSI3_INIT 1
#include "idle.hpp"
using namespace station;
int main(int argc,char** argv)try{
    check(argc==3 && std::string_view(argv[1])=="--local-mujoco","clock_fixture_only");
    for(int f:{0,1}){struct stat st{};check(!fstat(f,&st)&&S_ISFIFO(st.st_mode),"private_pipe");}
    check(getenv("CUDA_VISIBLE_DEVICES")&&std::string_view(getenv("CUDA_VISIBLE_DEVICES"))==GPU_ID,"GPU");
    check(!prctl(PR_SET_PDEATHSIG,SIGTERM) && getppid()>1,"parent");
    Inference worker;
    auto& owner=worker.policy;
    owner.view.connect(std::stoi(argv[2]));
    std::cout.write("MODEL-37",8);std::cout.flush();
    Header h{};Sample s{};
    check(std::cin.read((char*)&h,sizeof h).good()&&h[0]==-37&&h[1]>=0 && h[1]<=30000,"invalid_fixture");
    check(std::cin.read((char*)&s,frame_bytes).good(),"missing_input");
    timer_setup(true);
    Ns sequence=0;
    auto tick=[&]{
        s.seq=++sequence;s.mapped=s.arrival=s.ready=s.pose=s.pose_arrival=s.hand[0]=s.hand[1]=now();
        s.aligned=true;
    };
    const Ns end=now()+ms*h[1];
    Ns count=0,peak=0;
#ifdef CHECK_WARM
    for(Ns next=now();next+25*ms<end;next+=50*ms){
        if(next>now())wait_until(next);
        tick();
        auto wall=worker.prime(s);
        peak=std::max(peak,wall);
        ++count;
        check(!owner.primary&&!owner.before&&!owner.commits&&!owner.view.ack&&!owner.view.pending,
              "warmup_modified_session");
    }
#endif
    if(end>now())wait_until(end);
    tick();
    auto t0=now();
    owner.start(s);
    worker.request(s);
    Position output{};Ns produced=0;
    while(!worker.receive(output,produced)){
        check(now()-t0<250*ms,"clock_probe_timeout");
        std::this_thread::sleep_for(90us);
    }
    Ns wait=now()-t0;
    check(owner.before && !owner.view.ack && !owner.commits && owner.primary==s.seq,"unissued");
    owner.discard_unissued(s.seq);
    worker.stop();
    Header result{wait,produced-t0,count,peak,owner.commits,owner.view.ack};
    std::cout.write((char*)&result,sizeof result);
    std::cout.write((char*)output.q.data(),sizeof output.q);
    return 0;
}catch(const std::exception& exc){std::cerr<<exc.what()<<'\n';return 3;}
