// Offline test process. The same S0, safety and task packet paths as the
// owner, with a private pipe to an in-memory MuJoCo plant. No DDS or robot IO.
#define NO_TX 1
#define RSI3_INIT 1
#include "idle.hpp"
namespace station {
#include "fixed_support.hpp"
}
using namespace station;
static void named_pipe(int fd){
    struct stat s{};
    check(!fstat(fd,&s)&&S_ISFIFO(s.st_mode),"test_pipe_only");
}
int main(int argc,char**argv)try{
    check(argc==3 && std::string_view(argv[1])=="--local-mujoco","private_local_acceptance");
    named_pipe(0);named_pipe(1);
    check(!prctl(PR_SET_PDEATHSIG,SIGTERM) && getppid()>1,"parent_lost");
    check(std::getenv("CUDA_VISIBLE_DEVICES") && std::string_view(std::getenv("CUDA_VISIBLE_DEVICES"))==GPU_ID,
          "pinned_gpu_required");
    Actor policy;
    policy.view.connect(std::stoi(argv[2]));
    Checks validator;
    TerminalBounds bounds{};
    FixedSupport watch{};
    Ns length=0;
    Hands previous{};
    Ns fingers=0,stage=0;
    std::cout.write("MODEL-37",8);std::cout.flush();
    station::Header request{};
    while(std::cin.read(reinterpret_cast<char*>(request.data()),sizeof request)){
        Sample sample{};
        check(std::cin.read(reinterpret_cast<char*>(&sample),frame_bytes).good(),"truncated_model_sample");
        check(request[0]==sample.seq && request[0]>0 && request[0]<=30000 && request[4]==37 && request[5]>=0,
              "test_case_invalid");
        auto& ref=policy.view;
        ref.kind=request[1];ref.nonce=request[2];ref.index=request[3];
        check(ref.kind==Hold||ref.kind==Spread||ref.kind==Raise||ref.kind==Compact||ref.kind==Walk||
              ref.kind==Grip||ref.kind==Freeze,
              "noncontact_test_only");
        // The simulator supplies a fresh state per request. Host clock is used
        // only to measure the in-process inference, not as a device timestamp.
        bool initial=!policy.primary;
        sample.mapped=now();
        sample.arrival=sample.ready=sample.mapped;
        validator.observe(sample,initial);
        if(initial)policy.start(sample);
        const Ns begin=now();
        auto cmd=policy.propose(sample);
        const Ns returned=now();
        if(ref.draft.header[5]==4){
            if(!ref.index){
                length=request[5];
                watch=FixedSupport{};bounds=TerminalBounds{};
                watch.start(ref.kind,sample.seq,FixedSupport::measured(sample,validator.k));
            }else{
                check(watch.observe(sample.seq,FixedSupport::measured(sample,validator.k)),
                      "offline_fixed_support_guard");
            }
            check(ref.kind==watch.phase && request[5]==length &&
                  bounds.permits(ref.committed.anchor,ref.draft.anchor,ref.kind,ref.index,length),
                  "offline_terminal_guard");
        }
        validator.effort(cmd,sample);
        validator.k.fk(sample,cmd.q);
        station::Header response{sample.seq,returned-begin,policy.commits,policy.clipped,ref.kind,ref.index};
        std::cout.write(reinterpret_cast<const char*>(response.data()),sizeof response);
        std::cout.write(reinterpret_cast<const char*>(&cmd),sizeof cmd);
        std::cout.write(reinterpret_cast<const char*>(&ref.draft.anchor),sizeof ref.draft.anchor);
        if(ref.kind==Grip){
            const auto phase=ref.draft.header[4];
            check(phase>=1 && phase<=5 && phase>=stage && phase-stage<=1 && ref.index==fingers,
                  "simulation_grip_order");
            const auto& on=ref.draft.digits;
            for(size_t j=0;j<on.size();++j){
                check(on[j]>=0 && on[j]<=1 &&
                     std::abs(on[j]-(fingers?previous[j]:sample.fingers[j]))<=(fingers?.051:.08),
                     "simulation_digit_jump");
                if(phase==5)check(on[j]==previous[j],"simulation_release");
            }
            // Simulation only, private stdout pipe to the in-memory plant.
            std::cout.write(reinterpret_cast<const char*>(&phase),sizeof phase);
            std::cout.write(reinterpret_cast<const char*>(&on),sizeof on);
            std::cout.write(reinterpret_cast<const char*>(ref.draft.bytes.data()),ref.draft.bytes.size());
        }
        std::cout.flush();
        std::array<Ns,2> simulated{};
        check(std::cin.read(reinterpret_cast<char*>(simulated.data()),sizeof simulated).good()
              && simulated[0]==sample.seq,"no_simulated_receipt");
        if(simulated[1]==0)policy.discard_unissued(sample.seq);
        else {
            check(simulated[1]==1 && policy.before && policy.primary==sample.seq,"invalid_model_response");
            // Only the private test model records a simulated submission.
            policy.controller.on_command_accepted(policy.pending);
            ref.commit(sample.seq);policy.before.reset();++policy.commits;
            if(ref.committed.header[5]==4)bounds.accepted(ref.committed.anchor,ref.index,length);
            if(ref.kind==Grip){stage=ref.committed.header[4];previous=ref.committed.digits;++fingers;}
        }
    }
    check(!std::cin.gcount() && !policy.before,"torn_test_input");
    std::cerr<<"controller="<<policy.controller.name()<<" simulated_commits="<<policy.commits
             <<" dropped="<<policy.unissued<<" effort_ratio="<<validator.peak_effort
             <<" peak_tilt="<<validator.peak_tilt*180./M_PI<<" network_writes=0\n";
    return 0;
}catch(const std::exception& e){std::cerr<<"test_stopped "<<e.what()<<"\n";return 3;}

