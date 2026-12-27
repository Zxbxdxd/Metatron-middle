// Native task and the production reference adapter, with prerecorded FK as the
// only backend. The test executable has no DDS, CUDA, writer or robot SDK.
#include "idle.hpp"
namespace station { namespace fs=std::filesystem;
#include "entry_session.hpp"
}
#include <iostream>
#include <iomanip>
#include <chrono>
using Json=nlohmann::json;
namespace mt=protomotions::deployment::metatron_v1;
namespace pd=protomotions::deployment;
using rsi3::require;

namespace protomotions::deployment::metatron_v1 {
static RecoveryPose frame;
class FkEngine::Impl {};
FkEngine::FkEngine(const std::string&,bool){}
FkEngine::~FkEngine()=default;
RecoveryPose FkEngine::run(const SensorReading&){return frame;}
// CPU doubles only for the worker lifecycle test. No GPU, no command backend.
bool FkEngine::cuda_graph_enabled() const noexcept{return true;}
class Engine::Impl {};
Engine::Engine(const std::string&,bool){}
Engine::~Engine()=default;
bool Engine::cuda_graph_enabled() const noexcept{return true;}
void Engine::warmup(int){}
static int calls=0;
Outputs Engine::run(const Inputs& in){
    ++calls;
    Outputs o{};
    for(int j=0;j<29;++j){
        o.action[j]=in.floats(22)[j];
        o.stiffness[j]=field::Kp[j];
        o.damping[j]=field::Kd[j];
        require(in.floats(30)[j]==0.F,"warm action reached history");
        for(int k=0;k<8;++k)
            require(in.floats(26)[29*k+j]==o.action[j],"warm sensors reached history");
    }
    o.raw_action=ActionMap(ActionScale,ActionOffset).raw_from_applied(o.action);
    return o;
}
}

static mt::RecoveryPose pose(const Json& row) {
    return {row.at("positions").get<std::array<float,99>>(),
            row.at("rotations").get<std::array<float,132>>(),
            row.at("joints").get<std::array<float,29>>()};
}
static pd::RobotState robot(const mt::RecoveryPose& p) {
    pd::RobotState s;
    s.dof_position.assign(p.joints.begin(),p.joints.end());
    s.dof_velocity.resize(29);s.dof_torque.resize(29);
    s.has_anchor_position=s.has_root_kinematics=s.has_odometry=s.has_projected_gravity=true;
    for(int j=0;j<4;++j){
        s.base_orientation_xyzw[j]=p.rotations[16*4+j];
        s.root_orientation_xyzw[j]=p.rotations[j];
    }
    for(int j=0;j<3;++j){
        s.root_position[j]=p.positions[j];
        s.anchor_position[j]=p.positions[48+j];
    }
    return s;
}
static void compare(const mt::Inputs& a,const mt::Inputs& b) {
    for(int j=2;j<20;++j){
        if(mt::kInputs[j].is_bool)
            require(a.booleans(j)==b.booleans(j),"native_mask_difference");
        else {
            const auto& x=a.floats(j);const auto& y=b.floats(j);
            for(size_t i=0;i<x.size();++i)require(std::abs(x[i]-y[i])<2e-5,"native_tensor_difference");
        }
    }
}
static void worker_check(const Json& doc){
    mt::frame=pose(doc.at("rest"));
    station::Inference worker;
    mt::frame=pose(doc.at("samples").at(0));
    station::Sample s{};
    s.root={0.,0.,.793};s.imu[0]=1.;
    for(int j=0;j<29;++j)s.q[j]=mt::frame.joints[j];
    station::Position p{};
    station::Ns end=0;
    auto until=station::now()+2000000000LL;
    for(int i=1;i<=6;++i){
        s.seq=i;s.mapped=station::now();
        worker.warm_request(s);
        bool refused=false;
        try{worker.receive(p,end);}catch(const std::runtime_error& e){
            refused=std::string_view(e.what())=="preheat_cannot_dispatch";
        }
        require(refused,"warm reply became live");
        while(!worker.warm_finished(end)){
            require(station::now()<until,"warm test timeout");
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        require(!worker.policy.primary && !worker.policy.frame.ready && !worker.policy.commits &&
                !worker.policy.before && !worker.policy.view.hand_task.accepted().step &&
                !worker.policy.view.ik.pending && !worker.policy.view.ik.committed &&
                !worker.first_worker_begin && !worker.first_worker_end,"warm state leaked");
    }
    s.seq=7;s.q[18]+=.006;s.mapped=station::now();
    worker.policy.start(s);
    worker.request(s);
    while(!worker.receive(p,end)){
        require(station::now()<until,"first real request timeout");
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    require(mt::calls==7 && worker.policy.primary==7 && std::abs(p.q[18]-s.q[18])<1.e-5 &&
            worker.first_worker_begin>=s.mapped && end==worker.first_worker_end,"old output or timestamp");
    worker.policy.discard_unissued(s.seq);
    worker.stop();
    std::cout<<"PASS preheat isolation, dry replies blocked, no history, new sample on first request (CPU doubles)\n";
}
int main(int argc,char** argv)try{
    require(argc==3,"arguments");
    const Json doc=Json::parse(std::ifstream(argv[1]));
    const auto marker=doc.at("marker").get<std::array<double,6>>();
    worker_check(doc);
    mt::FkEngine fk("",false);
    mt::frame=pose(doc.at("rest"));
    const auto rest=mt::make_rest_pose(fk);
    int matched=0;
    int corrected=0,discarded=0;
    float max_ik=0,max_step=0,max_diff=0;
    field::Checks limits;
    const mt::ActionMap affine(ActionScale,ActionOffset);
    for(auto& row:doc.at("samples")){
        mt::frame=pose(row);
        auto robot_state=robot(mt::frame);
        const auto reading=mt::reading_from_robot_state(robot_state);
        auto support=rsi3::measured_frame(mt::frame,rsi3::heading(reading.anchor_rot));
        station::EntryGoal trial(fk,rest);
        station::EntrySession session;
        mt::MetatronTask official(fk,rest,TELEOP_RECOVERY,rsi3::body_names());
        mt::ArmIkCorrection stock(FIELD_MODEL,std::vector<std::string>(std::begin(axis_name),std::end(axis_name)),
                                  ActionScale,ActionOffset,mt::ArmIkSettings{});
        int clipped=0;
        station::Sample sample{};
        station::Ns count=0;
        auto feedback=[&]{
            ++sample.seq;
            sample.ready=sample.arrival=sample.mapped=sample.pose=sample.pose_arrival=
                sample.hand[0]=sample.hand[1]=station::now();
            sample.aligned=true;
        };
        session.key('a');require(!session.await_a,"early A");
        auto tick=[&](int target,bool reject=false){
            feedback();session.stage(trial,sample);
            require(trial.requested==target,"stage index");
            mt::Inputs die;die.prepare(reading);
            trial.hand_task.build(target,mt::frame,robot_state,die);
            auto f=trial.hand_task.candidate();
            mt::Outputs before{};
            for(int j=0;j<29;++j){
                before.action[j]=float(robot_state.dof_position[j]);
                before.stiffness[j]=field::Kp[j];
                before.damping[j]=field::Kd[j];
            }
            before.raw_action=affine.raw_from_applied(before.action);
            auto delivered=before;
            const auto prior=trial.ik.solver.snapshot();
            trial.ik.refine(delivered,robot_state,trial.hand_task,limits.low,limits.high,clipped);
            require(trial.ik.enabled==bool(count),"wrong support gate");
            if(reject){
                trial.hand_task.discard();
                trial.ik.discard();
                ++discarded;
                require(prior==trial.ik.solver.snapshot() && trial.ik.committed==count,"IK rollback");
                require(trial.hand_task.accepted().step==target-1,"rejected progress");
                return;
            }
            std::array<mt::MetatronTask::HandTarget,2> h{};
            double u=(target-1)/150.;
            double alpha=10*std::pow(u,3)-15*std::pow(u,4)+6*std::pow(u,5);
            for(int j=0;j<2;j++){
                auto p=mt::support_offset(support,rsi3::xyz(mt::frame.positions,j?32:24));
                const double height=rest.upright_height-std::min(rest.positions[23],rest.positions[41]);
                for(int axis=0;axis<3;++axis){
                    const double end=marker[3*j+axis]+(axis==2?height:0.);
                    p[axis]=(1.-alpha)*p[axis]+alpha*end;
                }
                h[j].enabled=true;
                h[j].position=mt::hand_goal_from_offset(support,p,mt::TeleopHandMapping{});
                require(rsi3::distance(f.goal[j],p)<1e-6,"trial goal");
                mt::HandGoal ik_goal;
                ik_goal.enabled=official.metrics().stationary && official.support().valid;
                ik_goal.position=mt::hand_goal_from_offset(support,f.goal[j],mt::TeleopHandMapping{});
                stock.set_goal(j,ik_goal);
            }
            official.set_teleop(support.yaw,{0,0},h[0],h[1]);
            mt::Inputs ref;ref.prepare(reading);official.build(ref,robot_state);compare(die,ref);
            auto expected=before;
            stock.apply(expected,robot_state,.02F);
            require(delivered.stiffness==before.stiffness && delivered.damping==before.damping,"changed gains");
            require(affine.matches_output(delivered.action,delivered.raw_action),"IK action history inverse");
            for(int j=0;j<29;++j){
                const float truth=std::clamp(expected.action[j],float(limits.low[j]),float(limits.high[j]));
                max_diff=std::max(max_diff,std::abs(truth-delivered.action[j]));
                require(std::abs(truth-delivered.action[j])<=1.e-6F,"official arm IK disagreement");
                if(j<15)require(delivered.action[j]==std::clamp(before.action[j],float(limits.low[j]),float(limits.high[j])),
                                "IK changed legs or waist");
            }
            trial.hand_task.commit();
            trial.ik.commit();
            session.commit(trial,station::now(),++count,sample.seq);
            ++matched;
        };
        tick(1,true);tick(1);tick(1);tick(1);
        require(!session.accepted && session.anchor_time>0 && trial.hand_task.accepted().fraction==0,"S anchor");
        session.offered=true;
        feedback();sample.dq[5]=1.;session.key('a');session.update(sample,session.anchor_time);
        require(!session.key_a && !session.await_a,"no queued A");
        sample.dq[5]=0;feedback();session.key('a');session.update(sample,session.anchor_time);
        require(session.key_a>0,"missing A");
        for(int j=2;j<=151;++j){
            if(j==65)tick(j,true);
            tick(j);
        }
        require(session.accepted==150 && trial.hand_task.accepted().fraction==1.F,"incomplete A");
        session.key('a');require(!session.await_a,"repeat A");
        tick(151);tick(151);
        session.open(argv[2]);session.close(trial);
        Json receipt=Json::parse(std::ifstream(std::filesystem::path(argv[2])/"teleop.json"));
        require(receipt.at("raise_commits")==150 && receipt.at("switches")==0,"receipt");
        require(receipt.at("arm_ik")==true && receipt.at("ik").at("committed")==count &&
                trial.ik.enabled_count==count-1 && trial.ik.changed_count>0 &&
                trial.ik.peak_norm[0]>0 && trial.ik.peak_norm[1]>0,"inactive IK");
        corrected+=trial.ik.changed_count;
        max_ik=std::max(max_ik,trial.ik.peak_joint);
        max_step=std::max(max_step,trial.ik.peak_rate_step);
        require(receipt.at("schema")=="rsi3-teleop-trial/2" &&
                receipt.at("last_goal_m")==receipt.at("endpoint_m"),"chair endpoint");
        std::filesystem::remove(std::filesystem::path(argv[2])/"teleop.json");
        // A hold arriving during inference cancels progress before issuance.
        station::EntrySession interrupted;
        interrupted.accepted=23;interrupted.key_a=1;
        feedback();interrupted.stage(trial,sample);
        require(trial.requested==25,"unheld request");
        interrupted.key('h');
        require(interrupted.withdrawn(trial),"H cancellation");
        interrupted.stage(trial,sample);
        require(trial.requested==24 && trial.fixed,"frozen reference");
        interrupted.key('a');require(!interrupted.await_a,"frozen key");
    }
    require(matched>0,"no cases");
    std::cout<<"IK stock max error rad "<<max_diff<<" changed "<<corrected<<" discarded "<<discarded
             <<" peak offset rad "<<max_ik<<" peak step rad "<<max_step<<'\n';
    std::cout<<"PASS "<<matched<<" native reference comparisons. S anchor, A timing, discard, single-use A, H lock, and receipt verified. No DDS/GPU or physical commands.\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
