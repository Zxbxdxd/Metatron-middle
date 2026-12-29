// Validate the host conversion on archived telemetry only. No policy engine,
// sockets, transport, field process or actuation.
#include "idle.hpp"
#include <cassert>
#include <iomanip>
using namespace station;
struct Wire {
    Ns header[13];
    Row q,dq,tau;
    std::array<float,87> target;
    std::array<double,7> imu;
};
static_assert(sizeof(Wire)==1208 && offsetof(Wire,imu)==1152);

static std::array<double,4> axis(int i,double rad){
    std::array<double,4> out{};
    out[0]=std::cos(.5*rad);
    out[1+i]=std::sin(.5*rad);
    return out;
}
static std::array<double,4> mul(std::array<double,4> a,std::array<double,4> b){
    std::array<double,4> z{};
    mju_mulQuat(z.data(),a.data(),b.data());
    return z;
}

static void verify_history(){
    mt::Inputs input;
    mt::SensorReading r{};
    r.dof_pos[0]=1.25F;
    r.dof_vel[3]=.5F;
    r.anchor_rot[3]=1;
    r.root_rot[3]=1;
    r.root_local_ang_vel[1]=.1F;
    input.prepare(r);
    for(int i=0;i<8;++i){
        assert(input.floats(26)[29*i]==1.25F && input.floats(27)[29*i+3]==.5F);
        assert(input.floats(25)[4*i+3]==1 && input.floats(29)[3*i+1]==.1F);
    }
    for(int index:{28,30})for(float v:input.floats(index))assert(v==0);
    // Non-actuating native Inputs unit test. Check time convention, including
    // the current-action slice taken by engine37.cpp from slot 30.
    for(int k=1;k<=12;++k){
        std::array<float,29> values{};
        values.fill(float(k));
        input.commit(r,values);
        r.dof_pos[0]+=1;
        input.prepare(r);
        for(int i=0;i<9;++i)
            assert(input.floats(30)[i*29]==std::max(k-i,0));
        for(int i=0;i<8;++i){
            assert(input.floats(28)[i*29]==std::max(k-i-1,0));
            assert(input.floats(26)[i*29]==1.25F+std::max(k-i-1,0));
        }
    }
    input.reset();
    input.prepare(r);
    for(float x:input.floats(30))assert(x==0);
    IdleHeading hd;
    hd.propose({0,0,0,1});hd.commit();
    const std::array<float,4> q={0,0,std::sin(.5F),std::cos(.5F)};
    float a=hd.propose(q);
    assert(std::abs(a-(1-std::exp(-.04F)))<1.e-6F);
    hd.discard();
    assert(hd.propose(q)==a);
    hd.commit();
    assert(hd.propose(q)>a && hd.committed==a);
    hd.committed=3.14F;
    assert(std::abs(hd.propose({0,0,-1,.0005f}))>3.F);
}
int main(int argc,char** argv){
    assert(argc>1);
    verify_history();
    Projection geometry;
    for(int i=1;i<argc;++i){
        std::ifstream f(argv[i],std::ios::binary);assert(f);
        Wire row{};
        S0Frame origin;
        int tested=0;
        double worst_rot=0,worst_vel=0,worst_offset=0;
        while(f.read(reinterpret_cast<char*>(&row),sizeof(row))){
            if(row.header[0]==3)continue;
            Sample s{};
            s.q=row.q;s.dq=row.dq;s.tau=row.tau;s.imu=row.imu;
            s.seq=row.header[2];s.mapped=row.header[5];
            // Original trace does not contain VIO position. Use the same
            // arbitrary translation for both sides of this conversion test.
            s.root={1.,2.,.75};
            auto r=state_of(s,geometry,origin);
            auto measured=mt::reading_from_robot_state(r);
            if(!tested)assert(std::abs(r.base_rpy[2])<1e-9);
            assert(r.root_position==r.base_position && r.root_position[0]==0 && r.root_position[1]==0);
            const auto yaw=axis(2,s.q[12]),roll=axis(0,s.q[13]),pitch=axis(1,s.q[14]);
            const auto waist=mul(mul(yaw,roll),pitch);
            std::array<double,4> unit={s.imu[0],s.imu[1],s.imu[2],s.imu[3]};
            mju_normalize4(unit.data());
            const auto theory=mul(mul(axis(2,origin.angle),unit),waist);
            double dot=0;
            for(int j=0;j<4;j++)dot+=theory[j]*r.base_orientation_xyzw[(j+3)%4];
            worst_rot=std::max(worst_rot,std::abs(1.-std::abs(dot)));
            Vec off={-.0039635,0.,.044},p{},v{},w{},u{},rate={0,0,s.dq[12]},torso{};
            mju_rotVecQuat(p.data(),off.data(),yaw.data());
            mju_rotVecQuat(v.data(),p.data(),unit.data());
            const auto aligned=rotate(v,origin.angle);
            const Vec roll_speed={s.dq[13],0,0},pitch_speed={0,s.dq[14],0};
            mju_rotVecQuat(w.data(),roll_speed.data(),yaw.data());
            mju_rotVecQuat(u.data(),pitch_speed.data(),mul(yaw,roll).data());
            for(int j=0;j<3;j++)rate[j]+=s.imu[4+j]+w[j]+u[j];
            std::array<double,4> inv{};
            mju_negQuat(inv.data(),waist.data());
            mju_rotVecQuat(torso.data(),rate.data(),inv.data());
            for(int j=0;j<3;j++){
                assert(measured.root_local_ang_vel[j]==float(s.imu[4+j]));
                worst_vel=std::max(worst_vel,std::abs(torso[j]-r.base_angular_velocity[j]));
                worst_offset=std::max(worst_offset,std::abs(r.anchor_position[j]-r.root_position[j]-aligned[j]));
            }
            ++tested;
        }
        std::cout<<argv[i]<<" rows="<<tested<<" orientation_1_abs_dot="<<worst_rot
                 <<" anchor_m="<<worst_offset<<" angular_velocity_rad_s="<<worst_vel<<std::endl;
        assert(tested && !f.gcount() && worst_rot<1.e-8 && worst_vel<1.e-6 && worst_offset<1.e-8);
    }
    std::cout<<"PASS: native histories, heading rollback, sensor and anchor conversion\n";
}
