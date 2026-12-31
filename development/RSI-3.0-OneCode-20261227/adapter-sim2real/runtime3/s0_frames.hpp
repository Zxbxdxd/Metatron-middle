#pragma once
// Included in namespace station. Policy-only frame alignment. Field FK, VIO,
// saved IMU samples and the camera retain their own original coordinates.
struct S0Frame {
    bool ready=false;
    double x0=0,y0=0,angle=0;
    std::array<double,4> inverse_yaw{};
    void apply(pd::RobotState& r) {
        const auto& measured=r.base_orientation_xyzw;
        if(!ready){
            x0=r.root_position[0];y0=r.root_position[1];
            angle=-std::atan2(2*(measured[3]*measured[2]+measured[0]*measured[1]),
                              1-2*(measured[1]*measured[1]+measured[2]*measured[2]));
            inverse_yaw={std::cos(.5*angle),0,0,std::sin(.5*angle)};
            ready=true;
        }
        auto reorient=[this](std::array<double,4>& xyzw){
            const double src[4]={xyzw[3],xyzw[0],xyzw[1],xyzw[2]};
            double q[4];
            mju_mulQuat(q,inverse_yaw.data(),src);mju_normalize4(q);
            xyzw={q[1],q[2],q[3],q[0]};
        };
        reorient(r.root_orientation_xyzw);
        reorient(r.base_orientation_xyzw);
        const auto p=r.root_position;
        r.base_position=r.root_position=rotate({p[0]-x0,p[1]-y0,p[2]},angle);
        r.odometry_velocity=rotate(r.odometry_velocity,angle);
        // UnitreeSdk2Backend::torso_anchor_position and the pinned fk.onnx
        // both use R_pelvis * Rz(q12) * kTorsoOffsetInPelvis. The scene
        // XML torso origin differs. Never use that origin as the graph anchor.
        const auto& off=mt::kTorsoOffsetInPelvis;
        const Vec local=rotate({off[0],off[1],off[2]},r.dof_position[12]);
        const auto& root=r.root_orientation_xyzw;
        const double quat[4]={root[3],root[0],root[1],root[2]};
        Vec offset{};
        mju_rotVecQuat(offset.data(),local.data(),quat);
        for(int i=0;i<3;++i)r.anchor_position[i]=r.root_position[i]+offset[i];
        const auto [x,y,z,w]=r.base_orientation_xyzw;
        r.base_rpy={std::atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
                    std::asin(std::clamp(2*(w*y-z*x),-1.,1.)),
                    std::atan2(2*(w*z+x*y),1-2*(y*y+z*z))};
    }
};

// Same heading update as MetatronTask::build in idle, except that changing
// the pending heading is transactional with command acceptance on this host.
struct IdleHeading {
    bool ready=false;
    float committed=0,proposed=0;
    float propose(const std::array<float,4>& q){
        const float heading=std::atan2(2.F*(q[3]*q[2]+q[0]*q[1]),
                                      1.F-2.F*(q[1]*q[1]+q[2]*q[2]));
        auto wrap=[](float x){return std::remainder(x,2.F*3.14159265358979323846F);};
        const float alpha=1.F-std::exp(-.02F/.5F);
        proposed=ready?wrap(committed+alpha*wrap(heading-committed)):heading;
        return proposed;
    }
    void commit(){committed=proposed;ready=true;}
    void discard(){proposed=committed;}
};

