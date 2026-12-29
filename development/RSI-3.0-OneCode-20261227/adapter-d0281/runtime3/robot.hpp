// Included inside namespace field instead of the scene-bound Projection.
// This file only uses the local G1 rig, never a task world or a physics step.
struct Projection {
    mjModel* m=nullptr;
    mjData* d=nullptr;
    int pelvis=-1,torso=-1;
    std::array<int,14> soles{};
    Vec zero{};
    bool aligned=false;
    double heading=0;
    Projection(){
        char error[512]{};
        m=mj_loadXML(FIELD_MODEL,nullptr,error,sizeof error);
        check(m && mj_version()==336 && m->nq==36 && m->nv==35 && m->nu==29,"native_g1_geometry");
        d=mj_makeData(m);check(d,"native_fk_data");
        pelvis=mj_name2id(m,mjOBJ_BODY,"pelvis");
        torso=mj_name2id(m,mjOBJ_BODY,"torso_link");
        check(pelvis>0 && torso>0,"missing_body");
        for(int j=0;j<29;++j){
            const int joint=m->actuator_trnid[2*j];
            check(joint>0 && m->jnt_qposadr[joint]==7+j && m->jnt_dofadr[joint]==6+j &&
                  m->jnt_limited[joint] && mj_name2id(m,mjOBJ_JOINT,axis_name[j])==joint,
                  "physical_axis_identity");
        }
        int i=0;
        for(std::string side:{"left","right"}){
            const int ankle=mj_name2id(m,mjOBJ_BODY,(side+"_ankle_roll_link").c_str());
            for(int j=1;j<=7;j++){
                const auto label=side+"_foot"+std::to_string(j)+"_collision";
                const int g=mj_name2id(m,mjOBJ_GEOM,label.c_str());
                check(g>=0 && ankle>0 && m->geom_bodyid[g]==ankle &&
                      m->geom_type[g]==mjGEOM_CAPSULE,"physical_sole_binding");
                soles[i++]=g;
            }
        }
    }
    ~Projection(){mj_deleteData(d);mj_deleteModel(m);}
    Projection(const Projection&)=delete;
    void kinematics(const Sample& f,const Row& q){
        std::fill_n(d->qpos,3,0.);
        std::copy_n(f.imu.data(),4,d->qpos+3);
        std::copy(q.begin(),q.end(),d->qpos+7);
        mj_kinematics(m,d);
    }
    double max_tilt_deg(const Sample& f,const Row& q){
        kinematics(f,q);
        double result=0;
        for(int b:{pelvis,torso})
            result=std::max(result,std::acos(std::clamp(d->xmat[9*b+8],-1.,1.))*180./M_PI);
        return result;
    }
    bool tilt_ok(const Sample& f,const Row& q,double* torso_deg=nullptr,double* pelvis_deg=nullptr){
        kinematics(f,q);
        const double p=std::acos(std::clamp(d->xmat[9*pelvis+8],-1.,1.))*180./M_PI;
        const double t=std::acos(std::clamp(d->xmat[9*torso+8],-1.,1.))*180./M_PI;
        if(torso_deg)*torso_deg=t;
        if(pelvis_deg)*pelvis_deg=p;
        return p<=tilt*180./M_PI && t<=tilt*180./M_PI;
    }
    void fk(const Sample& f,const Row& q){
        kinematics(f,q);
        for(int b:{pelvis,torso})check(d->xmat[9*b+8]>std::cos(tilt),"hardware_angle_protection");
    }
    void anchor(const Sample& s,const Pose& p){
        check(!aligned,"vio_reanchor");
        fk(s,s.q);
        double floor=INFINITY;
        for(const int g:soles){
            const int b=m->geom_bodyid[g];
            const double axis[3]={0,0,m->geom_size[g*3+1]};
            double tip[3]{};
            mju_rotVecQuat(tip,axis,m->geom_quat+4*g);
            const double* row=d->xmat+9*b+6;
            const double z=d->xpos[3*b+2]+mju_dot3(row,m->geom_pos+3*g)-
                           std::abs(mju_dot3(row,tip))-m->geom_size[3*g];
            floor=std::min(floor,z);
        }
        check(std::isfinite(floor) && floor<0 && floor>-1.5,"invalid_sole_reference");
        heading=yaw(s.imu.data())-yaw(p.quat.data());
        zero=p.p;zero[2]+=floor;aligned=true;
    }
    void place(Sample& s,const Pose& p){
        Vec xyz=p.p;
        for(int i=0;i<3;i++)xyz[i]-=zero[i];
        s.root=rotate(xyz,heading);
        s.velocity=rotate(p.v,heading);
        s.pose=p.mapped;s.pose_arrival=p.received;s.aligned=true;
    }
};
