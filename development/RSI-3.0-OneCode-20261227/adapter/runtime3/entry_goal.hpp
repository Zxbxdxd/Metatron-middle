#pragma once
// Included in namespace station for the interactive initialization host only.
// Task data is a pair of torso-local marker positions, never joint commands.
struct EntryGoal {
    static constexpr Ns duration=150; // nominal 3s at the native 50 Hz policy rate
    std::array<double,6> endpoint{};
    Ns requested=0,confirmed=0;
    bool fixed=false;
    void install(int fd){
        int type=0;
        socklen_t bytes=sizeof type;
        ucred cred{};
        socklen_t n=sizeof cred;
        check(fd>=3 && !getsockopt(fd,SOL_SOCKET,SO_TYPE,&type,&bytes) && type==SOCK_SEQPACKET &&
              !getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&cred,&n) && cred.pid==getppid() &&
              cred.uid==getuid(),"private_view_channel");
        std::array<double,7> data{};
        check(recv(fd,data.data(),sizeof(data),MSG_TRUNC|MSG_DONTWAIT)==sizeof(data) &&
              finite(data) && data[0]==duration,"missing_initial_reference");
        std::copy_n(data.begin()+1,6,endpoint.begin());
        for(int side=0;side<2;side++){
            const double *p=endpoint.data()+3*side;
            check(p[0]>.15 && p[0]<.40 && (side?-p[1]:p[1])>.10 && std::abs(p[1])<.31 &&
                  p[2]>-.19 && p[2]<.03,"view_marker_out_of_scope");
        }
    }
    static double smooth(double u){
        u=std::clamp(u,0.,1.);
        return u*u*u*(10.+u*(-15.+6.*u));
    }
    void apply(mt::Inputs& inputs,const mt::RestPose& rest) const {
        if(!requested)return;
        check(requested>=1 && requested<=duration,"invalid_initial_sample");
        auto& points=inputs.floats(5);
        const auto& mask=inputs.booleans(7);
        for(int k=0;k<5;++k){
            const double ratio=smooth(double(requested+(fixed?0:5*(k+1)))/duration);
            for(int s=0;s<2;s++){
                const int index=s?32:24; // left/right rubber hand, same as native rest and FK
                check(mask[10*k+6+2*s] && !mask[10*k+7+2*s],"view_requires_position_mask");
                for(int axis=0;axis<3;axis++){
                    const double a=rest.positions[index*3+axis];
                    const double b=rest.positions[16*3+axis]+endpoint[s*3+axis];
                    points[(k*33+index)*3+axis]=static_cast<float>(a+(b-a)*ratio);
                }
            }
        }
    }
};

