#pragma once
// Included inside station. Only task tensors are received. No body actions,
// actuator gains, command history or authority are accepted from the worker.
constexpr Ns Hold=0,Raise=1,Walk=2,Grip=3,Freeze=4,Compact=7,Spread=8;
constexpr Ns SpreadTicks=296;
constexpr bool is_motion(Ns k){return (k>=Raise && k<=Grip)||k==Compact||k==Spread;}
using Five=std::array<double,80>;
using Header=std::array<Ns,6>;
inline void private_peer(int fd,int type){
    int actual=0;socklen_t n=sizeof actual;
    ucred cred{};socklen_t size=sizeof cred;
    check(fd>=3 && !getsockopt(fd,SOL_SOCKET,SO_TYPE,&actual,&n) && actual==type &&
          !getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&cred,&size) &&
          cred.pid==getppid() && cred.uid==getuid(),"foreign_parent_socket");
}
struct ReferencePacket {
    Header header{};
    Five anchor{};
    Hands digits{};
    std::array<unsigned char,10979> bytes{};
};
static_assert(offsetof(ReferencePacket,bytes)==784 && frame_bytes==1184);
struct Reference {
    int fd=-1;
    Ns ack=0,kind=0,nonce=0,index=0;
    ReferencePacket committed{},draft{};
    bool pending=false,used_cache=false;
    std::array<float,29> seed{};
    // True only after a fully committed, stationary, uncorrected R1
    // prompt. This does not skip S0 inference or an actuator review.
    bool stationary_prompt()const{
        return ack && !committed.header[5] &&
            (committed.header[1]==Hold || committed.header[1]==Freeze);
    }
    void connect(int channel){
        private_peer(channel,SOCK_SEQPACKET);
        fd=channel;
    }
    void fetch(const Sample& s){
        check(!pending && s.seq>ack,"reference_sequence");
        pending=true;
        used_cache=kind==Hold && stationary_prompt();
        if(used_cache){draft=committed;draft.header={s.seq,Hold,0,0,0,0};return;}
        Header message{s.seq,ack,kind,nonce,index,1};
        std::array<unsigned char,sizeof(Header)+frame_bytes> data{};
        Sample sample=s;sample.flags=8;
        std::memcpy(data.data(),&message,sizeof message);
        std::memcpy(data.data()+sizeof message,&sample,frame_bytes);
        check(::send(fd,data.data(),data.size(),MSG_NOSIGNAL|MSG_DONTWAIT)==ssize_t(data.size()),
              "reference_worker_lost");
        pollfd wait{fd,POLLIN,0};
        check(poll(&wait,1,125)==1,"reference_worker_timeout");
        constexpr size_t size=offsetof(ReferencePacket,bytes)+10979;
        check(recv(fd,&draft,size,MSG_TRUNC|MSG_DONTWAIT)==ssize_t(size),"reference_packet");
        auto h=draft.header;
        check(h[0]==s.seq && h[1]==kind && h[2]==nonce && h[3]==index &&
             (kind==Grip ? h[4]>=1 && h[4]<=5 : h[4]==0) &&
             (h[5]==0 || (h[5]==1 && kind==Walk) || h[5]==2 ||
                (h[5]==4 && (kind==Raise||kind==Spread))) &&
             finite(draft.anchor) && finite(draft.digits),"reference_binding");
        if((kind==Raise || kind==Compact || kind==Spread) && !index){
            check(ack && committed.bytes==draft.bytes,"A_first_window_discontinuity");
        }
        if(kind!=Grip)for(double x:draft.digits)check(x==0,"digits_without_grip");
    }
    void apply(mt::Inputs& in,Ns count,const Sample& s){
        fetch(s);
        size_t used=0;
        for(int k=2;k<20;k++){
            const auto& spec=mt::kInputs[k];
            const size_t bytes=spec.count()*(spec.is_bool?1:sizeof(float));
            check(used+bytes<=draft.bytes.size(),"prompt_overflow");
            if(spec.is_bool){
                auto& a=in.booleans(k);
                std::memcpy(a.data(),draft.bytes.data()+used,bytes);
                for(auto v:a)check(v<=1,"mask_bit");
            }else{
                auto& a=in.floats(k);
                std::memcpy(a.data(),draft.bytes.data()+used,bytes);
                check(finite(a),"prompt_nan");
            }
            used+=bytes;
        }
        check(used==draft.bytes.size(),"task_layout");
        const bool gait=draft.header[5]==1;
        for(int i=0;i<5;i++){
            constexpr int ahead[5]={3,8,15,24,35};
            const float dt=.02F*ahead[i];
            check(std::abs(in.floats(18)[i]-dt)<1e-6F && in.booleans(17)[i],"window_clock");
            for(int k=0;k<10;k++)check(in.booleans(16)[10*i+k],"missing_global_target");
            if(gait)continue;
            check(in.booleans(19)[0] && in.floats(4)[0]==0 && in.floats(4)[1]==0 &&
                  in.booleans(2)[2*i] && !in.booleans(2)[2*i+1] &&
                  in.booleans(3)[2*i] && in.booleans(3)[2*i+1] && in.booleans(13)[i] &&
                  in.booleans(8)[i] && std::abs(in.floats(9)[i]-dt)<1.e-6F,"R1_prompt_mask");
            for(int k=0;k<11;k++){
                check(bool(in.booleans(12)[11*i+k])==(k<6||k==10),"R1_style");
                if(k<10)check(in.booleans(7)[10*i+k],"missing_local_target");
            }
        }
        if(!gait)check(in.floats(5)==in.floats(10) && in.floats(6)==in.floats(11),"R1_pose_channels");
        // r08 Native._history starts at the measured drive. The native
        // controller already supplies measured first-state padding. Fill
        // only the unpopulated raw-action suffix until actual commits replace it.
        if(!count)for(int j=0;j<29;++j){
            seed[j]=float((s.q[j]-double(ActionOffset[j]))/double(ActionScale[j]));
            in.floats(30)[j]=seed[j];
        }
        for(int row=0;row<8;++row)if(count<=row+1)
            std::copy(seed.begin(),seed.end(),in.floats(28).begin()+29*row);
    }
    void commit(Ns seq){
        check(pending && draft.header[0]==seq,"unpaired_reference_commit");
        if(!used_cache)ack=seq;
        committed=draft;
        pending=false;
    }
    void drop(){pending=false;}
};
