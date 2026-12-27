#pragma once
// Owned by the existing S0 session. After entry setup this channel accepts
// only the timing header of an explicitly requested camera capture.
#include "exposure_pair.hpp"
struct EntrySession {
    int fd=-1;
    Ns key_a=0,key_v=0,first=0,last=0,ready_time=0,accepted=0;
    Ns first_count=0,last_count=0,seen=0;
    bool offer_a=false,offer_v=false,await_a=false,await_v=false,frozen=false;
    std::atomic<bool> cancelled=false;
    std::atomic<Ns> requested_ns=0;
    std::jthread reader;
    std::string sensor_status="not_requested";
    fs::path out;
    std::array<double,6> endpoint{};
    void open(int socket,const fs::path& directory,Feedback& rx,EntryGoal& goal){
        check(!fs::exists(directory/"initialization.json") &&
              !fs::exists(directory/"exposure.bin"),"fresh_view_session_required");
        fd=socket;out=directory;
        goal.install(fd);endpoint=goal.endpoint;
        reader=std::jthread([this,&rx](std::stop_token stop){
            try{
                CpuScope cpu({0,1,2,3});
                pollfd p{fd,POLLIN,0};
                while(!stop.stop_requested()){
                    const int n=poll(&p,1,10);
                    if(n<0 && errno==EINTR)continue;
                    check(n>=0,"view_poll");
                    if(!n)continue;
                    std::array<Ns,6> stamps{};
                    const auto count=recv(fd,stamps.data(),sizeof(stamps),MSG_TRUNC|MSG_DONTWAIT);
                    if(count==0)return;
                    const auto started=requested_ns.load();
                    check(count==sizeof(stamps) && started>0 && !cancelled.load(),"unexpected_view_message");
                    auto [s,t]=associate(rx,stamps,started,out);
                    check(!cancelled.load() && !stop.stop_requested(),"session_finished");
                    s.flags=8;
                    check(::send(fd,&s,frame_bytes,MSG_NOSIGNAL|MSG_DONTWAIT)==ssize_t(frame_bytes) &&
                          ::send(fd,&t,sizeof(t),MSG_NOSIGNAL|MSG_DONTWAIT)==sizeof(t),"failed_view_reply");
                    std::ofstream sample(out/"exposure.bin",std::ios::binary);
                    sample.write(reinterpret_cast<const char*>(&s),frame_bytes);
                    sample.close();check(bool(sample),"view_recording_failure");
                    sensor_status="paired";
                    return;
                }
            }catch(const std::exception& exc){
                sensor_status=exc.what();
                shutdown(fd,SHUT_WR);
                std::cerr<<"观测配对停止。S0 保持独立运行，X 退出。"<<std::endl;
            }
        });
    }
    void key(char k){
        if(k=='h' || k=='x'){
            await_a=await_v=false;frozen=true;cancelled=true;return;
        }
        if(frozen)return;
        if(k=='a' && offer_a && !key_a)await_a=true;
        if(k=='v' && offer_v && !key_v)await_v=true;
    }
    bool still(const Sample& s) const {
        return s.good(now()) && std::all_of(s.dq.begin(),s.dq.end(),[](double v){return std::abs(v)<=.20;}) &&
               std::hypot(s.imu[4],s.imu[5],s.imu[6])<.4 && std::hypot(s.velocity[0],s.velocity[1])<.15;
    }
    void update(const Sample& s,Ns first_return){
        if(frozen || !first_return || key_v)return;
        const Ns t=now();
        if(!offer_a && t-first_return>=1000*ms){
            std::cout<<"S0 正在保持。确认双手空载，整个抬臂范围与椅背及周围物体保持净空。"
                       "按 A 允许一次非接触入镜准备，H 锁定保持，X 阻尼退出。"<<std::endl;
            offer_a=true;
        }
        if(await_a){
            await_a=false;
            if(!still(s)){std::cout<<"尚未停稳，A 未生效。稳定后可按 A。"<<std::endl;return;}
            key_a=t;seen=s.seq;
            std::cout<<"进入 OneCode 初始化。双手参考向前抬起，无行走、无合指。"<<std::endl;
        }
        if(last && !offer_v && t-last>=360*ms){
            std::cout<<"入镜参考已提交。确认姿态稳定、无接触、成像区净空。按 V 采集并发送一对 RGB-D 到 A4 GPU3，"
                       "进入原包观测与预演。H 锁定，X 退出。"<<std::endl;
            offer_v=true;
        }
        if(await_v){
            await_v=false;
            if(!still(s)){std::cout<<"尚未停稳，未取景。稳定后可按 V。"<<std::endl;return;}
            Sample shutter=s;shutter.flags=8;
            key_v=t;requested_ns=t;
            if(::send(fd,&shutter,frame_bytes,MSG_NOSIGNAL|MSG_DONTWAIT)!=ssize_t(frame_bytes)){
                cancelled=true;
                std::cerr<<"未发出取景许可，保持 S0，X 退出。"<<std::endl;
            }
        }
    }
    // Called only while the sole actor is parked and before it is notified.
    void stage(EntryGoal& goal,const Sample& basis){
        goal.fixed=frozen;
        goal.requested=accepted;
        if(key_a && !frozen && basis.seq>seen && basis.mapped>=key_a && accepted<EntryGoal::duration)
            goal.requested=accepted+1;
    }
    bool withdrawn(const EntryGoal& goal)const{
        return frozen && !goal.fixed && goal.requested>accepted;
    }
    void commit(EntryGoal& goal,Ns when,Ns count){
        if(goal.requested==accepted)return;
        check(key_a && !frozen && goal.requested==accepted+1 && when>key_a,"unexpected_view_commit");
        ++accepted;
        if(accepted==1){first=when;first_count=count;}
        if(accepted==EntryGoal::duration){last=when;last_count=count;}
    }
    void close(){
        reader.request_stop();
        if(reader.joinable())reader.join();
        shutdown(fd,SHUT_RDWR);
        for(char& c:sensor_status)if(c=='"' || c=='\\' || c<32)c='_';
        std::ofstream f(out/"initialization.json");
        f<<std::setprecision(17)<<"{\"schema\":\"rsi3-initial-view/1\",\"key_A_ns\":"<<key_a
         <<",\"key_V_ns\":"<<key_v<<",\"first_return_ns\":"<<first<<",\"last_return_ns\":"<<last
         <<",\"first_commit\":"<<first_count<<",\"last_commit\":"<<last_count
         <<",\"progress\":"<<accepted<<",\"length\":"<<EntryGoal::duration
         <<",\"exposure\":\""<<sensor_status<<"\",\"marker_xyz\":[";
        for(int j=0;j<6;++j)f<<(j?",":"")<<endpoint[j];
        f<<"]}\n";
        f.close();check(bool(f),"initial_pose_receipt");
    }
};

