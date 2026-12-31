#pragma once
// Readiness only. Never starts a session or remembers a key.
namespace station {
struct HandoffGate {
    static constexpr Ns stable=60*ms,interval=50*ms,hot_window=2000*ms;
    Ns first=0,last=0,last_seq=0,last_hot=0,next_probe=0;
    Ns probes=0,late=0,longest=0,invalid=0;
    int axis=-1;
    double max_speed=0;
    static bool still(const Sample& s){
        return std::all_of(s.dq.begin(),s.dq.end(),[](double v){return std::abs(v)<=.80;})
            && std::hypot(s.imu[4],s.imu[5],s.imu[6])<1.0
            && std::hypot(s.velocity[0],s.velocity[1])<.40;
    }
    bool observe(const Sample& s,Ns t){
        if(!s.good(t,reserve)||!still(s)){
            for(int j=0;j<29;++j)if(std::abs(s.dq[j])>max_speed){
                max_speed=std::abs(s.dq[j]);axis=j;
            }
            ++invalid;first=last=last_seq=0;
            return false;
        }
        if(!first || s.seq<last_seq || s.mapped<last || s.mapped-last>=interval)
            first=s.mapped;
        if(s.seq!=last_seq){last_seq=s.seq;last=s.mapped;}
        return last-first>=stable;
    }
    void probed(Ns start,Ns end){
        ++probes;
        longest=std::max(longest,end-start);
        next_probe=start+interval;
        if(end-start+reserve>=period){++late;last_hot=0;}
        else last_hot=end;
    }
    bool hot(Ns t)const{return last_hot && t>=last_hot && t-last_hot<=hot_window;}
};
} // namespace station
