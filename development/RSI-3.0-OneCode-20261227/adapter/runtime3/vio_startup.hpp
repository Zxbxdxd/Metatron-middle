#pragma once
// Included by feedback.hpp within namespace field. All accesses under Feedback::mu.
// One subscription, one absolute alignment deadline and at most one origin.
struct Vio {
    static constexpr Ns gap_limit=300*ms;
    static constexpr Ns required=5;
    Ns best=INT64_MAX;
    Pose last{},source{};
    Ns count=0,discarded=0,repeats=0,last_sent=0,epoch=0;
    Ns last_age=0,max_age=0,max_receive_gap=0,max_source_gap=0;
    Ns streak=0,gap_resets=0,stale_drops=0,projection_drops=0;
    Ns last_reset_source_gap=0,last_reset_receive_gap=0;
    Ns align_from=0,anchor_seq=0,anchor_stamp=0;
    bool commissioned=false;
    std::vector<std::array<Ns,7>> audit;
    Vio(){audit.reserve(8192);}
    void begin_alignment(Ns t){
        check(t>0 && !align_from && !commissioned,"vio_reanchor");
        align_from=t;
    }
    bool pairable(Ns t) const {
        if(last.mapped>t || last.received>t)return false;
        if(commissioned)return true; // ongoing age checks belong to Sample::good
        return align_from && last.received>=align_from && streak>=required &&
               t-last.received<=gap_limit && t-last.mapped<pose_limit;
    }
    void anchored(Ns seq){
        check(!commissioned && align_from && streak>=required && seq>0,"vio_reanchor");
        commissioned=true;anchor_seq=seq;anchor_stamp=last.stamp;
    }
    void reject_startup(){
        // Do not change the input clock, offset bound, origin or lifetime counters.
        // The old sample is retained only as a monotonicity bound. It cannot be
        // paired or differentiated with the next window's first observation.
        check(!commissioned,"vio_reanchor");
        ++discarded;streak=0;
    }
    void push(const std::string& line,Ns received) {
        std::istringstream input(line);
        Pose p;std::string tag,extra;
        input>>tag>>p.stamp>>p.wall>>p.sent;
        for(auto& x:p.p)input>>x;
        for(int k:{1,2,3,0})input>>p.quat[k];
        check(input && tag=="V1" && !(input>>extra) && finite(p.p) && finite(p.quat) &&
              std::abs(squared(p.quat)-1)<.02 && p.stamp>0 && p.sent>0 &&
              p.wall>=p.stamp && p.wall-p.stamp<1000*ms,"bad_vio");
        p.received=received;
        if(!last_sent)epoch=p.wall-p.sent;
        check(p.stamp>=source.stamp && p.sent>last_sent && received>=source.received &&
              std::abs((p.wall-p.sent)-epoch)<5*ms,"vio_clock");
        last_sent=p.sent;
        best=std::min(best,p.received-p.sent);
        p.mapped=p.sent+best-(p.wall-p.stamp);
        last_age=received-p.mapped;
        max_age=std::max(max_age,last_age);
        if(audit.size()<8192)audit.push_back({received,p.stamp,p.wall,p.sent,p.mapped,last.mapped,last_age});
        bool gap=false;
        if(source.stamp){
            if(p.stamp==source.stamp){
                check(p.p==source.p && p.quat==source.quat,"vio_clock_duplicate");
                ++repeats;
                return;
            }
            const Ns delta=p.stamp-source.stamp;
            const Ns interval=p.received-source.received;
            max_source_gap=std::max(max_source_gap,delta);
            max_receive_gap=std::max(max_receive_gap,interval);
            gap=delta>gap_limit || interval>gap_limit;
            check(!gap || !commissioned,"vio_discontinuity");
            double dot=0;
            for(int i=0;i<4;i++)dot+=source.quat[i]*p.quat[i];
            check(std::abs(dot)/std::sqrt(squared(source.quat)*squared(p.quat))>=std::cos(.35/2),"vio_rotation_jump");
            Vec d;
            for(int i=0;i<3;i++)d[i]=p.p[i]-source.p[i];
            check(std::sqrt(squared(d))<=.03+3.*delta/1e9,"vio_position_jump");
            if(gap){
                ++gap_resets;
                last_reset_source_gap=delta;
                last_reset_receive_gap=interval;
            }else if(streak){
                for(int i=0;i<3;i++)p.v[i]=d[i]*1e9/delta;
            }
        }
        source=p;
        check(p.mapped>0 && p.mapped<=p.received,"vio_age_over_limit");
        if(gap){reject_startup();return;}
        if(last_age>=pose_limit){
            check(!commissioned,"vio_age_over_limit");
            ++stale_drops;reject_startup();return;
        }
        // Before alignment only, a burst at SSH discovery can improve the
        // transport bound. Never pair a non-increasing projection, never
        // refresh its age and never rebase after the common origin is fixed.
        if(p.mapped<=last.mapped){
            check(!commissioned,"vio_mapped_clock_regression");
            ++projection_drops;reject_startup();return;
        }
        last=p;++count;++streak;
    }
};
