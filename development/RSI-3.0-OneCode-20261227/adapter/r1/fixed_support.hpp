#pragma once
// Included inside station. This guard can stop a task, never authorize one.
// Before W, the task already requires fixed support with strict peak limits.
struct FixedSupport {
    static constexpr double max_ankle=.010, max_base=.030, max_chest=.040;
    static constexpr double max_tilt=5.*M_PI/180.;
    struct PoseXY {
        std::array<std::array<double,2>,4> xy{};
        std::array<std::array<double,2>,2> at_pose{};
        std::array<double,2> ankle_z{};
        Ns mapped=0,pose=0,lo=0,hi=0;
        bool paired=false;
        double tilt=0;
    };
    // Local feedback only. Keep the measured body inputs around the VIO
    // stamp. No allocation, connection or lock on the receive thread.
    struct History {
        struct Frame {Ns seq=0,stamp=0,epoch=0;Row q{};std::array<double,7> imu{};};
        std::array<Frame,64> frames{};
        size_t filled=0;
        void push(const Sample& s){
            if(filled){
                const auto& last=frames[(filled-1)%frames.size()];
                if(s.seq==last.seq)return;
                if(s.seq<last.seq || s.mapped<=last.stamp || s.source_gap_epoch!=last.epoch)filled=0;
            }
            frames[filled++%frames.size()]={s.seq,s.mapped,s.source_gap_epoch,s.q,s.imu};
        }
        bool bracket(const Sample& s,Frame& left,Frame& right)const{
            if(!s.aligned || s.pose<=0 || s.pose>s.mapped || s.mapped-s.pose>=period)return false;
            const auto count=std::min(filled,frames.size());
            for(size_t j=0;j<count;++j){
                const auto& f=frames[(filled-1-j)%frames.size()];
                if(f.stamp>s.pose)continue;
                if(f.epoch!=s.source_gap_epoch)return false;
                left=f;
                if(f.stamp==s.pose){right=f;return true;}
                if(!j)return false;
                right=frames[(filled-j)%frames.size()];
                return right.epoch==f.epoch && right.stamp>s.pose && right.stamp<=s.mapped &&
                       right.stamp-f.stamp<=slot;
            }
            return false;
        }
    };
    PoseXY first{};
    Ns phase=0,consent_seq=0,samples=0,failed_seq=0;
    std::array<double,4> peak{};
    double tilt=0;
    enum class Verdict {pass,wait,stop};
    Ns pending_at=0,pending_seq=0,pending_pose=0,candidates=0,confirmed=0;
    double raw_peak=0,common_peak=0,difference_peak=0;
    struct Evidence {
        Ns seq=0,stamp=0,pose=0,lo=0,hi=0,confirmation=0;
        double raw=0,aligned=-1,common=0,difference=0,vertical=0;
    } last_check;
    const char* reason=nullptr;
    static PoseXY measured(const Sample& s,Projection& k,const History* history=nullptr){
        k.fk(s,s.q);
        PoseXY result;
        int ids[]={k.pelvis,k.torso,k.m->geom_bodyid[k.soles[0]],k.m->geom_bodyid[k.soles[7]]};
        for(int j=0;j<4;++j){
            for(int a=0;a<2;++a)
                result.xy[j][a]=s.root[a]+k.d->xpos[ids[j]*3+a];
            check(finite(result.xy[j]),"watch_nonfinite_position");
        }
        result.tilt=std::acos(std::clamp(k.d->xmat[9*k.torso+8],-1.,1.));
        check(std::isfinite(result.tilt),"watch_nonfinite_tilt");
        result.mapped=s.mapped;result.pose=s.pose;
        for(int j=0;j<2;j++){
            result.ankle_z[j]=s.root[2]+k.d->xpos[ids[j+2]*3+2];
            check(std::isfinite(result.ankle_z[j]),"watch_nonfinite_height");
        }
        History::Frame a,b;
        if(history && history->bracket(s,a,b)){
            // Interpolate the two *measured local ankle positions* at the
            // same instant as the pelvis translation. No pose extrapolation.
            const double u=a.stamp==b.stamp?0.:double(s.pose-a.stamp)/(b.stamp-a.stamp);
            result.lo=a.stamp;result.hi=b.stamp;
            for(int side=0;side<2;side++){
                const auto& row=side?b:a;
                auto state=s;state.imu=row.imu;
                k.fk(state,row.q);
                for(int j=0;j<2;j++)for(int h=0;h<2;h++)
                    result.at_pose[j][h]+=(side?u:1.-u)*(s.root[h]+k.d->xpos[ids[j+2]*3+h]);
            }
            k.fk(s,s.q);
            result.paired=finite(result.at_pose[0]) && finite(result.at_pose[1]);
        }
        return result;
    }
    void start(Ns kind,Ns seq,const PoseXY& initial){
        check(!phase && !reason && (kind==Spread||kind==Raise) && seq>0,"watch_scope");
        phase=kind;consent_seq=seq;first=initial;
    }
    // If only one raw ankle crosses, allow a single bounded verification
    // with the reference held. The next task step remains unauthorized.
    Verdict assess(Ns seq,const PoseXY& value,Ns at){
        auto delta=[&](int j,int h){return value.xy[j+2][h]-first.xy[j+2][h];};
        auto xy=[&](int j){return std::hypot(delta(j,0),delta(j,1));};
        double raw=std::max(xy(0),xy(1));
        const double common=.5*std::hypot(delta(0,0)+delta(1,0),delta(0,1)+delta(1,1));
        const double diff=std::hypot(delta(0,0)-delta(1,0),delta(0,1)-delta(1,1));
        const double z=std::max(std::abs(value.ankle_z[0]-first.ankle_z[0]),
                                std::abs(value.ankle_z[1]-first.ankle_z[1]));
        const bool paired=first.paired && value.paired && value.pose>first.pose;
        double sync=-1.;
        if(paired)for(int j=0;j<2;j++)sync=std::max(sync,std::hypot(
                value.at_pose[j][0]-first.at_pose[j][0],value.at_pose[j][1]-first.at_pose[j][1]));
        raw_peak=std::max(raw_peak,raw);common_peak=std::max(common_peak,common);
        difference_peak=std::max(difference_peak,diff);
        const bool other_ok=std::hypot(value.xy[0][0]-first.xy[0][0],value.xy[0][1]-first.xy[0][1])<=max_base &&
            std::hypot(value.xy[1][0]-first.xy[1][0],value.xy[1][1]-first.xy[1][1])<=max_chest &&
            std::abs(value.tilt-first.tilt)<=max_tilt;
        const bool separated=std::min(xy(0),xy(1))<=max_ankle && common<=max_ankle &&
                             diff<=.005 && z<=.005 && other_ok;
        if(pending_at){
            if(at-pending_at>=period || !separated){
                reason="planted_shift_unconfirmed";failed_seq=seq;return Verdict::stop;
            }
            if(seq<=pending_seq || value.pose<=pending_pose || value.pose<last_check.stamp)
                return Verdict::wait;
            last_check.confirmation=seq;
            if(!paired || sync>max_ankle || raw>max_ankle){
                reason="planted_ankle_shift";failed_seq=seq;return Verdict::stop;
            }
            pending_at=0;++confirmed;
        }else if(raw>max_ankle){
            last_check={seq,value.mapped,value.pose,value.lo,value.hi,0,raw,sync,common,diff,z};
            if(separated && paired && sync<=max_ankle && value.mapped>value.pose &&
               value.mapped<=at && at-value.mapped<hardware_age){
                pending_at=at;pending_seq=seq;pending_pose=value.pose;++candidates;
                return Verdict::wait;
            }
        }
        return observe(seq,value)?Verdict::pass:Verdict::stop;
    }
    bool observe(Ns seq,const PoseXY& value){
        check(phase && seq>consent_seq && !reason,"watch_order");
        ++samples;
        for(int j=0;j<4;++j){
            auto x=value.xy[j][0]-first.xy[j][0];
            auto y=value.xy[j][1]-first.xy[j][1];
            check(std::isfinite(x)&&std::isfinite(y),"watch_nonfinite_difference");
            peak[j]=std::max(peak[j],std::hypot(x,y));
        }
        check(std::isfinite(value.tilt),"watch_nonfinite_tilt");
        tilt=std::max(tilt,std::abs(value.tilt-first.tilt));
        if(peak[2]>max_ankle||peak[3]>max_ankle)reason="planted_ankle_shift";
        else if(peak[0]>max_base)reason="planted_pelvis_shift";
        else if(peak[1]>max_chest)reason="planted_torso_shift";
        else if(tilt>max_tilt)reason="planted_tilt_change";
        if(reason)failed_seq=seq;
        return !reason;
    }
    void dump(std::ostream& f)const{
        f<<"{\"kind\":"<<phase<<",\"origin\":"<<consent_seq<<",\"samples\":"<<samples
         <<",\"stopped_seq\":"<<failed_seq<<",\"peak_mm\":["
         <<peak[0]*1000<<','<<peak[1]*1000<<','<<peak[2]*1000<<','<<peak[3]*1000
         <<"],\"tilt_delta_deg\":"<<tilt*180/M_PI<<",\"reason\":";
        if(reason)f<<'"'<<reason<<'"';else f<<"null";
        f<<",\"raw_ankle_peak_mm\":"<<raw_peak*1000<<",\"common_peak_mm\":"<<common_peak*1000
         <<",\"differential_peak_mm\":"<<difference_peak*1000<<",\"checks\":"<<candidates
         <<",\"confirmed\":"<<confirmed<<",\"last_check\":";
        auto& a=last_check;
        if(!a.seq)f<<"null";
        else f<<"{\"seq\":"<<a.seq<<",\"mapped_ns\":"<<a.stamp<<",\"vio_ns\":"<<a.pose
              <<",\"before_ns\":"<<a.lo<<",\"after_ns\":"<<a.hi<<",\"confirmation_seq\":"<<a.confirmation
              <<",\"raw_mm\":"<<a.raw*1000<<",\"aligned_mm\":"<<(a.aligned<0?-1.:a.aligned*1000)
              <<",\"common_mm\":"<<a.common*1000<<",\"difference_mm\":"<<a.difference*1000
              <<",\"vertical_mm\":"<<a.vertical*1000<<'}';
        f<<'}';
    }
};

struct TerminalBounds {
    static constexpr Ns hold=100,settle=80,lag=6;
    static constexpr double reach=.037, spread=.009, reach_step=.00075, spread_step=.0004;
    Five endpoint{};
    bool latched=false;
    std::array<double,2> peak{},slew{};
    void accepted(const Five& next,Ns index,Ns count){
        if(index==count-settle-hold-1){endpoint=next;latched=true;}
    }
    bool permits(const Five& prev,const Five& next,Ns kind,Ns i,Ns n){
        if(kind!=Raise && kind!=Spread)return false;
        if(n<=settle+hold+35 || i<0 || i>=n || !finite(prev) || !finite(next))return false;
        if(!std::equal(prev.begin(),prev.begin()+48,next.begin()))return false;
        if(i<n-settle-hold)return true;
        if(!latched)return false;
        const double limit=kind==Spread?spread:reach;
        const double rate=kind==Spread?spread_step:reach_step;
        if(i<n-settle-hold+lag || i>=n-hold){
            if(!std::equal(prev.begin(),prev.end(),next.begin()))return false;
        }
        for(int j=0;j<2;++j){
            Vec d{},change{};
            const int p=48+16*j;
            for(int k=0;k<16;++k){
                if(k==3||k==7||k==11)continue;
                if(next[p+k]!=endpoint[p+k])return false;
            }
            for(int k=0;k<3;++k){
                d[k]=next[p+k*4+3]-endpoint[p+k*4+3];
                change[k]=next[p+k*4+3]-prev[p+k*4+3];
            }
            const double size=std::sqrt(squared(d)),step=std::sqrt(squared(change));
            if(size>limit+1.e-9 || step>rate+1.e-9)return false;
            if(kind==Spread){
                double norm=std::hypot(endpoint[0],endpoint[4]);
                if(norm<.5)return false;
                double x=endpoint[0]/norm,y=endpoint[4]/norm;
                if(std::abs(d[0]*x+d[1]*y)>1.e-9 || (j?-1:1)*(d[1]*x-d[0]*y)<-1.e-9)return false;
            }
            peak[j]=std::max(peak[j],size);
            slew[j]=std::max(slew[j],step);
        }
        return true;
    }
    void dump(std::ostream& f)const{
        f<<"{\"max_mm\":["<<peak[0]*1000<<','<<peak[1]*1000<<"],\"max_step_mm\":["
         <<slew[0]*1000<<','<<slew[1]*1000<<"]}";
    }
};
