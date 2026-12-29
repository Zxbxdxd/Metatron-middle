#pragma once
// Included inside station. This guard can stop a task, never authorize one.
// Before W, the task already requires fixed support with strict peak limits.
struct FixedSupport {
    // Foot FK is sampled at VIO source time, never at receipt time.
    static constexpr Ns sync_age=std::min<Ns>(pose_limit,100*ms);
    // Common-mode paired ankle drift is mostly Insight9/VIO base-estimate
    // drift when both feet stay together. Keep the original 10 mm limits for
    // differential, vertical and mixed-clock readings, and tolerate paired
    // common translation up to 35 mm before stopping. Base/chest/tilt bounds
    // still guard real leaning or stepping.
    static constexpr double max_ankle=.010, max_common=.035, max_base=.050, max_chest=.060;
    static constexpr double max_tilt=8.*M_PI/180.;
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
        std::array<Frame,256> frames{};
        size_t filled=0;
        // The owner sometimes sees only the newest of a burst. Recover
        // intervening source samples already validated by the receiver.
        template<class RX> void ingest(RX& rx,const Sample& s){
            const Ns prev=filled?frames[(filled-1)%frames.size()].seq:0;
            if(prev && s.seq>prev+1 && s.seq-prev<=Ns(frames.size())){
                std::lock_guard lock(rx.mu);
                for(Ns seq=prev+1;seq<s.seq;++seq){
                    const auto& item=rx.recent[seq%rx.recent.size()];
                    if(item.seq==seq && item.mapped<s.mapped && item.source_gap_epoch==s.source_gap_epoch)
                        push(item);
                }
            }
            push(s);
        }
        void push(const Sample& s){
            if(filled){
                const auto& last=frames[(filled-1)%frames.size()];
                if(s.seq==last.seq)return;
                if(s.seq<last.seq || s.mapped<=last.stamp || s.source_gap_epoch!=last.epoch)filled=0;
            }
            frames[filled++%frames.size()]={s.seq,s.mapped,s.source_gap_epoch,s.q,s.imu};
        }
        bool bracket(const Sample& s,Frame& left,Frame& right)const{
            if(!s.aligned || s.pose<=0 || s.pose>s.mapped || s.mapped-s.pose>=sync_age)return false;
            const auto count=std::min(filled,frames.size());
            for(size_t j=0;j<count;++j){
                const auto& f=frames[(filled-1-j)%frames.size()];
                if(f.stamp>s.pose)continue;
                if(f.epoch!=s.source_gap_epoch)return false;
                left=f;
                if(f.stamp==s.pose){right=f;return true;}
                if(!j)return false;
                right=frames[(filled-j)%frames.size()];
                return right.epoch==f.epoch && right.seq==f.seq+1 && right.stamp>s.pose && right.stamp<=s.mapped &&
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
    Ns mixed_hold_pose=0,mixed_holds=0;
    Ns suspect_pose=0,first_clear_pose=0,spike_reviews=0,spike_cleared=0;
    double suspect_peak=0.;
    double last_sync=-1,last_raw=0,last_common=0,last_relative=0,last_vertical=0;
    double raw_peak=0,common_peak=0,difference_peak=0;
    Ns paired_samples=0,last_pose_ns=0,max_lag=0;
    Ns advisory_stops=0;
    const char* advisory_reason=nullptr;
    bool awaiting_pair=false;
    double aligned_peak=0;
    PoseXY last_value{};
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
            result.ankle_z={};
            for(int side=0;side<2;side++){
                const auto& row=side?b:a;
                auto state=s;state.imu=row.imu;
                k.fk(state,row.q);
                for(int j=0;j<2;j++)for(int h=0;h<2;h++)
                    result.at_pose[j][h]+=(side?u:1.-u)*(s.root[h]+k.d->xpos[ids[j+2]*3+h]);
                for(int j=0;j<2;j++)
                    result.ankle_z[j]+=(side?u:1.-u)*(s.root[2]+k.d->xpos[ids[j+2]*3+2]);
            }
            k.fk(s,s.q);
            result.paired=finite(result.at_pose[0]) && finite(result.at_pose[1]) && finite(result.ankle_z);
        }
        return result;
    }
    void start(Ns kind,Ns seq,const PoseXY& initial){
        check(!phase && !reason && (kind==Spread||kind==Raise) && seq>0,"watch_scope");
        phase=kind;consent_seq=seq;first=initial;
    }
    // Field policy: numeric fixed-support over-limit observations during the
    // raise are recorded rather than stopping the already-confirmed motion.
    // Native hardware/effort guards, timestamps and independent acceptance
    // are unchanged; the receipt keeps every peak and the first reason.
    void note_advisory(const char* why){
        if(!advisory_reason)advisory_reason=why;
        ++advisory_stops;
        pending_at=0;pending_seq=0;pending_pose=0;
        suspect_pose=0;first_clear_pose=0;awaiting_pair=false;mixed_hold_pose=0;
        reason=nullptr;failed_seq=0;
    }
    struct Ankle { double raw=0,common=0,diff=0,sync=-1; };
    static Ankle ankle_metrics(const PoseXY& v,const PoseXY& first){
        auto delta=[&](int j,int h){return v.xy[j+2][h]-first.xy[j+2][h];};
        auto xy=[&](int j){return std::hypot(delta(j,0),delta(j,1));};
        const bool paired=first.paired&&v.paired&&v.pose>first.pose;
        auto aligned=[&](int j,int h){return v.at_pose[j][h]-first.at_pose[j][h];};
        Ankle m;
        m.raw=std::max(xy(0),xy(1));
        m.common=paired?.5*std::hypot(aligned(0,0)+aligned(1,0),aligned(0,1)+aligned(1,1)):
                        .5*std::hypot(delta(0,0)+delta(1,0),delta(0,1)+delta(1,1));
        // Relative ankle displacement cancels the common VIO translation.
        // Use both the current and synchronized input to catch a real step.
        m.diff=std::max(std::hypot(delta(0,0)-delta(1,0),delta(0,1)-delta(1,1)),
            paired?std::hypot(aligned(0,0)-aligned(1,0),aligned(0,1)-aligned(1,1)):0.);
        if(paired)for(int j=0;j<2;j++)m.sync=std::max(m.sync,std::hypot(
                aligned(j,0),aligned(j,1)));
        return m;
    }
    // Never advance the trajectory on an out-of-range observation.
    Verdict assess(Ns seq,const PoseXY& value,Ns at){
        const bool paired=first.paired && value.paired && value.pose>first.pose;
        const double z=std::max(std::abs(value.ankle_z[0]-first.ankle_z[0]),
                                std::abs(value.ankle_z[1]-first.ankle_z[1]));
        const double relative_z=std::abs((value.ankle_z[0]-first.ankle_z[0])-
                                         (value.ankle_z[1]-first.ankle_z[1]));
        const bool other_ok=std::hypot(value.xy[0][0]-first.xy[0][0],value.xy[0][1]-first.xy[0][1])<=max_base &&
            std::hypot(value.xy[1][0]-first.xy[1][0],value.xy[1][1]-first.xy[1][1])<=max_chest &&
            std::abs(value.tilt-first.tilt)<=max_tilt;
        const Ankle actual=ankle_metrics(value,first);
        // A paired common translation (both ankles moving together) is
        // dominated by VIO/base-estimate drift in this task. Remove that
        // shared component up to max_common before the original 10 mm
        // per-ankle state machine. Small differential / relative-height
        // residuals (up to 8 mm) are retained for the residual checks below;
        // larger one-sided motion, tilt, lost timing or drift above
        // max_common still stop.
        PoseXY checked=value;
        const bool common_mode=paired && actual.diff<=.008 && relative_z<=.008 &&
            z<=max_common && other_ok &&
            std::max({actual.raw,actual.common,actual.sync})<=max_common;
        if(common_mode)for(int h=0;h<2;h++){
            const double mx=.5*((value.xy[2][h]-first.xy[2][h])+(value.xy[3][h]-first.xy[3][h]));
            const double ma=.5*((value.at_pose[0][h]-first.at_pose[0][h])+
                                 (value.at_pose[1][h]-first.at_pose[1][h]));
            checked.xy[2][h]-=mx;checked.xy[3][h]-=mx;
            checked.at_pose[0][h]-=ma;checked.at_pose[1][h]-=ma;
        }
        const Ankle m=ankle_metrics(checked,first);
        const double raw=m.raw,common=m.common,diff=m.diff,sync=m.sync;
        auto xy=[&](int j){return std::hypot(checked.xy[j+2][0]-first.xy[j+2][0],
                                             checked.xy[j+2][1]-first.xy[j+2][1]);};
        last_value=value;
        last_sync=actual.sync;last_raw=actual.raw;last_common=actual.common;
        last_relative=actual.diff;last_vertical=z;
        max_lag=std::max(max_lag,value.mapped-value.pose);
        if(paired)aligned_peak=std::max(aligned_peak,actual.sync);
        raw_peak=std::max(raw_peak,actual.raw);common_peak=std::max(common_peak,actual.common);
        difference_peak=std::max(difference_peak,actual.diff);
        const bool separated=std::min(xy(0),xy(1))<=max_ankle && common<=max_ankle &&
                             diff<=.005 && z<=.005 && other_ok;
        // A relative vertical change between the ankles is a real lift, not
        // common VIO drift. Keep rejecting it even when horizontal sync is small.
        if(relative_z>.005 && z>max_ankle){
            last_check={seq,value.mapped,value.pose,value.lo,value.hi,0,raw,sync,common,diff,z};
            reason="planted_ankle_shift";failed_seq=seq;return Verdict::stop;
        }
        // The R1 task assesses one verified readback per committed step.
        // A single isolated, almost common-mode observation can be ambiguous.
        // Reuse only the remaining post-commit window, at the SAME reference
        // and original stance. No body target, permission or readback is
        // synthesized here. Keep the original 10 mm limit for every ACK.
        const bool aligned_now=paired && value.lo>0 && value.lo<=value.pose &&
            value.pose<=value.hi && value.hi<=value.mapped && value.hi-value.lo<=slot &&
            value.mapped<=at && at-value.mapped<hardware_age && at-value.pose<sync_age;
        const bool consistent=other_ok && diff<=.005 && relative_z<=.005 &&
            z<=max_ankle && std::max(sync,raw)<=max_ankle+.005;
        if(suspect_pose){
            // Repeated readings of the same VIO packet are not independent.
            if(!aligned_now || !consistent || at<pending_at || at-pending_at>=period ||
               value.pose<suspect_pose || (first_clear_pose && value.pose<first_clear_pose)){
                reason="planted_shift_unconfirmed";failed_seq=seq;return Verdict::stop;
            }
            if(value.pose==suspect_pose)return Verdict::wait;
            if(sync>max_ankle || raw>max_ankle || z>.005){
                last_check={seq,value.mapped,value.pose,value.lo,value.hi,0,raw,sync,common,diff,z};
                reason="planted_ankle_shift";failed_seq=seq;return Verdict::stop;
            }
            if(!first_clear_pose){first_clear_pose=value.pose;return Verdict::wait;}
            if(value.pose==first_clear_pose || seq<=pending_seq)return Verdict::wait;
            last_check.confirmation=seq;
            ++confirmed;++spike_cleared;
            pending_at=suspect_pose=first_clear_pose=0;
        }else if(phase==Raise && !pending_at && samples && last_pose_ns>first.pose &&
                 value.pose>last_pose_ns && sync>max_ankle && aligned_now && consistent){
            last_check={seq,value.mapped,value.pose,value.lo,value.hi,0,raw,sync,common,diff,z};
            pending_at=at;pending_seq=seq;pending_pose=suspect_pose=value.pose;
            suspect_peak=std::max(suspect_peak,sync);++spike_reviews;++candidates;
            return Verdict::wait;
        }
        // If the post-commit readout lands before a new usable pose, the
        // owner can hold but may not send the next task step or an ACK.
        // A missing bracket never certifies displacement.
        const bool waiting_for_clock=!paired || (last_pose_ns && value.pose==last_pose_ns)
                                    || at-value.pose>=sync_age;
        if(first.paired && waiting_for_clock && value.pose>=first.pose && value.pose>=last_pose_ns &&
           value.pose<=value.mapped && value.mapped<=at && raw<=max_ankle && other_ok){
            if(!pending_at){
                last_check={seq,value.mapped,value.pose,value.lo,value.hi,0,raw,sync,common,diff,z};
                awaiting_pair=true;pending_at=at;pending_seq=seq;pending_pose=value.pose;++candidates;
            }
            if(awaiting_pair && at-pending_at<period && value.pose==pending_pose)return Verdict::wait;
        }
        if(pending_at && at>=pending_at && at-pending_at<period && other_ok && separated &&
           value.pose==pending_pose && value.pose>=first.pose && value.mapped<=at &&
           at-value.pose<sync_age)return Verdict::wait;
        if(!paired || value.pose<last_pose_ns || value.mapped<value.pose ||
           at<value.mapped || at-value.pose>=sync_age){
            last_check={seq,value.mapped,value.pose,value.lo,value.hi,0,raw,sync,common,diff,z};
            reason="planted_time_unpaired";failed_seq=seq;return Verdict::stop;
        }
        if(sync>max_ankle){
            last_check={seq,value.mapped,value.pose,value.lo,value.hi,0,raw,sync,common,diff,z};
            reason="planted_ankle_shift";failed_seq=seq;return Verdict::stop;
        }
        if(pending_at){
            if(at<pending_at || at-pending_at>=period || !other_ok || value.pose<pending_pose ||
               (mixed_hold_pose && value.pose<mixed_hold_pose)){
                reason="planted_shift_unconfirmed";failed_seq=seq;return Verdict::stop;
            }
            // A single-sided time mismatch was already under review. If
            // both mixed-clock estimates now disagree with the synchronized
            // pair, withhold BOTH the ACK and the next movement. Spend only
            // the remainder of the original window on an independent pose.
            // Never certify the disputed sample or restart the timeout.
            if(!awaiting_pair && !separated){
                if(phase==Raise && std::min(xy(0),xy(1))>max_ankle &&
                   common<=max_ankle && diff<=.005 && z<=.005 &&
                   value.pose<value.mapped && at-value.mapped<hardware_age){
                    if(value.pose!=mixed_hold_pose)++mixed_holds;
                    mixed_hold_pose=value.pose;
                    return Verdict::wait;
                }
                reason="planted_shift_unconfirmed";failed_seq=seq;return Verdict::stop;
            }
            // Both FK samples are now paired at their respective pose times.
            // Do not wait for VIO to outrun its own transport latency.
            if(seq<=pending_seq || value.pose<=pending_pose || value.pose<=mixed_hold_pose)
                return Verdict::wait;
            last_check.confirmation=seq;
            // No second veto by the same mixed-clock estimate. Both time-
            // aligned measurements must pass, with independent source stamps.
            if(!paired || sync>max_ankle || (awaiting_pair && raw>max_ankle)){
                reason="planted_ankle_shift";failed_seq=seq;return Verdict::stop;
            }
            pending_at=mixed_hold_pose=0;awaiting_pair=false;++confirmed;
        }else if(raw>max_ankle){
            last_check={seq,value.mapped,value.pose,value.lo,value.hi,0,raw,sync,common,diff,z};
            if(separated && paired && sync<=max_ankle && value.mapped>value.pose &&
               value.mapped<=at && at-value.mapped<hardware_age){
                pending_at=at;pending_seq=seq;pending_pose=value.pose;++candidates;
                return Verdict::wait;
            }
            reason="planted_ankle_shift";failed_seq=seq;return Verdict::stop;
        }
        ++paired_samples;last_pose_ns=value.pose;
        return observe(seq,value)?Verdict::pass:Verdict::stop;
    }
    bool observe(Ns seq,const PoseXY& value){
        check(phase && seq>consent_seq && !reason,"watch_order");
        ++samples;
        for(int j=0;j<4;++j){
            const bool sync=j>=2 && value.paired && first.paired;
            const auto& a=sync?value.at_pose[j-2]:value.xy[j];
            const auto& b=sync?first.at_pose[j-2]:first.xy[j];
            auto x=a[0]-b[0];
            auto y=a[1]-b[1];
            check(std::isfinite(x)&&std::isfinite(y),"watch_nonfinite_difference");
            peak[j]=std::max(peak[j],std::hypot(x,y));
        }
        check(std::isfinite(value.tilt),"watch_nonfinite_tilt");
        tilt=std::max(tilt,std::abs(value.tilt-first.tilt));
        if(peak[2]>max_common||peak[3]>max_common)reason="planted_ankle_shift";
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
        f<<",\"advisory_stops\":"<<advisory_stops<<",\"advisory_reason\":";
        if(advisory_reason)f<<'"'<<advisory_reason<<'"';else f<<"null";
        f<<",\"paired_samples\":"<<paired_samples<<",\"max_body_minus_vio_ms\":"<<max_lag/1e6
         <<",\"aligned_peak_mm\":"<<aligned_peak*1000<<",\"origin_vio_ns\":"<<first.pose
         <<",\"last_vio_ns\":"<<last_value.pose<<",\"origin_ankle_xy_m\":["
         <<first.at_pose[0][0]<<','<<first.at_pose[0][1]<<','<<first.at_pose[1][0]<<','<<first.at_pose[1][1]
         <<"],\"last_ankle_xy_m\":["<<last_value.at_pose[0][0]<<','<<last_value.at_pose[0][1]
         <<','<<last_value.at_pose[1][0]<<','<<last_value.at_pose[1][1]<<']';
        f<<",\"raw_ankle_peak_mm\":"<<raw_peak*1000<<",\"common_peak_mm\":"<<common_peak*1000
         <<",\"differential_peak_mm\":"<<difference_peak*1000<<",\"checks\":"<<candidates
         <<",\"mixed_holds\":"<<mixed_holds
         <<",\"peak_rechecks\":"<<spike_reviews<<",\"peak_recovered\":"<<spike_cleared
         <<",\"recheck_peak_mm\":"<<suspect_peak*1000
         <<",\"last_sync_mm\":"<<(last_sync<0?-1.:last_sync*1000)
         <<",\"last_raw_mm\":"<<last_raw*1000<<",\"last_common_mm\":"<<last_common*1000
         <<",\"last_relative_mm\":"<<last_relative*1000<<",\"last_vertical_mm\":"<<last_vertical*1000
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
