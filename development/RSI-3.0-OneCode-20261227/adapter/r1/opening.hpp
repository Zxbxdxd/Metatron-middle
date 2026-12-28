#pragma once
// Included inside station. No body writer, task token or release authority.
struct Opening {
    bool enabled=false,started=false,verified=false,unknown=false,prepared=false;
    bool already_open=false,drive_needed=false;
    struct Observation{
        Ns seq,left,right;
        Hands q;
    };
    std::vector<Observation> observed;
    static constexpr Ns observe_for=200*ms;
    static constexpr double open_limit=.08;
    struct Step{
        Ns seq=0,hand[2]{},begin[2]{},finish[2]{};
        Hands measured{},command{};
    };
    std::vector<Step> trace;
    Ns attempted=0,returned=0,pairs=0,first_ns=0,last_ns=0,checked_ns=0,started_ns=0;
    Ns quiet_since=0,last_pair_time=0,next=0;
    Ns paused=0,paused_seq=0,waits=0,longest_wait=0,invalid_mask=0;
    std::array<Ns,2> seen{};
    Hands initial{},target{},end{};
    static bool open(const Sample& s){
        return finite(s.fingers) && std::all_of(s.fingers.begin(),s.fingers.end(),
                    [](double v){return v>=0. && v<=open_limit;});
    }
    // Decide from a continuous, bilateral, read-only interval. No writer
    // is required. A new sample on only one side cannot advance the interval.
    void inspect(const Sample& s,Ns t,bool still){
        check(enabled && !started && !verified && !drive_needed && !attempted && !unknown,
              "opening_probe_scope");
        if(!still || !s.good(t,reserve)){observed.clear();return;}
        check(finite(s.fingers) && finite(s.rates) && finite(s.current),"opening_probe_feedback");
        for(double q:s.fingers)check(q>=0 && q<=1,"opening_range");
        if(!observed.empty()){
            const auto& last=observed.back();
            check(s.seq>=last.seq && s.hand[0]>=last.left && s.hand[1]>=last.right,
                  "opening_probe_order");
            if(s.hand[0]-last.left>=hand_limit || s.hand[1]-last.right>=hand_limit)
                observed.clear();
            else if(s.seq==last.seq || s.hand[0]==last.left || s.hand[1]==last.right){
                // Do not let an out-of-range unilateral sample hide inside
                // an otherwise continuous open interval.
                if(open(s)!=(*std::max_element(last.q.begin(),last.q.end())<=open_limit))
                    observed.clear();
                return;
            }
        }
        if(!observed.empty()){
            const auto& first=observed.front();
            bool reset=open(s)!=(*std::max_element(first.q.begin(),first.q.end())<=open_limit);
            for(int i=0;i<12;++i)reset|=std::abs(s.fingers[i]-first.q[i])>open_limit;
            if(reset)observed.clear();
        }
        check(observed.size()<512,"opening_probe_overflow");
        observed.push_back({s.seq,s.hand[0],s.hand[1],s.fingers});
        const auto& first=observed.front();
        if(std::min(s.hand[0],s.hand[1])-std::max(first.left,first.right)<observe_for)return;
        if(open(s)){
            initial=first.q;end=s.fingers;
            already_open=verified=true;
            checked_ns=t;
            return;
        }
        // A persistent bend must be on the same joint, not alternating
        // transient peaks. Never infer a drive request from missing data.
        for(int i=0;i<12;++i)
            if(std::all_of(observed.begin(),observed.end(),[&](const auto& r){return r.q[i]>open_limit;})){
                drive_needed=true;return;
            }
        observed.clear();
    }
    void start(const Sample& s,Ns t){
        check(enabled && drive_needed && !observed.empty() && !already_open && !open(s) &&
              !started && !verified && !attempted && !unknown &&
              s.good(t,reserve) && finite(s.fingers),"opening_start");
        for(int i=0;i<12;++i)
            check(std::abs(s.fingers[i]-observed.back().q[i])<=open_limit,"opening_position_changed");
        for(double q:s.fingers)check(q>=0 && q<=1,"opening_range");
        trace.reserve(501);
        initial=target=s.fingers;
        started_ns=next=t;started=true;
    }
    // Advance only on two newer hand samples, no open-loop catch-up.
    bool advance(const Sample& s,Ns t){
        check(enabled && started && !prepared && !verified && !unknown && attempted==2*pairs && returned==attempted,
              "opening_not_available");
        check(t>=started_ns && t-started_ns<10'000*ms,"opening_feedback_timeout");
        // No 29-axis output or policy clock exists here. A stale local body
        // sample can only inhibit output. Never dispatch on the stale sample,
        // catch up an elapsed step, or resume after an uncertain hand write.
        const Ns mask=s.invalid(t);
        if(mask)invalid_mask=mask;
        check((mask==0 || mask==4) && s.seq>0 && s.mapped>0 && finite(s.fingers) &&
              finite(s.rates) && finite(s.current),"opening_feedback_lost");
        if(mask==4 && !paused){
            paused=t;paused_seq=s.seq;++waits;
            quiet_since=last_pair_time=0;
        }
        if(paused){
            check(t-paused<hand_limit && t-s.mapped<period,"opening_resync_timeout");
            if(!s.good(t,reserve) || s.seq<=paused_seq || s.mapped<=paused ||
               std::min(s.hand[0],s.hand[1])<=paused)return false;
            longest_wait=std::max(longest_wait,t-paused);
            paused=paused_seq=0;
        }
        if(t<next || !s.good(t,reserve))return false;
        if(s.hand[0]<=seen[0] || s.hand[1]<=seen[1] || std::min(s.hand[0],s.hand[1])<=last_ns)
            return false;
        seen={s.hand[0],s.hand[1]};
        end=s.fingers;
        double lag=0;
        for(int i=0;i<12;++i){
            check(end[i]>=0 && end[i]<=1,"opening_range");
            check(std::abs(end[i]-target[i])<=.08,"opening_unexpected_motion");
            if(target[i]>0.)lag=std::max(lag,end[i]-target[i]);
        }
        if(pairs && *std::max_element(target.begin(),target.end())==0.){
            const Ns stamp=std::min(seen[0],seen[1]);
            if(!open(s) || stamp-last_pair_time>hand_limit)quiet_since=0;
            if(open(s) && !quiet_since)quiet_since=stamp;
            last_pair_time=stamp;
            if(quiet_since && stamp-quiet_since>=observe_for){
                verified=true;
                checked_ns=t;
            }
            return false;
        }
        if(lag>.045){
            check(!last_ns || t-last_ns<600*ms,"opening_following_stalled");
            return false;
        }
        for(int i=0;i<12;++i)
            target[i]=std::max(0.,std::min(end[i],target[i]-.004));
        prepared=true;
        return true;
    }
    template<class Check,class Write,class Now>
    void pair(const Sample& s,Check validate,Write dispatch,Now time){
        check(enabled && started && prepared && !verified && !unknown && pairs*2==attempted &&
              returned==attempted && seen[0]==s.hand[0] && seen[1]==s.hand[1] &&
              end==s.fingers && next<=time() && trace.size()<501,"opening_pair_scope");
        prepared=false;
        for(int i=0;i<12;++i)check(target[i]>=0. && target[i]<=s.fingers[i],"opening_direction");
        auto& row=trace.emplace_back();
        row.seq=s.seq;row.measured=end;row.command=target;
        row.hand[0]=seen[0];row.hand[1]=seen[1];
        const auto begin=time();
        for(int side=0;side<2;++side){
            validate();
            const Ns t=time();
            check(s.good(t,reserve) && t-begin<slot,"opening_dispatch_late");
            if(!attempted)first_ns=t;
            unknown=true;
            ++attempted;
            row.begin[side]=t;
            dispatch(side,target);
            row.finish[side]=last_ns=time();
            ++returned;
            check(s.good(last_ns) && last_ns-begin<slot,"opening_return_late");
            unknown=false;
        }
        ++pairs;
        next=last_ns+period;
    }
    void save(std::ostream& f)const{
        auto values=[&](const Hands& v){
            f<<'[';for(int j=0;j<12;++j){if(j)f<<',';f<<v[j];}f<<']';
        };
        f<<"{\"enabled\":"<<enabled<<",\"verified\":"<<verified<<",\"unknown\":"<<unknown
         <<",\"already_open\":"<<already_open<<",\"drive_needed\":"<<drive_needed
         <<",\"resyncs\":"<<waits<<",\"max_resync_ns\":"<<longest_wait
         <<",\"pending_resync_ns\":"<<paused<<",\"last_invalid_mask\":"<<invalid_mask
         <<",\"attempted\":"<<attempted<<",\"returned\":"<<returned<<",\"pairs\":"<<pairs
         <<",\"first_ns\":"<<first_ns<<",\"last_ns\":"<<last_ns<<",\"checked_ns\":"<<checked_ns
         <<",\"start\":";values(initial);f<<",\"end\":";values(end);f<<",\"target\":";values(target);
        f<<",\"observation\":[";
        for(size_t i=0;i<observed.size();++i){
            const auto& sample=observed[i];
            if(i)f<<',';
            f<<"{\"seq\":"<<sample.seq<<",\"hand_ns\":["<<sample.left<<','<<sample.right<<"],\"q\":";
            values(sample.q);f<<'}';
        }
        f<<"],\"trace\":[";
        for(size_t i=0;i<trace.size();++i){
            const auto& row=trace[i];
            if(i)f<<',';
            f<<"{\"seq\":"<<row.seq<<",\"hand_ns\":["<<row.hand[0]<<','<<row.hand[1]
             <<"],\"begin_ns\":["<<row.begin[0]<<','<<row.begin[1]
             <<"],\"end_ns\":["<<row.finish[0]<<','<<row.finish[1]<<"],\"measured\":";
            values(row.measured);f<<",\"target\":";values(row.command);f<<'}';
        }
        f<<"]}";
    }
};
