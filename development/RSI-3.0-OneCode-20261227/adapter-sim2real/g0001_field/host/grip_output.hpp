#pragma once
// Included in the TX translation unit only, after Output and Metrics.
// A site driver must own an independent, time-paired, load/registration
// stream and plan-specific physical consent. No such device is registered at
// this installation. Neither --rig nor an IPC flag can construct this driver.
struct MeasuredGripSite {
    virtual ~MeasuredGripSite()=default;
    virtual GripPermit consume_permission(const Sample& last)=0;
    virtual SupportWindow paired_load(const Sample& sample)=0;
    virtual bool authorized(const GripPermit&,const Sample& latest,Ns time)=0;
    virtual bool revo_holding(const Hands& last,const Sample& latest,Ns time)=0;
};

class RevoPair {
    MeasuredGripSite& site;
    GripOrder order;
    GripPermit permit;
    Bus& bus;
    Metrics& metrics;
    std::ofstream ledger;
    std::unique_ptr<Output<Hand>> left,right;
    bool has_digits=false;
    Hands digits{};
    bool permission(const Sample& f,Ns t){
        return t>=f.mapped && t-f.mapped<slot && f.good(t) && !bus.rx.bad &&
            bus.exclusive && site.authorized(permit,f,t) && site.paired_load(f).valid(f.seq,t);
    }
public:
    RevoPair(MeasuredGripSite& source,Bus& b,Metrics& m,dds::pub::Publisher& pub,
             const Sample& anchor,const std::filesystem::path& dir):
        site(source),bus(b),metrics(m),ledger(dir/"fingers.bin",std::ios::binary){
        check(ledger && !metrics.grasp && !metrics.frozen && metrics.completed &&
              bus.latched && bus.exclusive,"no_standing_custody");
        permit=site.consume_permission(anchor);
        const Ns t=now();
        check(permission(anchor,t) && !bus.gl.registered && !bus.gr.registered,"grip_site_not_verified");
        order.approve(permit,site.paired_load(anchor),t,anchor.seq);
        left=std::make_unique<Output<Hand>>(bus.gl,pub);
        right=std::make_unique<Output<Hand>>(bus.gr,pub);
        metrics.grasp=true;
    }
    const Hands* prior()const{return has_digits?&digits:nullptr;}
    void observe(const Sample& s){
        auto t=now();
        check(permission(s,t),"lost_grip_interlock");
        if(order.holding()||(order.locked() && has_digits))
            check(site.revo_holding(digits,s,t),"no_native_hand_hold");
    }
    void before(const Batch& p,const Sample& basis){
        check(!metrics.frozen && !metrics.shutdown && !metrics.unknown &&
              left->linked() && right->linked() && !order.locked() && !order.holding(),
              "grip_unavailable");
        check(basis.seq==p.seq && basis.good(basis.ready) && basis.ready-basis.mapped<slot,
              "unpaired_grip_proposal");
        // The basis is the immutable policy input. The separate live gate is
        // rechecked on every send, after each return, and during native hold.
        check(site.authorized(permit,basis,now()) && (has_digits || now()<permit.expires),"invalid_grip_grant");
        order.begin(p,basis,site.paired_load(basis),basis.ready);
    }
    void submit(const Batch& batch,const Sample& basis,const Sample& fresh,Ns due,Ack& ack){
        check(batch.phase && ack.accepted==3 && !ack.fault && fresh.mode==basis.mode,"grip_body_not_started");
        auto valid=[&](Ns t){
            bus.ownership();
            const auto actual=std::max(t,now());
            return !quitting && !metrics.frozen && !metrics.shutdown && permission(fresh,actual) &&
                left->linked() && right->linked() && actual>=due && actual<due+slot &&
                actual-basis.mapped<period && actual-std::min(basis.hand[0],basis.hand[1])<hand_limit &&
                actual-basis.pose<pose_limit && (has_digits||actual<permit.expires);
        };
        auto write=[&](int side,const Hand& h){
            metrics.unknown=true;
            ++metrics.hand_attempts;
            if(side==0){left->writer.write(h);++metrics.ld;}
            else{right->writer.write(h);++metrics.rd;}
        };
        auto save=[&](const HandTrace& item){
            ledger.write(reinterpret_cast<const char*>(&item),sizeof(item));
            check(bool(ledger),"hand_trace_failure");
        };
        try{
            order.pair(batch,ack,valid,write,save);
        }catch(...){
            metrics.unknown=true;
            ack.fault=1;
            throw;
        }
        metrics.unknown=false;
    }
    void finish(const Batch& batch,const Ack& ack){
        order.finish(ack);
        digits=batch.hand;
        has_digits=true;
    }
    void freeze(){order.stop();}
};

