#pragma once
// Shared camera time association. No file I/O under the receiver mutex.
// No hardware control. Image device time is not Unix time. Use the same
// monotonic anchor as the VIO stream, retaining its delay uncertainty.
static std::pair<Sample,Ns> associate(Feedback& rx,const std::array<Ns,6>& stamps,
                                      Ns earliest,const fs::path& out){
    std::unique_lock lock(rx.mu);
    if(rx.bad)std::rethrow_exception(rx.cause);
    auto [raw_r,raw_d,wall,mono,r,d]=stamps;
    check(rx.vio.commissioned && raw_r>0 && raw_d>0 && std::abs((wall-mono)-rx.vio.epoch)<5*ms &&
          std::abs(raw_r-raw_d)<250*ms && std::max(r,d)<=mono && mono-std::min(r,d)<250*ms,
          "exposure_clock_mismatch");
    const Ns tr=r+rx.vio.best,td=d+rx.vio.best;
    const Ns first=std::min(tr,td);
    const Ns last=std::max(tr,td);
    check(first>=earliest && now()>=last && now()-first<250*ms,"exposure_not_current");
    auto at=[&](Ns t){
        for(Ns j=rx.previous;j>0 && rx.previous-j<Ns(rx.recent.size());--j){
            const auto& s=rx.recent[j%rx.recent.size()];
            if(s.seq!=j || s.mapped>t)continue;
            check(s.aligned && s.mapped>=earliest && t-s.mapped<slot && s.pose>0 && s.pose<=t &&
                  t-s.pose<pose_limit && std::max(s.hand[0],s.hand[1])<=t &&
                  t-std::min(s.hand[0],s.hand[1])<hand_limit && s.ready>=s.arrival &&
                  s.ready<=now(),"missing_feedback_at_image");
            return s;
        }
        throw std::runtime_error("no_recent_feedback");
    };
    const auto a=at(first),b=at(last);
    check(b.seq>=a.seq,"feedback_order");
    double q=0,root=0,angle=0;
    for(Ns j=a.seq;j<=b.seq;++j){
        const auto& s=rx.recent[j%rx.recent.size()];
        check(s.seq==j && s.mode==a.mode && s.source_gap_epoch==a.source_gap_epoch,"pose_gap");
        double dist=0,dot=0;
        for(int k=0;k<29;k++)q=std::max(q,std::abs(a.q[k]-s.q[k]));
        for(int k=0;k<3;k++)dist+=std::pow(s.root[k]-a.root[k],2);
        for(int k=0;k<4;k++)dot+=s.imu[k]*a.imu[k];
        root=std::max(root,std::sqrt(dist));
        angle=std::max(angle,2*std::acos(std::clamp(std::abs(dot),0.,1.)));
    }
    lock.unlock();
    std::ofstream report(out/"exposure-window.json");
    report<<std::setprecision(12)<<"{\"rgb_mapped_ns\":"<<tr<<",\"depth_mapped_ns\":"<<td
          <<",\"first_seq\":"<<a.seq<<",\"last_seq\":"<<b.seq<<",\"peak_joint_change_rad\":"<<q
          <<",\"peak_base_change_m\":"<<root<<",\"peak_base_rotation_rad\":"<<angle<<"}\n";
    report.close();check(bool(report),"window_receipt_failed");
    return {tr==first?a:b,tr};
}

