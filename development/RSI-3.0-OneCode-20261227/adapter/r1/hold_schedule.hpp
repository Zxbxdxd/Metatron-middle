#pragma once
// This gate is solely for *additional* transmissions of an already committed
// position. It cannot drive the robot, authorize a proposal, age a timestamp,
// amend a controller history, reissue an attempted write or extend a deadline.
namespace station {
struct HoldSchedule {
    Ns delayed_seq=0, delayed_after=0, disturbed_until=0, observed_until=0;
    Ns delayed=0, post_gap=0, fresh_after_defer=0, small_window=0, prior_slot=0;
    Ns drain_until=0, drain_windows=0;
    static constexpr Ns normal_room=slot+reserve;       // another 2.5 ms slot + reserve
    static constexpr Ns recovery_room=hardware_age-hardware_age/4;
    static constexpr Ns recovery_span=3*period;
    static constexpr Ns observe_span=50*period; // one second after an abnormally long return interval
    void returned(Ns previous,Ns at){
        if(previous && at-previous>=hardware_age){
            disturbed_until=at+recovery_span;
            observed_until=at+observe_span;
        }
        delayed_seq=delayed_after=drain_until=0;
    }
    bool ready(const R2Clock& c,const Sample& sample,Ns last_seq,Ns at){
        if(!c.hold_due(at) || sample.seq<=last_seq ||
           !FeedbackBudget::can_submit(sample,sample,at,c.stop()))return false;
        // The first sequence change after a receive stall can itself be
        // almost eight milliseconds old. Allow a single bounded drain of
        // that burst instead of spending the remaining margin on a repeat.
        // This is a poll decision only. New policy replies, H/X, ownership,
        // input freshness and both watchdogs remain active on every poll.
        if(sample.ready-sample.mapped>hardware_age-normal_room &&
           c.stop()-at>normal_room+reserve){
            if(!drain_until){drain_until=at+reserve;++drain_windows;}
            if(at<drain_until)return false;
        }
        if(delayed_seq && c.last_sent==delayed_after){
            if(sample.seq<=delayed_seq)return false;
            ++fresh_after_defer;
            return true;
        }
        const bool recovering=at<disturbed_until;
        const Ns slack=FeedbackBudget::until(sample,sample,c.stop())-at;
        const Ns preferred=recovering ? recovery_room : normal_room;
        // The last committed position remains active. If this reading was
        // already in the queue before the nominal hold, prefer the next
        // measurement to spending the final submission reserve on queue time.
        const bool queued=at<observed_until && sample.ready<c.next_write && at-sample.ready>=reserve;
        // A newer sample is preferred only once per interval. Leave the
        // original clock in charge when the motor or policy deadline is near.
        if((queued || slack<preferred) && at-c.last_sent<2*slot && c.stop()-at>hardware_age+slot){
            delayed_seq=sample.seq;
            delayed_after=c.last_sent;
            ++delayed;
            if(recovering && slack<preferred)++post_gap;
            else if(slack<preferred)++small_window;
            else ++prior_slot;
            return false;
        }
        return true;
    }
};
} // namespace station

