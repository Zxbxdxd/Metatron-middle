#pragma once
// Scheduling only. No proposal, timestamp, controller history or deadline
// changes here. A started inference is never rebound to a different sample.
namespace station {
struct InputSchedule {
    Ns since=0,seq=0,windows=0,drained=0,max_age=0,max_selected=0;
    // A burst can expose its oldest packet first. Before creating the one
    // outstanding forecast, give the receiver up to the existing 0.5 ms
    // reserve to drain it. Do not block the owner or restart the window.
    bool ready(const R2Clock& c,const Sample& s,Ns at){
        if(!FeedbackBudget::can_start(s,at))return false;
        const Ns age=at-s.mapped;
        max_age=std::max(max_age,age);
        if(c.accepted && age>slot && c.stop()-at>slot+reserve){
            if(!since){since=at;seq=s.seq;++windows;}
            if(at-since<reserve)return false;
        }
        if(since && s.seq>seq && age<=slot)++drained;
        since=seq=0;
        max_selected=std::max(max_selected,age);
        return true;
    }
};

struct HoldSchedule {
    Ns delayed_seq=0, delayed_after=0, disturbed_until=0, observed_until=0;
    Ns delayed=0, post_gap=0, fresh_after_defer=0, small_window=0, prior_slot=0;
    Ns drain_until=0, drain_windows=0;
    Ns coalesced_after=0, coalesced=0, priority=0, yielded_seq=0;
    static constexpr Ns normal_room=slot+reserve;       // another 2.5 ms slot + reserve
    static constexpr Ns recovery_room=hardware_age-hardware_age/4;
    static constexpr Ns recovery_span=3*period;
    static constexpr Ns observe_span=50*period; // one second after an abnormally long return interval
    void returned(Ns previous,Ns at){
        if(previous && at-previous>=hardware_age){
            disturbed_until=at+recovery_span;
            observed_until=at+observe_span;
        }
        delayed_seq=delayed_after=drain_until=coalesced_after=yielded_seq=0;
    }
    bool ready(const R2Clock& c,const Sample& sample,Ns last_seq,Ns at,bool request_open=false){
        if(!c.hold_due(at) || sample.seq<=last_seq ||
           !FeedbackBudget::can_submit_hold(sample,sample,at,c.stop()))return false;
        // During a receive disturbance, don't start a blocking duplicate
        // just before a new input is due. Give the owner a chance to start
        // the forecast first. Bound this by the last *actual* motor return,
        // even if a hand or a pose stream never becomes ready.
        if(request_open && at<disturbed_until && c.next_sample<=at+slot &&
           at-c.last_sent>=2*slot && at-c.last_sent<3*slot && c.stop()-at>hardware_age+slot+reserve){
            if(!yielded_seq)++priority;
            yielded_seq=sample.seq;
            return false;
        }
        if(yielded_seq && sample.seq<=yielded_seq && c.stop()-at>hardware_age)return false;
        // Immediately following an abnormal return interval, merge the
        // first two optional repeat opportunities. Never call a synchronous
        // writer to send an unchanged target while the link is draining.
        // No sleep: every poll can process a real proposal, withdrawal,
        // fresh state or exit. Bound by the previous return, not by arrivals.
        // Do not spend the last motor/policy budget on this preference.
        if(at<disturbed_until && at-c.last_sent<2*slot &&
           c.stop()-c.last_sent>hardware_age+2*slot+reserve){
            if(coalesced_after!=c.last_sent){
                coalesced_after=c.last_sent;++coalesced;
            }
            return false;
        }
        // The first sequence change after a receive stall can itself be
        // almost eight milliseconds old. Allow a single bounded drain of
        // that burst instead of spending the remaining margin on a repeat.
        // This is a poll decision only. New policy replies, H/X, ownership,
        // input freshness and both watchdogs remain active on every poll.
        if((sample.ready-sample.mapped>hardware_age-normal_room ||
            (drain_until && at-sample.mapped>slot)) &&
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

