#pragma once
// Identical synchronous path for the real writer and the data-only fault injector.
// No store or transport is invoked before both checks. Once entered, the
// transport can only return on time or raise an error with uncertain delivery.
namespace station {
struct CheckedWrite {
    template<class Time,class Healthy,class Send,class Record>
    static bool run(chair1::SubmissionReview& window,const Sample& basis,const Sample& current,
                    Ns previous,Ns stop,CallEvent& event,Time time,Healthy healthy,Send send,Record record,
                    bool hold=false){
        struct NoDispatch {};
        event.limit=hold?FeedbackBudget::hold_until(current,stop):FeedbackBudget::until(basis,current,stop);
        if(!(hold?FeedbackBudget::can_submit_hold(basis,current,time(),stop):
                  FeedbackBudget::can_submit(basis,current,time(),stop)))return false;
        auto valid=[&](Ns t){
            if(!healthy())return false;
            if(!window.returned){
                const auto actual=time();
                if(!(hold?FeedbackBudget::can_submit_hold(basis,current,actual,stop):
                         FeedbackBudget::can_submit(basis,current,actual,stop)))throw NoDispatch{};
                event.predicted_room=event.limit-actual;
                event.before_api=actual;
            }
            return t<event.limit && current.good(t) && (hold || R2Clock::timely(basis,t));
        };
        try{
            window.run(previous,basis.arrival,basis.arrival-basis.mapped,period,time,valid,
                [&]{
                    event.start=window.begin_ns;
                    send();
                },
                [&](Ns t){
                    event.end=t;
                    event.returned=true;
                    record(t);
                });
        }catch(const NoDispatch&){return false;}
        return true;
    }
};
} // namespace station

