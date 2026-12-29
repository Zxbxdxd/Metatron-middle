#pragma once
// Used by the paused phase-one source and offline tests. No SDK transport.
// Check both ends of submission against the same prior completion timestamp.
// A late write cannot be undone. Preserve that fact in the receipt.
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace chair1 {
struct SubmissionReview {
    int64_t previous_ns=0,begin_ns=0,end_ns=0,body_ns=0,queue_ns=0;
    bool returned=false;
    const char* fault=nullptr;
    bool in_time(int64_t t,int64_t limit) const {
        return previous_ns>0 && t>=previous_ns && t-previous_ns<limit &&
            body_ns>0 && t>=body_ns && queue_ns>=0 && queue_ns<limit &&
            t-body_ns<limit-queue_ns;
    }
    void refuse(const char* why){
        fault=why;
        throw std::runtime_error(why);
    }
    template<class Clock, class Check, class Write, class Record>
    void run(int64_t previous,int64_t sample,int64_t backlog,int64_t limit,
             Clock clock,Check valid,Write write,Record record){
        if(fault)throw std::runtime_error(fault);
        previous_ns=previous;body_ns=sample;queue_ns=backlog;
        returned=false;end_ns=0;begin_ns=clock();
        if(!in_time(begin_ns,limit) || !valid(begin_ns))
            refuse("feedback or submission deadline before write");
        try{write();}
        catch(...){fault="write failed, delivery unknown";throw;}
        end_ns=clock();returned=true;
        record(end_ns);
        if(end_ns<begin_ns || !in_time(end_ns,limit) || !valid(end_ns))
            refuse("write returned after deadline, delivery unknown");
    }
};
} // namespace chair1
