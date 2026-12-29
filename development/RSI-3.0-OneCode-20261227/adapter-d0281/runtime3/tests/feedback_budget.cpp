// No DDS participants or writers. Read the timing words of two real receipts.
#include "axes.hpp"
#include "feedback.hpp"
#include "r2_clock.hpp"
#include "feedback_budget.hpp"
#include <cassert>
#include <iomanip>
using namespace field;
using station::FeedbackBudget;
using TraceHeader=std::array<Ns,13>;
static std::vector<TraceHeader> times(std::string dir){
    std::ifstream input(dir+"/writes.bin",std::ios::binary);
    assert(input);
    std::array<char,1208> buf;
    std::vector<TraceHeader> output;
    while(input.read(buf.data(),buf.size())){
        TraceHeader row;std::memcpy(row.data(),buf.data(),sizeof row);
        output.push_back(row);
    }
    assert(!input.gcount());return output;
}
static Sample from(const TraceHeader& h){
    Sample s{};
    s.seq=h[2];s.mapped=h[5];s.arrival=s.ready=h[6];
    s.hand[0]=h[7];s.hand[1]=h[8];s.pose=s.pose_arrival=h[9];s.aligned=true;
    return s;
}
int main(int argc,char** argv){
    assert(argc==3);
    auto one=times(argv[1]),two=times(argv[2]);
    assert(one.size()==4123 && two.size()==252);
    auto sample=[](auto& v,Ns n){
        auto p=std::find_if(v.begin(),v.end(),[n](auto& r){return r[2]==n;});
        assert(p!=v.end());return from(*p);
    };
    auto before=sample(one,15614);
    std::ifstream input(std::string(argv[1])+"/policy.bin",std::ios::binary);
    input.seekg(-984,std::ios::end);
    std::array<Ns,7> p{};input.read(reinterpret_cast<char*>(p.data()),sizeof p);
    assert(input && p[0]==before.seq && p[1]==before.mapped && p[6]==1);
    // The later wire snapshot shares this exact body / hand observation.
    // Use the policy request time in place of arrival, which is not on disk.
    before.arrival=before.ready=p[2];
    assert(before.good(p[2],reserve));
    assert(!FeedbackBudget::can_start(before,p[2]));
    assert(p[4]-before.hand[0]>=hand_limit && p[4]-before.hand[1]<hand_limit);
    assert(!R2Clock::timely(before,p[4]));
    auto b=sample(two,4597);auto live=from(two.back());
    const Ns send=two.back()[10],end=two.back()[11],stop=two[two.size()-2][11]+period;
    assert(R2Clock::timely(b,send) && live.good(send) && !R2Clock::timely(b,end));
    assert(FeedbackBudget::until(b,live,stop)-send==56181);
    assert(!FeedbackBudget::can_submit(b,live,send,stop));
    assert(!FeedbackBudget::can_submit(b,live,end,stop));
    // No renewal of the original pose by a later sample, and no action when
    // either hand or the new body observation expires.
    Sample x{};
    x.seq=1;x.mapped=x.ready=x.arrival=200*ms;x.hand[0]=x.hand[1]=x.pose=x.pose_arrival=x.mapped;
    x.aligned=true;
    assert(FeedbackBudget::can_start(x,201*ms));
    assert(FeedbackBudget::can_submit(x,x,201*ms,220*ms));
    assert(!FeedbackBudget::can_submit(x,x,207*ms+reserve,220*ms));
    assert(!FeedbackBudget::can_submit(x,x,202*ms,202*ms+reserve));
    x.pose=101*ms;
    assert(!FeedbackBudget::can_start(x,201*ms) && !FeedbackBudget::can_submit(x,x,201*ms,220*ms));
    x.pose=x.pose_arrival;
    x.hand[1]=161*ms;
    assert(FeedbackBudget::only_late_hand(x,201*ms));
    assert(!FeedbackBudget::can_submit(x,x,201*ms,220*ms));
    x.pose=73*ms;
    assert(!FeedbackBudget::only_late_hand(x,201*ms));
    std::cout<<"o1ywnvhj: old hand age at reply="<<(p[4]-before.hand[0])/1e6
             <<" ms, request deferred; kascb5c2: before="<<(send-b.mapped)/1e6
             <<" ms, begin slack="<<FeedbackBudget::until(b,live,stop)-send
             <<" ns, write refused before dispatch; freshness and stop bounds passed\n";
}
