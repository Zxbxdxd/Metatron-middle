// All inputs originate in an offline sensor fixture and a private CPU worker.
// The local test header excludes DDS and motor types. Never construct an engine.
#define NO_TX 1
#define RSI3_INIT 1
#define FK_PLAN "unused"
#define ROBOT_PLAN "unused"
#include "idle.hpp"
#include <iostream>
using namespace station;
int main(int argc,char** argv)try{
    check(argc==2,"local_input_probe_only");
    Reference ref;ref.connect(std::stoi(argv[1]));
    Projection fk;S0Frame frame;
    Sample s{};
    check(bool(std::cin.read(reinterpret_cast<char*>(&s),frame_bytes)),"sensor_fixture");
    auto state=state_of(s,fk,frame);
    mt::Inputs input;
    input.prepare(mt::reading_from_robot_state(state));
    ref.apply(input,0,s);
    // Mirror the audited robot37 engine's 39-to-37 slot map.
    for(int i=0;i<37;i++){
        int j=i==0?30:i<=28?i+1:i+2;
        auto spec=mt::kInputs[j];
        if(!i)spec={"current_action",{1,29},2,false};
        std::cout<<spec.name<<' '<<spec.is_bool;
        for(int a=0;a<spec.rank;a++)std::cout<<' '<<spec.dimensions[a];
        std::cout<<'\n';
        if(spec.is_bool)std::cout.write(reinterpret_cast<const char*>(input.booleans(j).data()),spec.count());
        else std::cout.write(reinterpret_cast<const char*>(input.floats(j).data()),spec.count()*sizeof(float));
    }
    const auto initial=ref.draft;ref.commit(s.seq);
    // Only a synthetic reference acknowledgement for a test buffer. No motor API.
    s.seq++;s.q[0]+=.01;ref.fetch(s);
    check(ref.used_cache && ref.draft.bytes==initial.bytes && ref.draft.anchor==initial.anchor,
          "nonpersistent_reference");
    std::cout.write(reinterpret_cast<const char*>(initial.anchor.data()),sizeof(Five));
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 3;}
