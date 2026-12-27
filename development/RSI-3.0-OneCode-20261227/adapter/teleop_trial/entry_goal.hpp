#pragma once
// First confirmed packet is the zero-displacement anchor. No input file,
// network message, camera or task program can select an arm endpoint.
struct EntryGoal {
    static constexpr Ns duration=rsi3::StationaryHands::duration-1;
    Ns requested=1;
    bool fixed=false;
    rsi3::StationaryHands hand_task;
    TrialArmIk ik;
    EntryGoal(mt::FkEngine& fk,const mt::RestPose& rest):hand_task(fk,rest,TELEOP_RECOVERY){}
};
