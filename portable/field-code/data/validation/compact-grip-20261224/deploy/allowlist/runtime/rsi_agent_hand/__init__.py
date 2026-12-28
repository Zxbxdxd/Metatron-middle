"""Object-frame grasp planning for the six-drive Revo2. No worker on import."""
VERSION = "agent-hand/1.0"
CANDIDATE = "GraspCandidateV1"
DEPLOYMENT = "rsi-grasp-provider/1"
SIDES = ("left", "right")
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
FAMILIES = ("power_wrap", "tip_pinch", "tripod", "hook", "plate_rim")
PHASES = ("pregrasp", "grasp", "squeeze")
