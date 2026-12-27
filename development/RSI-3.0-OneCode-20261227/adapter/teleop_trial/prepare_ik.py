"""Compile the pinned NVIDIA solver privately. Only expose its per-arm
double-precision offset state for the trial's speculative submit protocol.
The official header, implementation, installed libraries and S0 remain intact.
"""
from pathlib import Path
import hashlib
import sys

native, dest = map(Path, sys.argv[1:])
header = "protomotions/deployment/metatron_v1_arm_ik.hpp"


def pinned(path, digest):
    data=path.read_bytes()
    if hashlib.sha256(data).hexdigest()!=digest:
        raise ValueError("changed native arm IK source "+str(path))
    return data.decode()


def replace(text, old, new):
    if text.count(old)!=1:
        raise ValueError("unexpected native arm IK layout")
    return text.replace(old,new)


h=pinned(native/"include"/header,"cf441ba50c8565486978a24fa9b3c642a12b138aeae2abeb3b05a8340927d8d4")
cpp=pinned(native/"src/metatron_v1_arm_ik.cpp","340f68dd2b1348fb27174ebc4da0d8d969adf84ad5b8f4d6a6d7d1ed2ac6455e")
# A separate namespace allows the parity test to link the unmodified
# precompiled library in the same process. All public data types are shared.
ns="protomotions::deployment::metatron_v1"
local=ns+"::teleop_trial"
decl=h[h.index("class ArmIkCorrection final"):h.index("}  // namespace "+ns)]
decl=replace(decl, " private:\n  class Impl;", """  // Local trial extension for rollback only.
  using Offsets = std::array<std::array<double,7>,2>;
  Offsets snapshot() const noexcept;
  void restore(const Offsets&) noexcept;

 private:
  class Impl;""")
with (dest/"trial_ik_backend.hpp").open("x") as f:
    f.write(h[:h.index("#pragma once")])
    f.write('#pragma once\n#include "'+header+'"\nnamespace '+local+' {\n'+decl+'}\n')
cpp=replace(cpp,'#include "'+header+'"','#include "trial_ik_backend.hpp"')
cpp=replace(cpp,"namespace "+ns+" {","namespace "+local+" {")
cpp=replace(cpp,"}  // namespace "+ns,"""
// Trial-only transaction state. MuJoCo scratch is overwritten on every solve.
// Each new proposal sets both world goals and receives new diagnostics.
ArmIkCorrection::Offsets ArmIkCorrection::snapshot() const noexcept {
  return {impl_->arms_[0].offset, impl_->arms_[1].offset};
}
void ArmIkCorrection::restore(const Offsets& state) noexcept {
  for (int side=0; side<2; ++side) impl_->arms_[side].offset=state[side];
}
}  // namespace """+local)
with (dest/"trial_ik_backend.cpp").open("x") as f:
    f.write(cpp)

