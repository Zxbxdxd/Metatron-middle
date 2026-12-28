"""R1-compatible stationary input. This file only constructs a 5-point goal."""
import numpy as np
from scipy.spatial.transform import Rotation

def level_torso(five):
    """Preserve the measured heading and positions. Level just the target torso.
    Order: torso, left ankle, right ankle, left wrist marker, right wrist marker.
    """
    p=np.asarray(five,dtype=np.float64)
    if p.shape!=(5,4,4) or not np.isfinite(p).all():
        raise ValueError("five synchronized poses required")
    rotation=p[:,:3,:3]
    if not (np.allclose(p[:,3],[0.,0.,0.,1.],atol=1e-7,rtol=0) and
            np.allclose(rotation.transpose(0,2,1)@rotation,np.eye(3),atol=1e-6,rtol=0) and
            np.all(np.linalg.det(rotation)>.9999)):
        raise ValueError("bad transform")
    if p[0,2,2]<=np.cos(np.deg2rad(10.)):
        raise ValueError("outside the standing test envelope")
    heading=float(np.arctan2(p[0,1,0],p[0,0,0]))
    goal=p.copy()
    goal[0,:3,:3]=Rotation.from_euler('z',heading).as_matrix()
    return goal
