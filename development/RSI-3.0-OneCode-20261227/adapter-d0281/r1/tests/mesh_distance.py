"""Independent analytic distance tests for the current-pose mesh fallback."""
import itertools
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import mesh_interval as mi


def verify():
    random=np.random.default_rng(56)
    count=0
    cube=np.array(list(itertools.product((-1.,1.),repeat=3)))
    for _ in range(14):
        axis=Rotation.random(random_state=random).as_matrix()
        translation=random.uniform(-.9,.9,3)
        for v in (0.,-.001,.000000001,.000075,.000149,.000399,.000501,.002):
            for delta in ((0.,.002),(.041,.042),(.01,.049)):
                a=(cube*.02)@axis.T+translation
                b=(cube*.02+[.04+v,*delta])@axis.T+translation
                exact=np.linalg.norm(np.maximum([v,delta[0]-.04,delta[1]-.04],0.))
                for ma in (0.,.00003):
                    proof=mi.bounds(a,b,ma)
                    expected=exact-ma
                    if expected<=1.e-13:
                        assert proof is None,(proof,v,delta)
                    elif expected<=1.e-9 and proof is None:
                        # Numerically unresolved positive gaps below 1 nm
                        # may be conservatively rejected. Never accept zero.
                        pass
                    else:
                        assert proof is not None,(expected,v,delta)
                        lo,hi=proof
                        assert 0.<lo<=expected<=hi<=lo+mi.WIDTH,(lo,hi,expected)
                    count+=1
    for _ in range(45):
        a=random.normal(0,.04,(37,3))
        b=random.normal(0,.03,(53,3))
        # Deliberate common vertex, and full convex overlap.
        assert mi.bounds(a,np.vstack((b,a[0]))) is None
    for bad in (np.ones((4,4)),np.full((5,3),np.nan),np.empty((0,3))):
        try:mi.bounds(cube,bad)
        except ValueError:pass
        else:raise AssertionError("invalid mesh")
    print("PASS",count,"analytic gaps, 45 shared points, malformed geometry rejected")
if __name__=="__main__":verify()

