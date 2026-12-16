"""p27_endz.py RUN...: odometry-only ATE (SE3) and the error at the drive's end after a start alignment (total, z)."""
import sys, numpy as np
from scipy.spatial.transform import Rotation as R
def tum(p): a=np.loadtxt(p); return a[np.argsort(a[:,0])]
def pos(a,t): return np.stack([np.interp(t,a[:,0],a[:,k]) for k in (1,2,3)],1)
ref=tum('/home/user/bench/depth182/p20/run_real10/trajectory_optimized.tum')
for run in sys.argv[1:]:
    o=tum(f'{run}/odometry_tum.txt'); t=o[:,0][(o[:,0]>=ref[0,0])&(o[:,0]<=ref[-1,0])]; P,Q=pos(o,t),pos(ref,t)
    mp,mq=P.mean(0),Q.mean(0); U,S,Vt=np.linalg.svd((Q-mq).T@(P-mp)); D=np.diag([1,1,np.sign(np.linalg.det(U@Vt))]); Rm=U@D@Vt
    ate=np.sqrt((np.linalg.norm(Q-mq-(P-mp)@Rm.T,axis=1)**2).mean())
    t0=t[0]+1; i0=np.searchsorted(o[:,0],t0); j0=np.searchsorted(ref[:,0],t0)
    A=R.from_quat(ref[j0,4:8])*R.from_quat(o[i0,4:8]).inv(); te=t[-1]-1
    e=A.apply(pos(o,[te])[0]-pos(o,[t0])[0])+pos(ref,[t0])[0]-pos(ref,[te])[0]
    print(f'{run}: odometry ATE {ate:.3f} m | end error {np.linalg.norm(e):.1f} m, z {e[2]:+.1f} m')
