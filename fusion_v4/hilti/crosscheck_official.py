"""Cross-check score_hilti.py against the official Hilti evaluator on synthetic trajectories built from the real ground-truth files.
Needs: pip install evo matplotlib scipy pandas tqdm, and a clone of https://github.com/Hilti-Research/hilti-slam-challenge-2022 .
Two shims are needed with a current evo: associate_trajectories takes max_diff as a keyword, and the official plotting code fails with
a current matplotlib, so the plot functions are replaced by no-ops (the metrics are computed before any plotting).
usage: python3 crosscheck_official.py <hilti-slam-challenge-2022 clone> <scratch dir>"""
import sys, os, numpy as np
sys.path.insert(0,sys.argv[1]+'/evaluation-2022'); sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import matplotlib; matplotlib.use('Agg')
import evo.core.sync as _sync
_o=_sync.associate_trajectories
_sync.associate_trajectories=lambda a,b,d: _o(a,b,max_diff=d)
from evaluation import evaluate
import evaluation as _ev
for _n in ('error_array_custom','trajectories','trajectories_custom'): setattr(_ev,_n,lambda *a,**k: None)
import score_hilti as S
from scipy.spatial.transform import Rotation as Rot
rng=np.random.default_rng(1)
GT=sys.argv[1]+'/groundtruth_2022/'
os.makedirs(sys.argv[2],exist_ok=True)
def rigid():
    T=np.eye(4); T[:3,:3]=Rot.random(random_state=int(rng.integers(1e6))).as_matrix(); T[:3,3]=rng.normal(0,50,3); return T
def apply(T,est):
    out=est.copy(); R=Rot.from_quat(est[:,4:8]).as_matrix()
    out[:,1:4]=est[:,1:4]@T[:3,:3].T+T[:3,3]
    out[:,4:8]=Rot.from_matrix(T[:3,:3]@R).as_quat(); return out
def run(name,est,ref_path):
    f=sys.argv[2]+'/est_%s.txt'%name; np.savetxt(f,est,fmt='%.9f')
    ref=S.read_tum(ref_path); mine=S.score(S.read_tum(f),ref,ref_path)
    ape=evaluate(f,ref_path,sys.argv[2])[0]
    print(name,'mine rmse %.6f max %.6f | official rmse %.6f max %.6f | matched %d'%(mine['rmse'],mine['max'],ape['rmse'],ape['max'],mine['matched']))
    assert abs(mine['rmse']-ape['rmse'])<1e-6 and abs(mine['max']-ape['max'])<1e-6
# dense: IMU-frame GT with noise, shifted stamps, rigid transform, rate 10 Hz through interpolation of positions
ref_path=GT+'exp_05_construction_upper_level_easy_2022-03-03-11-46-10_imu.txt'; ref=S.read_tum(ref_path)
t=np.arange(ref[0,0]-3,ref[-1,0]+3,0.1)
pos=np.stack([np.interp(t,ref[:,0],ref[:,i]) for i in (1,2,3)],1)+rng.normal(0,0.05,(len(t),3)).cumsum(0)*0.02
q=np.stack([np.interp(t,ref[:,0],ref[:,i]) for i in (4,5,6,7)],1); q/=np.linalg.norm(q,axis=1,keepdims=True)
est=np.column_stack([t,pos,q]); run('dense',apply(rigid(),est),ref_path)
# sparse: tip points = IMU pose + R*T_TIP
ref_path=GT+'exp07_long_corridor.txt'; ref=S.read_tum(ref_path)
t=np.arange(ref[0,0]-5,ref[-1,0]+5,0.1)
tip=np.stack([np.interp(t,ref[:,0],ref[:,i]) for i in (1,2,3)],1)
R=Rot.from_euler('zyx',np.column_stack([np.sin(t/7)*2,np.sin(t/5)*0.3,np.sin(t/9)*0.2])).as_matrix()
imu=tip-np.einsum('nij,j->ni',R,S.T_TIP)+rng.normal(0,0.03,(len(t),3))
est=np.column_stack([t,imu,Rot.from_matrix(R).as_quat()]); run('sparse',apply(rigid(),est),ref_path)
print('ok')
