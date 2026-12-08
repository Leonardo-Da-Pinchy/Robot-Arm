import json,sys,copy,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
sys.path.insert(0,'tools')
from table_limit_compatibility import calibrated
from pinchy_motion.rack_teaching import signature
from pinchy_motion.geometry import forward_kinematics
from pinchy_motion.ik import BoundedIK
from pinchy_bringup.control_contract import JOINTS,model_limits
model=Path('src/pinchy_description/urdf/pinchy_arm.urdf').read_text();arm=json.load(open('calibration/arm.json'));root=ET.fromstring(calibrated(model,arm));data=json.load(open('calibration/rack_teaching.json'));qs=[];targets=[];names=[]
for h,r in data['holders'].items():
 assert r['model_signature']==signature(root)
 hole=forward_kinematics(root,dict.fromkeys(JOINTS,0.),h)
 for k in ('top','middle','bottom'):qs.append(r['snapshots'][k]['joint_radians']);targets.append(hole[:2,3]);names.append(h+'/'+k)
qs=np.array(qs);targets=np.array(targets);private=copy.deepcopy(root);j=private.find("joint[@name='active_tcp_fixed']");j.find('parent').set('link','pen_holder_link');j.find('origin').set('xyz','0 0 0');j.find('origin').set('rpy','0 0 0');solver=BoundedIK(private,model_limits(private));r0=np.array([0,-.087,.0188]);n0=np.array([0,-1.,0]);down=np.array([0,0,-1.])
def evaluate(params,mode):
 delta=np.zeros(6);r=r0.copy();n=n0.copy();i=0
 if mode in ('zeros','both'):delta=np.radians(params[:6]);i=6
 if mode in ('tool','both'):
  r+=np.array(params[i:i+3])/1000;n=Rotation.from_rotvec(np.radians([params[i+3],0,params[i+4]])).apply(n0)
 t,_,_=solver.evaluate_many(qs+delta);p=t[:,:3,3]+np.einsum('nij,j->ni',t[:,:3,:3],r);axis=np.einsum('nij,j->ni',t[:,:3,:3],n);return p,axis,delta,r,n
out={}
for mode,size in [('baseline',0),('tool',5),('zeros',6),('both',11)]:
 def residual(x,indices=np.arange(len(qs))):
  p,n,*_=evaluate(x,mode);return np.r_[(p[indices,:2]-targets[indices]).ravel()/.002,(n[indices]-down).ravel()/np.radians(2)]
 if size:
  lo=np.array([-10.]*6+[-20.]*3+[-15.]*2) if mode=='both' else np.array([-10.]*6) if mode=='zeros' else np.array([-20.]*3+[-15.]*2)
  hi=-lo;fit=least_squares(residual,np.zeros(size),bounds=(lo,hi),max_nfev=400,ftol=1e-10,gtol=1e-10,xtol=1e-10);x=fit.x;s=np.linalg.svd(fit.jac,compute_uv=False);rank=int(sum(s>s[0]*1e-6));condition=float(s[0]/max(s[-1],1e-15))
 else:x=np.array([]);s=[];rank=0;condition=None
 p,n,delta,r,axis=evaluate(x,mode);xy=np.linalg.norm(p[:,:2]-targets,axis=1)*1000;angle=np.degrees(np.arccos(np.clip(n@down,-1,1)));rec=dict(xy_rms_mm=float(np.sqrt(np.mean(xy**2))),xy_max_mm=float(max(xy)),axis_rms_deg=float(np.sqrt(np.mean(angle**2))),axis_max_deg=float(max(angle)),zero_offsets_deg=np.degrees(delta).tolist(),bore_offset_delta_mm=((r-r0)*1000).tolist(),bore_axis_local=axis.tolist(),rank=rank,parameters=size,singular_values=list(map(float,s)),condition=condition)
 if size:
  held=[]
  for holder in data['holders']:
   train=np.array([i for i,sample in enumerate(names) if not sample.startswith(holder+'/')]);test=np.array([i for i,sample in enumerate(names) if sample.startswith(holder+'/')]);f=least_squares(lambda v:residual(v,train),np.zeros(size),bounds=(lo,hi),max_nfev=250);pp,nn,*_=evaluate(f.x,mode);error=np.linalg.norm(pp[test,:2]-targets[test],axis=1)*1000;held.append(dict(holder=holder,xy_rms_mm=float(np.sqrt(np.mean(error**2))),axis_rms_deg=float(np.sqrt(np.mean(np.degrees(np.arccos(np.clip(nn[test]@down,-1,1)))**2)))))
  rec['leave_one_holder_out']=held
 out[mode]=rec;print(mode,json.dumps(rec),flush=True)
Path('/tmp/pinchy-rack-alignment-study.json').write_text(json.dumps(out,indent=2)+'\n')
