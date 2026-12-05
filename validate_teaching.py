import numpy as np
from scipy.spatial.transform import Rotation
D=np.array([[0,np.pi/2,.24],[.36,0,0],[.07,np.pi/2,0],[0,-np.pi/2,.34],[0,np.pi/2,0],[0,0,.12]])
lim=np.deg2rad([[-170,170],[-120,120],[-150,150],[-180,180],[-120,120],[-180,180]])
Rdown=np.diag([1,-1,-1]); W=np.diag([1,1,1,.35,.35,.35]); home=np.array([.43,0,.43]);pick=np.array([.46,-.24,.16]); up=np.array([0,0,.20]);
def fk(q):
 T=[np.eye(4)]
 for (a,al,d),t in zip(D,q):
  c,s=np.cos(t),np.sin(t);ca,sa=np.cos(al),np.sin(al)
  T.append(T[-1]@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1]]))
 return np.array(T)
def ik(p,seed):
 q=seed.copy()
 for _ in range(180):
  T=fk(q);tip=T[-1,:3,3];e=np.r_[p-tip,Rotation.from_matrix(Rdown@T[-1,:3,:3].T).as_rotvec()]
  if np.linalg.norm(e[:3])<1e-6 and np.linalg.norm(e[3:])<1e-5:return q, bool(np.all(q>=lim[:,0]-1e-8) and np.all(q<=lim[:,1]+1e-8))
  J=W@np.array([np.r_[np.cross(t[:3,2],tip-t[:3,3]),t[:3,2]] for t in T[:-1]]).T
  dq=J.T@np.linalg.solve(J@J.T+.005**2*np.eye(6),W@e);q+=dq*min(1,.18/max(np.max(abs(dq)),1e-9));q=seed+np.arctan2(np.sin(q-seed),np.cos(q-seed))
 return q,False
def clearance(q):
 T=fk(q);return np.all(q>=lim[:,0]-1e-8) and np.all(q<=lim[:,1]+1e-8) and np.all(T[1:6,2,3]>.09) and T[6,2,3]>=.139
qhome,ok=ik(home,np.deg2rad([0,45,-70,0,60,0]));assert ok
centers=[[.4,.2],[.18,.4],[.4,.42]];slots=[[-.06,-.06],[0,-.06],[.06,-.06],[-.06,0],[0,0],[.06,0],[-.06,.06],[0,.06],[.06,.06]]
rows=[]
for k,center in enumerate(centers):
 for i,slot in enumerate(slots):
  b=np.r_[np.array(center)+slot,.15];bh=b+[0,0,.21];p0=home;q=qhome.copy();sparse=[q.copy()];dense=[q.copy()];valid=True
  for p in [home,pick+up,pick,pick+up,bh,b,bh,home]:
   n=max(17,int(np.ceil(np.linalg.norm(p-p0)/.012))+1)
   for u in np.linspace(0,1,n)[1:]:
    q,ok=ik(p0+(p-p0)*u,q)
    if not ok or not clearance(q):valid=False;break
    dense.append(q.copy())
   if not valid:break
   sparse.append(q.copy());p0=p
  def ptp(seq):
   return all(clearance(a+u*(b-a)) for a,b in zip(seq[:-1],seq[1:]) for u in np.linspace(0,1,max(31,int(np.ceil(np.max(abs(b-a))*180/np.pi))+1)))
  sp=valid and ptp(sparse); dp=valid and ptp(dense)
  rows.append((chr(65+k),i+1,valid,sp,dp,len(dense)-1))
print('Home angles deg',np.rad2deg(qhome))
print('Cartesian success',sum(r[2] for r in rows),'Sparse PTP',sum(r[3] for r in rows),'Dense PTP',sum(r[4] for r in rows),'Max dense points',max(r[5] for r in rows))
import csv
with open(str(__import__('pathlib').Path(__file__).with_name('validation_teaching.csv')),'w') as f:
 w=csv.writer(f);w.writerow(['bin','slot','cartesian_ik_ok','sparse_ptp_clearance_ok','dense_ptp_clearance_ok','dense_point_count']);w.writerows(rows)
