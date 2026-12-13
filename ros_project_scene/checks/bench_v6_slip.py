import math, sys, numpy as np, xml.etree.ElementTree as ET
from pathlib import Path
from ros_project_scene.policy import Steering
root=ET.parse(Path(__file__).resolve().parents[1] / 'worlds/simple.world')
walls=[]
track=[]
for m in root.findall('.//model'):
 if m.get('name') != 'track': continue
 for l in m.findall('link'):
  x,y,_,_,_,yaw=map(float,l.findtext('pose').split()); L,W,_=map(float,l.findtext('collision/geometry/box/size').split()); track.append((x,y,yaw,L/2,W/2))
def on_track(x,y):
 return any(abs((x-cx)*math.cos(a)+(y-cy)*math.sin(a))<=hl and abs(-(x-cx)*math.sin(a)+(y-cy)*math.cos(a))<=hw for cx,cy,a,hl,hw in track)

for m in root.findall('.//model'):
 if not m.get('name').startswith('fences'): continue
 for l in m.findall('link'):
  x,y,_,_,_,yaw=map(float,l.findtext('pose').split()); L,W,_=map(float,l.findtext('collision/geometry/box/size').split()); u=np.array([math.cos(yaw),math.sin(yaw)]); n=np.array([-u[1],u[0]]); c=np.array([x,y]); p=[c+i*L/2*u+j*W/2*n for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]]
  walls += [(a,b-a) for a,b in zip(p,p[1:]+p[:1])]
A=np.array([a for a,b in walls]); D=np.array([b for a,b in walls]); angles=np.linspace(-1.396263,1.396263,640)
def run(x=1.15,y=1.,yaw=0.,seed=0,noise=0.,stress=False):
 command=Steering().command; start_x=x; rng=np.random.default_rng(seed); crosses=[]; min_dist=100.; stopped=0; av=aw=0.
 for tick in range(6000):
  c,s=np.cos(yaw),np.sin(yaw); origin=np.array([x+.125*c,y+.125*s]); scan_angles=angles+(0.10*np.sin(tick*.02) if stress else 0.); u=np.array([np.cos(scan_angles+yaw),np.sin(scan_angles+yaw)]).T; delta=A-origin; det=u[:,0,None]*D[:,1]-u[:,1,None]*D[:,0]
  with np.errstate(divide='ignore',invalid='ignore'):
   dist=(delta[:,0]*D[:,1]-delta[:,1]*D[:,0])/det; frac=(delta[:,0]*u[:,1,None]-delta[:,1]*u[:,0,None])/det
  ranges=np.min(np.where((dist>0)&(frac>=0)&(frac<=1),dist,10.),axis=1); ranges=np.clip(ranges+rng.normal(0,noise,len(ranges)),.08,10.)
  v,w=command(scan_angles,ranges,.35*np.sin(tick*.04) if stress else 0.,.8 if stress else 0.); previous=x
  if stress:
   av+=.45*(v-av); aw+=.45*(w-aw); v,w=av,aw
  # Perturb applied velocities independently (not seen by the policy).
  v*=.90+.04*np.sin(tick*.09); w*=.82+.08*np.cos(tick*.07); w+=.018*v
  x+=.1*v*c;y+=.1*v*s;yaw+=.1*w
  for px,py in [(0,.325),(0,-.325),(-.4,0)]:
   if not all(on_track(x+px*math.cos(yaw)-py*math.sin(yaw)+dx,y+px*math.sin(yaw)+py*math.cos(yaw)+dy) for dx,dy in [(0,0),(.15,0),(-.15,0),(0,.15),(0,-.15)]):
    print('OFF_TRACK',tick,x,y,yaw,px,py,v,w,flush=True);return False
  # exact point-to-wall distance for axle; conservative bounding circle radius .55
  P=np.array([x,y])-A; f=np.clip(np.sum(P*D,axis=1)/np.sum(D*D,axis=1),0,1); d=np.min(np.linalg.norm(P-f[:,None]*D,axis=1)); min_dist=min(d,min_dist)
  if d<.50: print('NEAR',tick,x,y,yaw,d, v,w);return False
  if abs(v)+abs(w)<1e-5: stopped+=1
  if tick%300==0 and seed==0: print('pos',tick,round(x,2),round(y,2),round(yaw,2),round(v,2),round(w,2),flush=True)
  if tick>100 and previous<start_x<=x and -2<y<2:
   crosses.append(tick/10)
   if len(crosses)==1: print('PASS',seed,crosses[0],min_dist,stopped);return True
 print('FAIL',seed,x,y,yaw,min_dist,crosses,stopped);return False
if __name__=='__main__':
 results=[run(y=y,yaw=yaw,seed=i,noise=.025,stress=True) for i,(y,yaw) in enumerate([(1,0),(.5,.12),(1.2,-.12),(-.5,0)])]
 if not all(results): sys.exit(1)
