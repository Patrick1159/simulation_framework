import sys, csv, math, yaml, numpy as np
from pathlib import Path
run=Path(sys.argv[1]); P=sys.argv[2]
sc=yaml.safe_load(open(run/'scene.yaml')); off=np.array(sc['arena']['offset'])
polys=[(o['id'],np.array(o['polygon'])+off) for o in sc['occluders']]
rd=lambda p: list(csv.DictReader(open(p)))
G=np.array([[float(r['t']),float(r['x']),float(r['y'])] for r in rd(run/'csv/gt.csv') if r['id']==P])
C=np.array([[float(r['t']),float(r['x']),float(r['y']),float(r['yaw'])] for r in rd(run/'csv/camera_optical.csv')])
det={} 
for r in rd(run/'csv/detections.csv'): det.setdefault(float(r['t']),[]).append((float(r['x']),float(r['y'])))
def seg_inter(p,q,a,b):
    d=lambda u,v,w:(v[0]-u[0])*(w[1]-u[1])-(v[1]-u[1])*(w[0]-u[0])
    return d(p,q,a)*d(p,q,b)<0 and d(a,b,p)*d(a,b,q)<0
def occl(c,g):
    out=[]
    for i,pl in polys:
        for k in range(len(pl)):
            if seg_inter(c,g,pl[k],pl[(k+1)%len(pl)]): out.append(i); break
    return out
last=None
for t in sorted(det):
    g=np.array([np.interp(t,G[:,0],G[:,1]),np.interp(t,G[:,0],G[:,2])]); c=C[np.argmin(abs(C[:,0]-t))][1:]  # x, y, yaw
    hit=min(math.hypot(x-g[0],y-g[1]) for x,y in det[t])<0.6
    o=occl(c,g); key=(hit,tuple(o))
    if key!=last: print('%.2f depth %.1f hit %d occluded_by %s'%(t,(g-c[:2])[0]*math.cos(c[2])+(g-c[:2])[1]*math.sin(c[2]),hit,o)); last=key
