import sys, csv, math, numpy as np
from pathlib import Path
rd=lambda p: list(csv.DictReader(open(p)))
FX=337.2; HF=math.radians(43.5)
agg={}
for run in map(Path,sys.argv[1:]):
    gt=rd(run/'csv/gt.csv'); C=np.array([[float(r['t']),float(r['x']),float(r['y']),float(r['yaw'])] for r in rd(run/'csv/camera_optical.csv')])
    det={}
    for r in rd(run/'csv/detections.csv'): det.setdefault(float(r['t']),[]).append((float(r['x']),float(r['y']),float(r['width'])))
    for P in ('101','102'):
        G=np.array([[float(r['t']),float(r['x']),float(r['y'])] for r in gt if r['id']==P])
        for t in det:
            g=np.array([np.interp(t,G[:,0],G[:,1]),np.interp(t,G[:,0],G[:,2])]); c=C[np.argmin(abs(C[:,0]-t))]
            d=g-c[1:3]; rg=d[0]*math.cos(c[3])+d[1]*math.sin(c[3])   # axial depth z (optical axis), not Euclidean range
            b=math.atan2(-d[0]*math.sin(c[3])+d[1]*math.cos(c[3]), rg)
            if abs(b)>HF-0.05 or rg>7.5 or rg<0: continue
            k=int(rg); e=min((math.hypot(x-g[0],y-g[1]),w) for x,y,w in det[t])
            a=agg.setdefault(k,[0,0,[]]); a[0]+=1
            if e[0]<0.6: a[1]+=1; a[2].append(e[1])
print('axial depth z [m]  frames  hit-rate  median box width[m]  px width of 0.30 m body (fx 337)')
for k in sorted(agg):
    n,h,w=agg[k]; print('%d-%d  %6d  %5.2f   %s   %.0f px'%(k,k+1,n,h/n,('%.2f'%np.median(w)) if w else '  -',FX*0.30/(k+0.5)))
