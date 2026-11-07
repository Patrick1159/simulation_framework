import sys,glob,numpy as np,collections
from pathlib import Path
from rosbags.highlevel import AnyReader
import os
base=os.environ.get('RUNS_BASE','/home/tina-pat/SCOT_re/.planning/2026-11-06-n1-impl/partc_runs/')
for r in sys.argv[1:]:
    D=Path(glob.glob(base+r+'/data/*/scot_v2/run_*')[0])
    gt=np.genfromtxt(D/'csv/gt.csv',delimiter=',',names=True); gtt=np.unique(gt['t'])
    cam=np.genfromtxt(D/'csv/camera.csv',delimiter=',',names=True)
    rows=collections.defaultdict(list)
    obs=collections.defaultdict(list)
    with AnyReader([D/'raw.bag']) as rd:
        cons=[c for c in rd.connections if c.topic in ('/scot/tracks','/doa_obstacles_tmpc')]
        for c,ts,raw in rd.messages(connections=cons):
            m=rd.deserialize(raw,c.msgtype); t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            k=np.argmin(abs(gtt-t)); g=gt[abs(gt['t']-gtt[k])<1e-6]
            if c.topic=='/scot/tracks':
                for k_ in m.tracks:
                    x=k_.modes[0].x
                    d=np.min(np.hypot(g['x']-x[0],g['y']-x[1])) if len(g) else 99
                    rows[int(k_.id)].append((t,bool(k_.mover),x[0],x[1],np.hypot(x[2],x[3]),d,k_.status,k_.existence))
            else:
                for o in m.obstacles:
                    d=np.min(np.hypot(g['x']-o.pose.position.x,g['y']-o.pose.position.y)) if len(g) else 99
                    obs[int(o.id)].append((t,d,o.pose.position.x,o.pose.position.y))
    print('=====',r)
    for i,a in sorted(rows.items()):
        a=np.array(a,float); mv=a[a[:,1]>0.5]
        print(' track %d: rows=%d t=[%.1f,%.1f] mover_rows=%d, near-GT(<0.8)=%.2f, speed mean=%.2f max=%.2f, tentative_rows=%d'%(i,len(a),a[0,0],a[-1,0],len(mv),(a[:,5]<0.8).mean(),a[:,4].mean(),a[:,4].max(),(a[:,6]==0).sum()))
    for i,a in sorted(obs.items()):
        a=np.array(a); ghost=a[:,1]>=0.8
        # min distance of ghost obstacle to robot over time
        ts=a[:,0]; cm=[np.hypot(cam['x'][np.argmin(abs(cam['t']-t))]-x,cam['y'][np.argmin(abs(cam['t']-t))]-y) for t,x,y in zip(ts,a[:,2],a[:,3])]
        print(' planner obstacle id %d: msgs=%d ghost_frac=%.2f t=[%.1f,%.1f] min dist to robot=%.2f'%(i,len(a),ghost.mean(),ts[0],ts[-1],min(cm)))
