import sys, csv, math, numpy as np
from pathlib import Path
from rosbags.highlevel import AnyReader
run = Path(sys.argv[1]); HF = math.radians(43.5)
def rd(p):
    with open(p) as f: return list(csv.DictReader(f))
gt = rd(run/'csv/gt.csv'); cam = rd(run/'csv/camera_optical.csv'); det = rd(run/'csv/detections.csv')
camt = np.array([float(r['t']) for r in cam]); camxy = np.array([[float(r['x']),float(r['y']),float(r['yaw'])] for r in cam])
peds = sorted(set(r['id'] for r in gt))
G = {p: np.array([[float(r['t']),float(r['x']),float(r['y'])] for r in gt if r['id']==p]) for p in peds}
def gtpos(p,t):
    a=G[p]; return np.array([np.interp(t,a[:,0],a[:,1]), np.interp(t,a[:,0],a[:,2])])
def campose(t):
    i=np.clip(np.searchsorted(camt,t),0,len(camt)-1); return camxy[i]
def infov(p,t):
    # sensing range = AXIAL depth z (distance along the optical axis), as the depth camera clips; bearing off the axis
    c=campose(t); d=gtpos(p,t)-c[:2]; z=d[0]*math.cos(c[2])+d[1]*math.sin(c[2]); lat=-d[0]*math.sin(c[2])+d[1]*math.cos(c[2])
    return 0.3<z<7.0 and abs(math.atan2(lat,z))<HF, z
# tracks + planner obstacles from bag
tracks=[]; obs=[]; boxes_t=[]
with AnyReader([run/'raw.bag']) as rdr:
    cons=[c for c in rdr.connections if c.topic in ('/scot/tracks','/doa_obstacles_tmpc','/umap/3D_bounding_boxes')]
    for c,ts,raw in rdr.messages(connections=cons):
        m=rdr.deserialize(raw,c.msgtype)
        if c.topic=='/scot/tracks':
            t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            for k in m.tracks:
                x=k.modes[0].x if len(k.modes) else [np.nan]*4
                tracks.append((t,k.id,k.status,k.mover,k.existence,x[0],x[1]))
        elif c.topic=='/doa_obstacles_tmpc':
            t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            for o in m.obstacles:
                obs.append((t,o.id,o.pose.position.x,o.pose.position.y))
        else:
            boxes_t.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
dets=[(float(r['t']),float(r['x']),float(r['y'])) for r in det]
print(run.name if run.name!='run_1' else run, 'peds', peds, 'det frames', len(set(d[0] for d in dets)), 'box msgs', len(boxes_t))
def first(rows, p, tol, cond=lambda r: True, xi=1, yi=2):
    for r in rows:
        if cond(r) and np.hypot(*(np.array([r[xi],r[yi]])-gtpos(p,r[0])))<tol: return r
    return None
fr=sorted(set(d[0] for d in dets)); 
for p in peds:
    fov=[t for t in fr if infov(p,t)[0]]
    if not fov: print(p,'never in FOV'); continue
    t0=fov[0]; nin=len(fov)
    hits=sum(1 for t in fov if any(abs(d[0]-t)<1e-6 and np.hypot(d[1]-gtpos(p,t)[0],d[2]-gtpos(p,t)[1])<0.6 for d in dets))
    d1=first(dets,p,0.6)
    tr=first(tracks,p,0.8,xi=5,yi=6); tc=first(tracks,p,0.8,lambda r:r[2]==1,5,6); tm=first(tracks,p,0.8,lambda r:r[3],5,6)
    tmc=first(tracks,p,0.8,lambda r:r[3] and r[2]==1,5,6)
    po=first(obs,p,0.8,xi=2,yi=3)
    f=lambda r: 'none' if r is None else '%.2f (+%.2f)'%(r[0],r[0]-t0)
    print(f'ped {p}: FOV-in {t0:.2f} (in-FOV frames {nin}, last {fov[-1]:.2f}, axial depth at entry {infov(p,t0)[1]:.1f} m), det hit-rate in FOV {hits/nin:.2f}')
    print(f'   first det {f(d1)} | first track {f(tr)} | confirmed {f(tc)} | mover {f(tm)} | confirmed&mover {f(tmc)} | first planner obstacle {f(po)}')
    if tr is not None:
        tid=tr[1]; rows=[r for r in tracks if r[1]==tid]
        print('   track',tid,'timeline (t,status,mover,r):', [(round(r[0],2),r[2],int(r[3]),round(r[4],2)) for r in rows[:40:2]])
