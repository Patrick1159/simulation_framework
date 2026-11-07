import csv, sys, numpy as np, collections
D=sys.argv[1]
rows=list(csv.DictReader(open(D+"/csv/tracker.csv")))
tr=collections.defaultdict(list)
for r in rows:
    if int(r["track_id"])<0 or int(r["mode_idx"])!=0: continue
    tr[int(r["track_id"])].append((float(r["t"]),float(r["x0"]),float(r["x1"]),float(r["x2"]),float(r["x3"]),float(r["existence"])))
gt=collections.defaultdict(list)
for r in csv.DictReader(open(D+"/csv/gt.csv")):
    gt[int(r["id"])].append((float(r["t"]),float(r["x"]),float(r["y"])))
gt={k:np.array(v) for k,v in gt.items() if k in (101,102)}
for k,v in sorted(tr.items()):
    a=np.array(v); 
    dm={}
    for g,b in gt.items():
        gx=np.interp(a[:,0],b[:,0],b[:,1]); gy=np.interp(a[:,0],b[:,0],b[:,2])
        dm[g]=np.hypot(a[:,1]-gx,a[:,2]-gy)
    print("track",k,"n",len(a),"t %.1f-%.1f"%(a[0,0],a[-1,0]),"mean xy (%.1f,%.1f)"%(a[:,1].mean(),a[:,2].mean()),"speed %.2f"%np.hypot(a[:,3],a[:,4]).mean(),"ex %.2f-%.2f"%(a[:,5].min(),a[:,5].max()),"min dist to gt",{g:round(float(d.min()),2) for g,d in dm.items()}, "frac<0.5", {g:round(float((d<0.5).mean()),2) for g,d in dm.items()})
