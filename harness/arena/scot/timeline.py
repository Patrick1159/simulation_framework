import rosbag, sys, math, numpy as np, bisect
b = rosbag.Bag(sys.argv[1])
odom=[]; obs=[]; gt={}; cmd=[]; stat=[]; trk=[]
for t, m, ts in b.read_messages(topics=["/scot_disc/odom","/doa_obstacles_tmpc","/pedsim_simulator/simulated_agents","/mpc/cmd_vel_raw","/mpc/status","/scot/tracks"]):
    s = ts.to_sec()
    if t=="/scot_disc/odom": odom.append((s,m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x))
    elif t=="/doa_obstacles_tmpc": obs.append((s,[(o.pose.position.x,o.pose.position.y) for o in m.obstacles]))
    elif t=="/mpc/cmd_vel_raw": cmd.append((s,m.linear.x))
    elif t=="/mpc/status": stat.append((s,m.success))
    elif t=="/scot/tracks": trk.append((s,[(tr.id,tr.existence,len(tr.modes)) for tr in m.tracks]))
    else:
        for a in m.agent_states:
            gt.setdefault(a.id,[]).append((s,a.pose.position.x,a.pose.position.y))
t0=odom[0][0]
def near(l,s):
    i=bisect.bisect_left([x[0] for x in l],s); return l[min(i,len(l)-1)]
for s in np.arange(odom[0][0]+10, odom[-1][0], 3.0):
    o=near(odom,s); ob=near(obs,s); c=near(cmd,s); st=near(stat,s); tk=near(trk,s)
    g=" ".join("%s(%.1f,%.1f)"%(k,near(v,s)[1],near(v,s)[2]) for k,v in sorted(gt.items()) if k.startswith("ped"))
    print("t=%.1f robot(%.2f,%.2f) v=%.2f cmd=%.2f ok=%s nobs=%d %s | tracks %s | %s"%(s,o[1],o[2],o[3],c[1],st[1],len(ob[1]),[(round(x,1),round(y,1)) for x,y in ob[1]][:4],[(i,round(e,2),n) for i,e,n in tk[1]],g))
