import sys, json, glob, math, collections
import numpy as np, yaml
import os
base=os.environ.get('RUNS_BASE','/home/tina-pat/SCOT_re/.planning/2026-11-06-n1-impl/partc_runs/')
def rundir(r):
    if ':' in r:
        a,b=r.split(':'); return glob.glob(base+a+'/data/*'+b+'*/scot_v2/run_*')[0]
    return glob.glob(base+r+'/data/*/scot_v2/run_*')[0]
def boxes(sc):
    d=yaml.safe_load(open(sc)); o=d.get('arena',{}).get('offset',[0,0]); out=[]
    for oc in d.get('occluders',[]):
        p=np.array(oc['polygon'])+np.array(o); out.append((p.min(0)-0.5,p.max(0)+0.5))
    return out
def rd(p): return np.genfromtxt(p,delimiter=',',names=True)
def fmt(x,f='%.2f'): return 'NA' if x is None else f%x
def one(r):
    D=rundir(r); pm=json.load(open(D+'/planning_metrics.json')); tm=json.load(open(D+'/tracking_metrics.json'))
    det=rd(D+'/csv/detections.csv'); gt=rd(D+'/csv/gt.csv')
    bx=boxes(D+'/scene.yaml')
    frames=np.unique(det['t']); nfr=len(frames)
    gtt=np.unique(gt['t'])
    fa=0; box_det=0; ped_det=0
    for r_ in det:
        if r_['det_id']<0 or np.isnan(r_['x']): continue
        k=np.argmin(abs(gtt-r_['t'])); g=gt[abs(gt['t']-gtt[k])<1e-6]
        if len(g) and np.min(np.hypot(g['x']-r_['x'],g['y']-r_['y']))<0.6: ped_det+=1; continue
        if any((r_['x']>=lo[0] and r_['x']<=hi[0] and r_['y']>=lo[1] and r_['y']<=hi[1]) for lo,hi in bx): box_det+=1; continue
        fa+=1
    print('=== %s  sel=%s'%(r,pm.get('selection'))); 
    if not tm.get('latency_chain'): print(' (no latency chain)',tm.get('latency_chain_error','')[-200:])
    print(' valid=%s coll_ped=%s coll_static=%s reasons=%s  maxspeed=%s cmd_gated_max=%s  cruise=%s mean=%s'%(pm['valid'],pm['collision_events_ped'],pm['collision_events_static'],pm['invalid_reasons'],fmt(pm['max_speed_mps']),fmt(pm['cmd_gated_max_v']),fmt(pm['cruise_speed_mps']),fmt(pm['mean_speed_mps'])))
    print(' goal: min_dist=%s t_reached=%s t_after=%s final=%s success=%s'%(fmt(pm.get('min_goal_distance_m')),fmt(pm.get('t_goal_reached_s')),fmt(pm.get('t_after_goal_s')),fmt(pm.get('final_goal_distance_m')),pm.get('goal_success')))
    print(' clearance ped min=%s center=%s coll_ped=%s | static min=%s coll=%s'%(fmt(pm['min_clearance_ped_m']),fmt(pm['min_center_distance_ped_m']),pm['collision_events_ped'],fmt(pm['min_clearance_static_m']),pm['collision_events_static']))
    lc=tm.get('latency_chain') or {}
    for pid,v in lc.items():
        print(' lat ped%s: entry=%s det_hit=%s | det=%s track=%s confirmed=%s mover=%s planner=%s'%(pid,fmt(v['t_entry']),fmt(v['det_hit_rate']),*(fmt(v.get('lat_'+k+'_s')) for k in ['detection','track_published','track_confirmed_published','track_mover_published','planner_obstacle'])))
    for key in ['mot_all_published','mot_confirmed_only']:
        m=tm.get(key) or {}
        print(' %s: MOTA=%s IDF1=%s fp=%s fn=%s idsw=%s n_gt=%s motp=%s'%(key,fmt(m.get('mota')),fmt(m.get('idf1')),m.get('fp'),m.get('fn'),m.get('idsw'),m.get('n_gt'),fmt(m.get('motp_m'),'%.3f')))
    print(' detections: frames=%d ped_dets=%d static_box_dets=%d false(other)=%d  -> false/frame=%.4f, box/frame=%.3f'%(nfr,ped_det,box_det,fa,fa/max(nfr,1),box_det/max(nfr,1)))
    print(' export_dropped msgs=%s/%s max=%s | tentative rows=%s of %s'%(pm.get('export_dropped_msgs'),pm.get('export_dropped_total_msgs'),pm.get('export_dropped_max'),pm.get('scot_track_rows_tentative'),pm.get('scot_track_rows')))
    sc=pm.get('static_channel') or {}
    print(' static channel: static_min=%s src=%s frac<0.3m=%s | decomp rows used max=%s/%s (truncated %s upd) occ cells=%s update ms mean=%s max=%s | costmap age at solve mean=%s max=%s lethal=%s | filter removed/frame=%s of %s pts, proc ms=%s lat=%s'%(
        fmt(pm.get('min_clearance_static_m')),pm.get('static_clearance_sources_min_m'),fmt(pm.get('static_clearance_frac_below_0p3_m')),sc.get('decomp_rows_used_max'),sc.get('decomp_rows_available_max'),sc.get('decomp_truncated_updates'),fmt(sc.get('decomp_occupied_cells_mean'),'%.0f'),
        fmt(sc.get('decomp_update_ms_mean'),'%.2f'),fmt(sc.get('decomp_update_ms_max'),'%.2f'),fmt(sc.get('costmap_age_at_solve_s_mean'),'%.3f'),fmt(sc.get('costmap_age_at_solve_s_max'),'%.3f'),fmt(sc.get('costmap_lethal_cells_mean'),'%.0f'),
        fmt(sc.get('filter_points_removed_mean'),'%.0f'),fmt(sc.get('filter_points_in_mean'),'%.0f'),fmt(sc.get('filter_proc_ms_mean'),'%.1f'),fmt(sc.get('filter_latency_sim_s_mean'),'%.3f')))
    print(' mpc success=%s solve mean=%s max=%s ms | gate closed=%s/%s'%(fmt(pm['mpc_success_frac']),fmt(pm['mpc_solve_time_mean_ms'],'%.1f'),fmt(pm['mpc_solve_time_max_ms'],'%.1f'),pm['safety_gate_closed_msgs'],pm['safety_gate_msgs']))
    print(' appearance: ready_wall=%s perception_ok_wall=%s req msgs=%s crops=%s res msgs=%s crops=%s valid=%s lat_sim_mean=%s clip_ms=%s dropped=%s'%(pm.get('appearance_ready_wall_s'),pm.get('perception_ok_wall_s'),pm.get('appearance_request_msgs'),pm.get('appearance_request_crops'),pm.get('appearance_result_msgs'),pm.get('appearance_result_crops'),fmt(pm.get('appearance_result_valid_frac')),fmt(pm.get('appearance_result_latency_sim_s_mean'),'%.3f'),fmt(pm.get('appearance_clip_ms_mean'),'%.1f'),pm.get('appearance_dropped_requests')))
    print(' flags: STALE=%s DIRTY=%s'%(1,1))
for r in sys.argv[1:]: one(r)
