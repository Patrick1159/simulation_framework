#!/usr/bin/env python3
"""Global-planner reference path for T-MPC (/input/reference_path) in the Arena closed loop (`arena_scot_run.sh --ref-path global`).

Replaces arena_trigger.py's straight start -> goal line. Waits for the latched /scot_arena/goal (published by arena_trigger.py at GO, so the
path appears at the same moment as before), then at a fixed rate calls the stock ROS global_planner node's make_plan service
(navfn/MakeNavPlan, node `global_planner_node` of arena_global_path.launch, own costmap arena_global_costmap.yaml) from the robot's current
pose to the goal, resamples the answer to `spacing` (0.5 m) plus `extension` (1 m) past the end, and publishes it as nav_msgs/Path.

Hold / publish rule (T-MPC side, read in the code 2026-11-21: ros1_jackalsimulator.cpp pathCallback, contouring.cpp onDataReceived):
  every path that differs from the current one in size or in its first two points builds a NEW spline and re-finds the closest point globally
  (nothing is lost, the progress s is recomputed from the robot position), so a replan does not reset progress. But a path that starts at the robot
  differs in its first point at every call, and a grid planner's cost plateaus can flip between equal-length routes; publishing every plan would
  change the reference at 1 Hz. A new plan is therefore published only when
    - no path was published yet, or the held path is the straight-line fallback (any valid plan replaces it), or
    - the goal moved by more than `goal_tol`, or the robot is more than `off_path` m from the held path, or
    - the new plan and the part of the held path ahead of the robot deviate by more than `dev_thresh` (0.2 m, symmetric max point-to-polyline
      distance over the sampled points up to the goal).
  The held path is re-published unchanged at 1 Hz (T-MPC ignores an identical path).
Current perception only (2026-11-22): the costmap's obstacle layer (non-rolling, whole building) keeps every mark until a ground ray clears it, so a pedestrian
(or anything once seen) left LETHAL ghost cells that bent routes by 0.4-0.9 m. Before every plan this node calls the service
`/global_planner_node/clear_obstacle_layers` (scot_global_planner/global_planner_node.cpp: Layer::reset() of the obstacle layers only, + whole-map update bounds; the
prior static map layer and the inflation layer are kept), then waits until (a) one new /scot/static_points cloud has arrived after the call and (b) `clear_settle` (0.35 s
= 1.75 update periods of the 5 Hz costmap) of sim time has passed, so the layer has re-marked from the current cloud; only then it calls make_plan. What is outside the
camera view is therefore unknown/free for the global path (prior map aside); memory for local avoidance stays in T-MPC's static channel (unchanged).
Bend bookkeeping (ROS-free, unit-tested): lateral offset of a plan from the straight start -> goal line A->B (= the designed route of the study scenes; left positive),
extreme = the point of the plan (up to the goal) with the largest |offset|. side = sign(extreme) if |extreme| >= bend_thresh (0.3 m) else 0. A SIDE FLIP is a new
valid plan whose side is the opposite of the last non-zero side (a plan with side 0 in between does not reset it); counted for every valid plan (side_flips_raw) and for
the plans that were published (side_flips = what T-MPC saw). Attribution of each published plan with side != 0: Q = the point of A->B at the along-line coordinate of
the extreme; the LETHAL cells (value 100 of the published costmap) within `attr_radius` (1.5 m) of Q are split into cells that coincide with the prior map (the /map
occupied cell or any cell within 2 cells = 0.1 m of one) and the rest ("perceived"). cause = none if no lethal cell is there, static if there are lethal cells but no
perceived one, ped if a perceived cell lies <= 0.5 m from a GT pedestrian (/pedsim_simulator/simulated_agents), otherwise other. The costmap used is the newest
published one (1 Hz, up to 1 s old: attribution is approximate by that much). One JSON line per published valid plan goes to ~events_file.
Failure (no plan, service error, empty path): the last valid path keeps being published, `failures` counts it; before the first valid plan the straight line
start -> goal is published (and logged), exactly the old behaviour.
Stats /scot_arena/global_path_stats (std_msgs/Float64MultiArray, 1 Hz, bag): [stamp, calls, ok, failures, published, replans, held_len_m,
  last_plan_ms, held_is_straight, max_plan_ms, clears_ok, clears_failed, clear_timeouts, side_flips, side_flips_raw, max_lat_dev_m, n_bent, bent_static, bent_ped,
  bent_other, bent_none, max_lat_dev_raw_m]. `published` counts every new path message (straight fallback included); `replans` = new VALID plans
  published after the first valid one; `held_len_m` = length of the held path up to the goal (extension excluded).
Params: ~sx ~sy ~gx ~gy (straight fallback), ~rate 1.0, ~spacing 0.5, ~extension 1.0, ~frame_id odom, ~dev_thresh 0.2, ~off_path 1.0, ~goal_tol 0.1,
~service /global_planner_node/make_plan, ~odom_topic /scot_disc/odom, ~goal_topic /scot_arena/goal, ~goal_snap 0.5, ~clear_service /global_planner_node/clear_obstacle_layers ("" = no clearing),
~clear_settle 0.35, ~clear_timeout 2.0 (wall s), ~cloud_topic /scot/static_points, ~costmap_topic /global_planner_node/costmap/costmap, ~map_topic /map,
~agents_topic /pedsim_simulator/simulated_agents, ~bend_thresh 0.3, ~attr_radius 1.5, ~ped_radius 0.5, ~events_file "".
The ROS imports are inside main(): the logic above main() is ROS-free (unit-tested by test_global_path.py)."""
import math
import sys
import time


# ----------------------------------------------------------------------------------------- ROS-free logic
def dedup(pts, eps=1e-6):
    out = []
    for p in pts:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > eps:
            out.append((float(p[0]), float(p[1])))
    return out


def cumlen(pts):
    c = [0.0]
    for i in range(1, len(pts)):
        c.append(c[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
    return c


def path_length(pts):
    return cumlen(pts)[-1] if len(pts) > 1 else 0.0


def resample(dense, spacing=0.5, ext=1.0, min_gap_frac=0.25):
    """Dense polyline -> points every `spacing` along it, then `ext` m straight on past its end (tangent of its last <= 0.5 m).
    Returns (pts, L, n_real): pts the sampled points, L the length of the input polyline, n_real the number of points at s <= L.
    Same grid rule as arena_ref_path.py / arena_trigger.py (s = i*spacing, the last clamped to L+ext); a last point closer than
    min_gap_frac*spacing to its predecessor is dropped (the T-MPC spline needs strictly increasing arc length). None if < 2 distinct points."""
    pts = dedup(dense)
    if len(pts) < 2:
        return None
    c = cumlen(pts)
    L = c[-1]
    # tangent at the end
    s0 = max(0.0, L - 0.5)
    a = _point_at(pts, c, s0)
    ux, uy = pts[-1][0] - a[0], pts[-1][1] - a[1]
    n = math.hypot(ux, uy)
    if n < 1e-9:
        ux, uy = pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]
        n = math.hypot(ux, uy)
    ux, uy = ux / n, uy / n
    total = L + ext
    npts = int(math.ceil(total / spacing))
    ss = [min(i * spacing, total) for i in range(npts + 1)]
    out, svals = [], []
    for s in ss:
        if s <= L:
            p = _point_at(pts, c, s)
        else:
            p = (pts[-1][0] + ux * (s - L), pts[-1][1] + uy * (s - L))
        out.append(p)
        svals.append(s)
    if len(out) >= 3 and svals[-1] - svals[-2] < min_gap_frac * spacing:
        del out[-2]
        del svals[-2]
    n_real = sum(1 for s in svals if s <= L + 1e-9)
    return out, L, n_real


def _point_at(pts, c, s):
    if s <= 0.0:
        return pts[0]
    if s >= c[-1]:
        return pts[-1]
    lo, hi = 0, len(c) - 1
    while hi - lo > 1:
        m = (lo + hi) // 2
        if c[m] <= s:
            lo = m
        else:
            hi = m
    f = (s - c[lo]) / max(c[hi] - c[lo], 1e-12)
    return (pts[lo][0] + f * (pts[hi][0] - pts[lo][0]), pts[lo][1] + f * (pts[hi][1] - pts[lo][1]))


def straight_path(sx, sy, gx, gy, spacing=0.5, ext=1.0):
    """The old straight reference path (identical points to arena_trigger.py / arena_ref_path.py). Returns (pts, L, n_real)."""
    L = math.hypot(gx - sx, gy - sy)
    ux, uy = (gx - sx) / L, (gy - sy) / L
    npts = int(math.ceil((L + ext) / spacing))
    pts = []
    for i in range(npts + 1):
        s = min(i * spacing, L + ext)
        pts.append((sx + ux * s, sy + uy * s))
    n_real = sum(1 for i in range(npts + 1) if min(i * spacing, L + ext) <= L + 1e-9)
    return pts, L, n_real


def point_seg_dist(p, a, b):
    abx, aby = b[0] - a[0], b[1] - a[1]
    d2 = abx * abx + aby * aby
    t = 0.0 if d2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / d2))
    return math.hypot(p[0] - (a[0] + t * abx), p[1] - (a[1] + t * aby))


def dist_to_polyline(p, poly):
    if len(poly) == 1:
        return math.hypot(p[0] - poly[0][0], p[1] - poly[0][1])
    return min(point_seg_dist(p, poly[i], poly[i + 1]) for i in range(len(poly) - 1))


def nearest_index(poly, p):
    """Index of the polyline vertex nearest to p."""
    return min(range(len(poly)), key=lambda i: (poly[i][0] - p[0]) ** 2 + (poly[i][1] - p[1]) ** 2)


def project(poly, p):
    """(segment index j, projected point) of p on the polyline."""
    best = None
    for j in range(len(poly) - 1):
        a, b = poly[j], poly[j + 1]
        abx, aby = b[0] - a[0], b[1] - a[1]
        d2 = abx * abx + aby * aby
        t = 0.0 if d2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / d2))
        q = (a[0] + t * abx, a[1] + t * aby)
        d = math.hypot(p[0] - q[0], p[1] - q[1])
        if best is None or d < best[0]:
            best = (d, j, q)
    return best[1], best[2]


def deviation(a_pts, b_poly):
    """Max over the points of a of the distance to the polyline b."""
    return max(dist_to_polyline(p, b_poly) for p in a_pts) if a_pts and b_poly else 0.0


class Holder:
    """Decides whether a new plan replaces the held path (see the module docstring). Pure state machine, no ROS."""

    def __init__(self, dev_thresh=0.2, off_path=1.0, goal_tol=0.1):
        self.dev_thresh, self.off_path, self.goal_tol = dev_thresh, off_path, goal_tol
        self.pts = None          # held path, resampled (with the extension)
        self.n_real = 0
        self.length = 0.0
        self.goal = None
        self.is_straight = False
        self.n_published = 0
        self.n_replans = 0       # valid plans published after the first valid one
        self.n_valid_published = 0

    def set_straight(self, path, goal):
        pts, L, n_real = path
        self.pts, self.length, self.n_real, self.goal, self.is_straight = pts, L, n_real, goal, True
        self.n_published += 1

    def update(self, new, robot_xy, goal):
        """new = (pts, L, n_real) of a VALID plan. Returns (publish, reason). On publish the held path is replaced."""
        pts, L, n_real = new
        reason = None
        if self.pts is None:
            reason = "first"
        elif self.is_straight:
            reason = "first_valid"
        elif math.hypot(goal[0] - self.goal[0], goal[1] - self.goal[1]) > self.goal_tol:
            reason = "goal"
        elif dist_to_polyline(robot_xy, self.pts) > self.off_path:
            reason = "off_path"
        else:
            j, q = project(self.pts, robot_xy)                 # the part of the held path ahead of the robot
            held_ahead = [q] + self.pts[j + 1:]
            held_real = [q] + self.pts[j + 1:self.n_real]
            d_new = deviation(pts[:n_real], held_ahead)
            d_held = deviation(held_real, pts)
            self.last_dev = max(d_new, d_held)
            if self.last_dev > self.dev_thresh:
                reason = "deviation"
        if reason is None:
            return False, "hold"
        if self.n_valid_published > 0:
            self.n_replans += 1
        self.pts, self.length, self.n_real, self.goal, self.is_straight = pts, L, n_real, goal, False
        self.n_published += 1
        self.n_valid_published += 1
        return True, reason


# ----------------------------------------------------------------------------------------- bend / attribution (ROS-free)
def lateral_extreme(pts, a, b):
    """(lat, along): signed lateral offset (left of a->b positive) of the point of `pts` with the largest |offset| from the line a->b, and its coordinate along the line."""
    ux, uy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(ux, uy)
    ux, uy = ux / n, uy / n
    best = None
    for p in pts:
        dx, dy = p[0] - a[0], p[1] - a[1]
        lat = ux * dy - uy * dx
        if best is None or abs(lat) > abs(best[0]):
            best = (lat, ux * dx + uy * dy)
    return best if best is not None else (0.0, 0.0)


def line_point(a, b, along):
    ux, uy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(ux, uy)
    return (a[0] + ux / n * along, a[1] + uy / n * along)


class SideTracker:
    """Counts side flips of successive plans (see the module docstring): side = sign(lat) if |lat| >= thresh else 0; a flip = opposite of the last non-zero side."""

    def __init__(self, thresh=0.3):
        self.thresh, self.last_side, self.flips = thresh, 0, 0

    def side(self, lat):
        return 0 if abs(lat) < self.thresh else (1 if lat > 0 else -1)

    def update(self, lat):
        s = self.side(lat)
        flipped = s != 0 and self.last_side != 0 and s != self.last_side
        if flipped:
            self.flips += 1
        if s != 0:
            self.last_side = s
        return s, flipped


def attribute_bend(q, cost, mapg, peds, radius=1.0, ped_radius=0.5, map_tol_cells=2):
    """Cause of a bend near the point q = (x, y). cost / mapg = dict(data=2-D list/array [row y][col x], origin=(ox, oy), res=float) of the published global costmap
    (LETHAL = 100) and of the prior map (occupied >= 65); peds = [(x, y)]. Returns (cause, n_lethal, n_perceived): cause in none | static | ped | other (module docstring)."""
    import numpy as np
    c = np.asarray(cost["data"])
    res = cost["res"]
    ox, oy = cost["origin"]
    h, w = c.shape
    i0, i1 = max(0, int((q[0] - radius - ox) / res)), min(w, int((q[0] + radius - ox) / res) + 1)
    j0, j1 = max(0, int((q[1] - radius - oy) / res)), min(h, int((q[1] + radius - oy) / res) + 1)
    if i0 >= i1 or j0 >= j1:
        return "none", 0, 0
    jj, ii = np.nonzero(c[j0:j1, i0:i1] == 100)
    jj, ii = jj + j0, ii + i0
    xs, ys = ox + (ii + 0.5) * res, oy + (jj + 0.5) * res
    keep = (xs - q[0]) ** 2 + (ys - q[1]) ** 2 <= radius ** 2
    xs, ys = xs[keep], ys[keep]
    if len(xs) == 0:
        return "none", 0, 0
    m = np.asarray(mapg["data"])
    mres, (mox, moy) = mapg["res"], mapg["origin"]
    mh, mw = m.shape
    occ = np.zeros(len(xs), dtype=bool)
    mi, mj = np.floor((xs - mox) / mres).astype(int), np.floor((ys - moy) / mres).astype(int)
    for di in range(-map_tol_cells, map_tol_cells + 1):
        for dj in range(-map_tol_cells, map_tol_cells + 1):
            ti, tj = mi + di, mj + dj
            ok = (ti >= 0) & (ti < mw) & (tj >= 0) & (tj < mh)
            occ[ok] |= m[tj[ok], ti[ok]] >= 65
    px, py = xs[~occ], ys[~occ]
    if len(px) == 0:
        return "static", int(len(xs)), 0
    for (gx, gy) in peds:
        if np.any((px - gx) ** 2 + (py - gy) ** 2 <= ped_radius ** 2):
            return "ped", int(len(xs)), int(len(px))
    return "other", int(len(xs)), int(len(px))


def wait_fresh(get_count, n0, now, t0, settle, wall_timeout, sleep, wall):
    """After the clear: wait until get_count() > n0 (a new cloud arrived) and now() - t0 >= settle (sim time). Returns (ok, waited_wall_s); ok False on timeout."""
    w0 = wall()
    while True:
        if get_count() > n0 and now() - t0 >= settle:
            return True, wall() - w0
        if wall() - w0 > wall_timeout:
            return False, wall() - w0
        sleep(0.02)


# ----------------------------------------------------------------------------------------- node
def main():
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from pedsim_msgs.msg import AgentStates
    from navfn.srv import MakeNavPlan
    from std_msgs.msg import Float64MultiArray
    from std_srvs.srv import Trigger
    import json
    import numpy as np

    rospy.init_node("arena_global_path")
    P = lambda k, d=None: rospy.get_param("~" + k, d)  # noqa: E731
    sx, sy, gx0, gy0 = [float(P(k)) for k in ("sx", "sy", "gx", "gy")]
    rate, spacing, ext = float(P("rate", 1.0)), float(P("spacing", 0.5)), float(P("extension", 1.0))
    frame = P("frame_id", "odom")
    holder = Holder(float(P("dev_thresh", 0.2)), float(P("off_path", 1.0)), float(P("goal_tol", 0.1)))
    snap = float(P("goal_snap", 0.5))
    srv_name = P("service", "/global_planner_node/make_plan")
    pub = rospy.Publisher("/input/reference_path", Path, queue_size=1, latch=True)
    spub = rospy.Publisher("/scot_arena/global_path_stats", Float64MultiArray, queue_size=5)
    odom = {"xy": None}
    A, B = (sx, sy), (gx0, gy0)          # the straight start -> goal line = the designed route of the study scenes
    tracker_pub, tracker_raw = SideTracker(float(P("bend_thresh", 0.3))), SideTracker(float(P("bend_thresh", 0.3)))
    attr_radius, ped_radius, bend_thresh = float(P("attr_radius", 1.5)), float(P("ped_radius", 0.5)), float(P("bend_thresh", 0.3))
    ev_path = P("events_file", "")
    ev_f = open(ev_path, "a") if ev_path else None
    bend = {"max_pub": 0.0, "max_raw": 0.0, "n_bent": 0, "static": 0, "ped": 0, "other": 0, "none": 0}
    clr = {"ok": 0, "fail": 0, "timeout": 0, "n_cloud": 0}
    peds, grids = {"xy": []}, {"cost": None, "map": None}
    clear_name = P("clear_service", "/global_planner_node/clear_obstacle_layers")
    clear_settle, clear_timeout = float(P("clear_settle", 0.35)), float(P("clear_timeout", 2.0))
    rospy.Subscriber(P("cloud_topic", "/scot/static_points"), rospy.AnyMsg, lambda m: clr.update(n_cloud=clr["n_cloud"] + 1), queue_size=1)   # arrival counter only, no deserialisation
    rospy.Subscriber(P("costmap_topic", "/global_planner_node/costmap/costmap"), OccupancyGrid, lambda m: grids.update(cost=m), queue_size=1)
    rospy.Subscriber(P("map_topic", "/map"), OccupancyGrid, lambda m: grids.update(map=m), queue_size=1)
    rospy.Subscriber(P("agents_topic", "/pedsim_simulator/simulated_agents"), AgentStates,
                     lambda m: peds.update(xy=[(a.pose.position.x, a.pose.position.y) for a in m.agent_states]), queue_size=1)

    def grid_dict(m):
        return {"data": np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width), "res": m.info.resolution,
                "origin": (m.info.origin.position.x, m.info.origin.position.y)}
    rospy.Subscriber(P("odom_topic", "/scot_disc/odom"), Odometry,
                     lambda m: odom.update(xy=(m.pose.pose.position.x, m.pose.pose.position.y)), queue_size=1)
    while not rospy.is_shutdown() and rospy.Time.now().to_sec() == 0.0:
        rospy.sleep(0.05)
    rospy.loginfo("waiting for %s", srv_name)
    rospy.wait_for_service(srv_name)
    plan_srv = rospy.ServiceProxy(srv_name, MakeNavPlan)
    clear_srv = None
    if clear_name:
        rospy.wait_for_service(clear_name)
        clear_srv = rospy.ServiceProxy(clear_name, Trigger)
    gmsg = rospy.wait_for_message(P("goal_topic", "/scot_arena/goal"), PoseStamped)   # latched: arrives at GO
    gx, gy = gmsg.pose.position.x, gmsg.pose.position.y
    rospy.loginfo("goal received (%.2f, %.2f); global path every %.2f s, spacing %.2f, extension %.2f, dev_thresh %.2f, off_path %.2f",
                  gx, gy, 1.0 / rate, spacing, ext, holder.dev_thresh, holder.off_path)

    def to_path(pts):
        path = Path()
        path.header.frame_id, path.header.stamp = frame, rospy.Time.now()
        for i, (x, y) in enumerate(pts):
            j = min(i + 1, len(pts) - 1)
            k = i if i + 1 < len(pts) else i - 1
            yaw = math.atan2(pts[j][1] - pts[k][1], pts[j][0] - pts[k][0])
            p = PoseStamped()
            p.header.frame_id = frame
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(p)
        return path

    calls = ok = fail = 0
    last_ms = max_ms = 0.0
    held_msg = None
    r = rospy.Rate(rate)
    while not rospy.is_shutdown():
        start = odom["xy"] or (sx, sy)
        calls += 1
        if clear_srv is not None:   # current perception only: empty the obstacle layer, wait for it to be re-marked from the next cloud, then plan
            try:
                resp_c = clear_srv()
                t_c = rospy.Time.now().to_sec()
                if resp_c.success:
                    clr["ok"] += 1
                    fresh, waited = wait_fresh(lambda: clr["n_cloud"], clr["n_cloud"], lambda: rospy.Time.now().to_sec(), t_c, clear_settle,
                                               clear_timeout, time.sleep, time.monotonic)
                    if not fresh:
                        clr["timeout"] += 1
                        rospy.logwarn_throttle(5.0, "no new cloud %.1f s after the obstacle-layer clear (timeouts %d): planning without fresh perception", clear_timeout, clr["timeout"])
                else:
                    clr["fail"] += 1
                    rospy.logwarn_throttle(5.0, "clear_obstacle_layers: %s", resp_c.message)
            except Exception as e:
                clr["fail"] += 1
                rospy.logwarn_throttle(5.0, "clear_obstacle_layers service error: %s", e)
        w0 = time.monotonic()
        new, why, published_now = None, "", False
        try:
            req_s, req_g = PoseStamped(), PoseStamped()
            for q, (x, y) in ((req_s, start), (req_g, (gx, gy))):
                q.header.frame_id, q.header.stamp = "map", rospy.Time.now()
                q.pose.position.x, q.pose.position.y, q.pose.orientation.w = x, y, 1.0
            resp = plan_srv(req_s, req_g)
            last_ms = (time.monotonic() - w0) * 1000.0
            max_ms = max(max_ms, last_ms)
            if resp.plan_found and len(resp.path) >= 2:
                dense = [(p.pose.position.x, p.pose.position.y) for p in resp.path]
                if math.hypot(dense[-1][0] - gx, dense[-1][1] - gy) <= snap:   # the planner stops within its goal tolerance: end exactly at the goal
                    dense.append((gx, gy))
                new = resample(dense, spacing, ext)
                if new is None:
                    why = "degenerate plan"
            else:
                why = "no plan: %s" % (getattr(resp, "error_message", "") or "plan_found=0")
        except Exception as e:   # service gone / timeout
            why = "service error: %s" % e
        if new is None:
            fail += 1
            rospy.logwarn_throttle(5.0, "global plan failed (%s); failures %d, holding %s", why, fail,
                                   "the last valid path" if holder.pts is not None and not holder.is_straight else "(straight fallback)")
            if holder.pts is None:
                holder.set_straight(straight_path(sx, sy, gx, gy, spacing, ext), (gx, gy))
                held_msg = to_path(holder.pts)
                rospy.logwarn("no valid global plan yet: publishing the STRAIGHT line (%.2f,%.2f)->(%.2f,%.2f)", sx, sy, gx, gy)
                pub.publish(held_msg)
                published_now = True
        else:
            ok += 1
            publish, reason = holder.update(new, start, (gx, gy))
            lat, along = lateral_extreme(new[0][:new[2]], A, B)
            bend["max_raw"] = max(bend["max_raw"], abs(lat))
            tracker_raw.update(lat)
            if publish:
                side, flipped = tracker_pub.update(lat)
                bend["max_pub"] = max(bend["max_pub"], abs(lat))
                cause, n_l, n_p = None, None, None
                if side != 0:
                    bend["n_bent"] += 1
                    try:
                        if grids["cost"] is not None and grids["map"] is not None:
                            cause, n_l, n_p = attribute_bend(line_point(A, B, along), grid_dict(grids["cost"]), grid_dict(grids["map"]), peds["xy"],
                                                             attr_radius, ped_radius)
                    except Exception as e:
                        rospy.logwarn_throttle(5.0, "bend attribution failed: %s", e)
                    cause = cause or "none"
                    bend[cause] += 1
                if ev_f:
                    ev_f.write(json.dumps({"t": rospy.Time.now().to_sec(), "reason": reason, "lat_m": round(lat, 3), "along_m": round(along, 2), "side": side,
                                           "flip": flipped, "cause": cause, "n_lethal_near": n_l, "n_perceived_near": n_p, "n_peds": len(peds["xy"]),
                                           "len_m": round(new[1], 2)}) + "\n")
                    ev_f.flush()
            if publish:
                held_msg = to_path(holder.pts)
                pub.publish(held_msg)
                published_now = True
                rospy.loginfo("global path published (%s): %d pts, %.2f m to the goal, plan %.0f ms, replans %d", reason, len(holder.pts),
                              holder.length, last_ms, holder.n_replans)
        if held_msg is not None and not published_now:   # heartbeat: the held path again (same points, T-MPC ignores it)
            held_msg.header.stamp = rospy.Time.now()
            pub.publish(held_msg)
        st = Float64MultiArray()
        st.data = [rospy.Time.now().to_sec(), calls, ok, fail, holder.n_published, holder.n_replans, holder.length, last_ms,
                   1.0 if holder.is_straight else 0.0, max_ms, clr["ok"], clr["fail"], clr["timeout"], tracker_pub.flips, tracker_raw.flips,
                   bend["max_pub"], bend["n_bent"], bend["static"], bend["ped"], bend["other"], bend["none"], bend["max_raw"]]
        spub.publish(st)
        r.sleep()


if __name__ == "__main__":
    sys.exit(main())
