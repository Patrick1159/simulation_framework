// live_common.h -- ScotTrackArray builder shared by the live DODT / FAPP front ends (interface: .planning/2026-11-20-harness-speedup/impl_spec.md).
//   one array per processed sensor frame (also empty), header.stamp = sensor time the states refer to, frame_id = param (odom);
//   per track: id = the front end's own id, CONFIRMED, mover, existence 1, radius = LiveTrack::radius (default 0.3; DODT / FAPP fill the enclosing circle of their own box / cluster), last_update = header stamp, episode_id -1,
//   exactly one mode with weight 1, state (x, y, vx, vy) and an all-zero covariance.  Unused fields: ambiguity_mass 0, n_candidates 0,
//   appearance_margin 0 (the msg says NaN = unknown; 0 is used so that no consumer ever sees a NaN).
#pragma once
#include <ros/ros.h>
#include <frontend_msgs/ScotTrackArray.h>
#include <vector>

namespace bf {

struct LiveTrack {
  int id;
  double x, y, vx, vy;
  double z = 0.0, height = 0.0;
  double radius = 0.3;   // [m] per-obstacle disc radius the planner uses (<= 0: planner config obstacle_radius)
};

inline frontend_msgs::ScotTrackArray makeArray(const ros::Time& stamp, const std::string& frame_id, const std::vector<LiveTrack>& trs) {
  frontend_msgs::ScotTrackArray a;
  a.header.stamp = stamp;
  a.header.frame_id = frame_id;
  a.tracks.reserve(trs.size());
  for (const auto& t : trs) {
    frontend_msgs::ScotTrack s;
    s.id = t.id;
    s.status = frontend_msgs::ScotTrack::STATUS_CONFIRMED;
    s.mover = true;
    s.existence = 1.0f;
    s.radius = (float)t.radius;
    s.z = (float)t.z;
    s.height = (float)t.height;
    s.last_update = stamp.toSec();
    s.episode_id = -1;
    s.ambiguity_mass = 0.0f;
    s.n_candidates = 0;
    s.appearance_margin = 0.0f;
    frontend_msgs::ScotTrackMode m;
    m.weight = 1.0;
    m.x = {{t.x, t.y, t.vx, t.vy}};
    m.P.fill(0.0);
    s.modes.push_back(m);
    a.tracks.push_back(s);
  }
  return a;
}

}  // namespace bf
