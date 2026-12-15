/*
  fapp_logger.cpp -- FAPP's mot_mapping (MappingRos) with a per-tracker logger.

  main() follows FAPP's mapping_node.cpp (private NodeHandle, MappingRos::init()).  FAPP's own sources (mapping_manger.cpp,
  Hungarian.cpp) are compiled into this executable from a copy with the patches of third_party_state/ (see CMakeLists.txt).

  Hook.  MappingRos receives (cloud, odom) through an ApproximateTime message_filters::Synchronizer, so its callback
  runs from inside whichever of the two subscribers completes a pair -- a second plain subscriber on the cloud topic
  would NOT be guaranteed to run right after it.  We therefore register a second callback on the SAME synchronizer
  (sync_cloud_odom_, private, read with -fno-access-control) after MappingRos::init().  message_filters calls the
  slots of a synchronizer in registration order, in the same thread, with the same (cloud, odom) pair, so the hook
  runs immediately after cloudOdomCallback() and before any timer (the 50 Hz EKF predict timer) can touch the state.
  This is verified at run time (order_violations in <prefix>_diag.txt: after a non-empty cloud, MappingRos' md_->T
  must equal the position of the odom message handed to the hook) and by the /states reconciliation below.

  Per hook call we log every tracker:
      t,track_id,x,y,vx,vy,matched,age,update_num,erased
  matched = update_num increased during this callback (the tracker was updated by >= 1 detection = it contributed an
            entry to /states).  FAPP publishes ONLY these, so published == matched.
  erased  = the tracker was erased at the end of this very callback (age-update_num > 20).  Such trackers are no longer in
            `trackers` at hook time; we keep shared_ptr copies from the previous hook and read their final state (their
            state right after the update is what was published).  Trackers created and erased within one callback are
            not visible (needs >= 20 detections in a frame; counted via the /states reconciliation).
  x,y,vx,vy = tracker state at the end of the callback (== the /states entry, except for a tracker matched twice in
            one callback, where /states carries the intermediate state as well).

  Extra files:
    <prefix>_frames.csv   t,t_cloud,cloud_pts,n_trackers,n_matched_updates,n_new,n_erased,n_oob_match
        n_oob_match: trackers created in this callback that were also matched in it.  In FAPP the matching reads
        previous_p[min_index] with min_index beyond the vector size (undefined behaviour in FAPP's own code); this counts how often.
    <prefix>_states.csv   t_recv,msg_idx,k,x,y,vx,vy      every entry of every /states message (what a planner gets)
    <prefix>_diag.txt     counters incl. order_violations and the /states reconciliation

  LIVE MODE (param ~publish_tracks:=true; closed-loop front end, launch/fapp_live.launch): after every callback (every sensor frame,
  also empty ones) the hook publishes frontend_msgs/ScotTrackArray on ~tracks_topic (/frontend/tracks) with the trackers that were MATCHED in
  that callback (= what /states carries, incl. a tracker erased at the end of the same callback), id = FAPP's tracker id, state
  (x, y, vx, vy) of the tracker, header.stamp = the CLOUD stamp (= depth frame stamp), frame_id ~frame_id (odom; FAPP's own frame map
  is the identity of odom in Arena).  ~csv_log:=false switches all CSV files and the /states subscriber off.
  ~rate_correct (read by the patched FAPP source, third_party_state/FAPP_rate.patch, only in the executable fapp_live) replaces the
  hard-coded 0.02 s of FAPP's velocity measurement / EKF predict by the actual frame interval; ~age_fix (third_party_state/FAPP_age.patch)
  gives every tracker one age step per frame instead of one per detection.
*/
#include <ros/ros.h>
#include "mapping_manager.h"
#include <bf_baselines/live_common.h>

#include <cstdio>
#include <fstream>
#include <string>
#include <unordered_map>
#include <unordered_set>

using namespace mot_mapping;

class FappHook {
public:
  FappHook(MappingRos& mr, ros::NodeHandle& nh) : mr_(mr) {
    std::string prefix;
    nh.param<std::string>("out_prefix", prefix, "/tmp/fapp");
    nh.param("csv_log", csv_, true);
    nh.param("publish_tracks", publish_, false);
    if (publish_) {
      std::string topic;
      nh.param<std::string>("tracks_topic", topic, "/frontend/tracks");
      nh.param<std::string>("frame_id", frame_id_, "odom");
      ros::NodeHandle gnh;
      pub_ = gnh.advertise<frontend_msgs::ScotTrackArray>(topic, 10);
      ROS_INFO("fapp live: publishing %s per sensor frame, frame_id %s", topic.c_str(), frame_id_.c_str());
    }
    if (csv_) {
      trk_.open(prefix + "_native.csv");
      frm_.open(prefix + "_frames.csv");
      sts_.open(prefix + "_states.csv");
      diag_path_ = prefix + "_diag.txt";
      trk_ << "t,track_id,x,y,vx,vy,matched,age,update_num,erased\n";
      frm_ << "t,t_cloud,cloud_pts,n_trackers,n_matched_updates,n_new,n_erased,n_oob_match\n";
      sts_ << "t_recv,msg_idx,k,x,y,vx,vy\n";
    }
  }
  ~FappHook() { if (csv_) writeDiag(); }
  bool csvEnabled() const { return csv_; }

  void writeDiag() {
    std::ofstream f(diag_path_);
    f << "hook_calls " << calls_ << "\nnonempty_clouds " << nonempty_ << "\norder_violations " << order_viol_
      << "\nmatched_updates_total " << upd_total_ << "\nstates_msgs " << states_msgs_ << "\nstates_entries_total "
      << states_entries_ << "\noob_match_total " << oob_total_ << "\nerased_seen_total " << erased_total_ << "\n";
  }

  void cloudOdomHook(const sensor_msgs::PointCloud2ConstPtr& msg, const nav_msgs::OdometryConstPtr& odom) {
    ++calls_;
    double t = ros::Time::now().toSec();
    int cloud_pts = (int)(msg->width * msg->height);
    if (cloud_pts > 0) {
      ++nonempty_;
      Eigen::Vector3d p(odom->pose.pose.position.x, odom->pose.pose.position.y, odom->pose.pose.position.z);
      if (!mr_.md_ || (mr_.md_->T - p).norm() > 1e-9) ++order_viol_;
    }

    std::unordered_set<const Ekf*> cur;
    int n_upd = 0, n_new = 0, n_erased = 0, n_oob = 0;
    char buf[256];
    std::vector<bf::LiveTrack> pubs;
    auto emit = [&](const std::shared_ptr<Ekf>& tr, int prev_upd, bool erased) {
      int d = tr->update_num - prev_upd;
      Eigen::Vector3d pos = tr->pos(), vel = tr->vel();
      if (csv_) {
        snprintf(buf, sizeof(buf), "%.4f,%d,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%d\n", t, tr->id, pos[0], pos[1], vel[0], vel[1],
                 d > 0 ? 1 : 0, tr->age, tr->update_num, erased ? 1 : 0);
        trk_ << buf;
      }
      if (d > 0) {
        n_upd += d;
        bf::LiveTrack lt;
        lt.id = tr->id; lt.x = pos[0]; lt.y = pos[1]; lt.vx = vel[0]; lt.vy = vel[1]; lt.z = pos[2];
        // enclosing circle of the cluster FAPP last matched to this tracker (FAPP_extent.patch); 0 = none recorded -> planner config radius
        auto ex = mr_.tracker_extent_xy_.find(tr->id);
        lt.radius = ex == mr_.tracker_extent_xy_.end() ? 0.0 : 0.5 * ex->second;
        pubs.push_back(lt);
      }
    };

    for (auto& tr : mr_.trackers) {
      cur.insert(tr.get());
      auto it = prev_.find(tr.get());
      if (it == prev_.end()) {
        ++n_new;
        emit(tr, 0, false);
        if (tr->update_num > 0) ++n_oob;
      } else {
        emit(tr, it->second.second, false);
      }
    }
    for (auto& kv : prev_) {
      if (!cur.count(kv.first)) {
        ++n_erased;
        emit(kv.second.first, kv.second.second, true);
      }
    }
    // new snapshot (shared_ptr copies keep erased trackers readable until the next hook)
    prev_.clear();
    for (auto& tr : mr_.trackers) prev_[tr.get()] = std::make_pair(tr, tr->update_num);

    upd_total_ += n_upd;
    oob_total_ += n_oob;
    erased_total_ += n_erased;
    if (csv_) {
      snprintf(buf, sizeof(buf), "%.4f,%.4f,%d,%d,%d,%d,%d,%d\n", t, msg->header.stamp.toSec(), cloud_pts,
               (int)mr_.trackers.size(), n_upd, n_new, n_erased, n_oob);
      frm_ << buf;
      trk_.flush();
      frm_.flush();
    }
    if (publish_) pub_.publish(bf::makeArray(msg->header.stamp, frame_id_, pubs));
  }

  void statesCb(const obj_state_msgs::ObjectsStatesConstPtr& m) {
    double t = ros::Time::now().toSec();
    char buf[256];
    for (size_t k = 0; k < m->states.size(); ++k) {
      const auto& s = m->states[k];
      snprintf(buf, sizeof(buf), "%.4f,%ld,%zu,%.6f,%.6f,%.6f,%.6f\n", t, states_msgs_, k, s.position.x, s.position.y,
               s.velocity.x, s.velocity.y);
      sts_ << buf;
    }
    sts_.flush();
    ++states_msgs_;
    states_entries_ += m->states.size();
  }

private:
  MappingRos& mr_;
  std::ofstream trk_, frm_, sts_;
  std::string diag_path_;
  bool csv_ = true, publish_ = false;
  ros::Publisher pub_;
  std::string frame_id_ = "odom";
  std::unordered_map<const Ekf*, std::pair<std::shared_ptr<Ekf>, int>> prev_;
  long calls_ = 0, nonempty_ = 0, order_viol_ = 0, upd_total_ = 0, states_msgs_ = 0, states_entries_ = 0, oob_total_ = 0,
       erased_total_ = 0;
};

int main(int argc, char** argv) {
  // as mapping_node.cpp
  ros::init(argc, argv, "tracker_node");
  ros::NodeHandle nh("~");

  ros::Time::waitForValid();  // sim time: wait for the first /clock

  MappingRos mapping_ros(nh);
  mapping_ros.init();

  FappHook hook(mapping_ros, nh);
  // second slot on the SAME synchronizer, registered after MappingRos' own callback
  mapping_ros.sync_cloud_odom_->registerCallback(
      boost::bind(&FappHook::cloudOdomHook, &hook, boost::placeholders::_1, boost::placeholders::_2));
  ros::NodeHandle gnh;
  ros::Subscriber states_sub;
  if (hook.csvEnabled()) states_sub = gnh.subscribe("/states", 100, &FappHook::statesCb, &hook);

  ros::spin();
  return 0;
}
