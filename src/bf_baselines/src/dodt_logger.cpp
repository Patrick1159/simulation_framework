/*
  dodt_logger.cpp -- NATIVE DODT (onboard_detector, Xu et al.) with a CSV logger of what it hands to its planner.

  The detector is constructed exactly as onboard_detector/src/detector_node.cpp does it (global NodeHandle, params under
  /onboard_detector, same node name).  A second timer, running in the same single-threaded spinner, calls the public
  user API  getDynamicObstacles(boxes, robotSize = 0)  and writes one CSV row per dynamic box:

      t,track_id,x,y,vx,vy,wx,wy

  t        ros::Time::now() (sim time under rosbag play --clock) of the logger tick that first saw this output
  track_id box.id.  In this source (patched v1 tree, kalmanFilterAndUpdateHist) it is a persistent track id: a new
           history gets ++globalTrackID_, a matched history inherits boxHist_[bestMatch][0].id.  (Upstream stores the
           detection index here, which is not persistent.)  Association has NO one-to-one constraint, so two detections
           can inherit the same id in one frame, and DODT drops unmatched histories at once (no coasting): an object that
           is missed for one detection tick gets a NEW id when it re-appears.
  x,y      KF position of the box centre (world/odom frame), vx,vy KF velocity (m/s), from the 6-state constant-
           acceleration filter (kalmanFilterMatrixAcc)
  wx,wy    x_width / y_width of the box WITHOUT robot size (robotSize = 0 here; a planner would add its own)

  Consecutive identical outputs are not repeated.  The logger runs at ~200 Hz sim time so the output latency vs the
  classification timer is <= 5 ms.  Extra files: <prefix>_tracked.csv (all tracked boxes incl. non-dynamic, with
  is_dynamic and history length), <prefix>_diag.txt written at shutdown (timer lag statistics).

  Access to trackedBBoxes_/boxHist_ (private) uses -fno-access-control for this TU only.  No third-party file is edited.

  LIVE MODE (param ~publish_tracks:=true; closed-loop front end, see launch/dodt_live.launch): in addition the node publishes
  frontend_msgs/ScotTrackArray on ~tracks_topic (/frontend/tracks) with EXACTLY the boxes getDynamicObstacles(boxes, 0) returns (box id, centre
  x/y, Vx/Vy), once per classification tick (also when empty).  header.stamp = stamp of the depth image that the most recent DETECTION
  tick processed (= the newest depth image received when that tick ran; DODT's detection/tracking/classification timers are independent
  of image arrival, so a tick may re-process an image and the same stamp can then repeat).  The stamp is read from a second slot on
  DODT's own depth/odom synchronizer (registered after DODT's own slot, same thread).  To publish right after the classification
  tick the four DODT timers (detection, tracking, classification, visualization) are stopped and re-created, in that order and with the same period,
  around DODT's own (private, -fno-access-control) callbacks; the callbacks are called unchanged.  ~csv_log:=false switches the CSV
  poller off.  Nothing is published before the first depth image has arrived (absence = unknown).
*/
#include <ros/ros.h>
#include <onboard_detector/dynamicDetector.h>
#include <bf_baselines/live_common.h>

#include <cmath>
#include <cstdio>
#include <memory>
#include <boost/bind/bind.hpp>
#include <fstream>
#include <string>
#include <vector>
#include <tuple>

using onboardDetector::box3D;

class DodtLogger {
public:
  DodtLogger(onboardDetector::dynamicDetector& det, ros::NodeHandle& pnh) : det_(det) {
    std::string prefix;
    pnh.param<std::string>("out_prefix", prefix, "/tmp/dodt");
    double period;
    pnh.param("log_period", period, 0.005);
    pnh.param("csv_log", csv_, true);
    if (csv_) {
      dyn_.open(prefix + "_native.csv");
      trk_.open(prefix + "_tracked.csv");
      dyn_ << "t,track_id,x,y,vx,vy,wx,wy\n";
      trk_ << "t,track_id,x,y,vx,vy,wx,wy,is_dynamic,hist_len\n";
      diag_path_ = prefix + "_diag.txt";
      timer_ = pnh.createTimer(ros::Duration(period), &DodtLogger::tick, this);
    }
  }

  ~DodtLogger() { if (csv_) writeDiag(); }

  void writeDiag() {
    std::ofstream f(diag_path_);
    f << "ticks " << ticks_ << "\nrows_dynamic " << rows_dyn_ << "\nrows_tracked " << rows_trk_
      << "\nmax_timer_lag_s " << max_lag_ << "\nsum_timer_lag_s " << sum_lag_
      << "\nn_lag_gt_20ms " << n_lag20_ << "\nn_lag_gt_50ms " << n_lag50_ << "\n";
  }

private:
  typedef std::vector<std::tuple<float, float, float, float, float, float, float>> Sig;

  static Sig sigOf(const std::vector<box3D>& b) {
    Sig s;
    for (const auto& x : b) s.emplace_back(x.id, x.x, x.y, x.Vx, x.Vy, x.x_width, x.y_width);
    return s;
  }

  void tick(const ros::TimerEvent& e) {
    ++ticks_;
    double lag = (e.current_real - e.current_expected).toSec();
    if (lag > max_lag_) max_lag_ = lag;
    sum_lag_ += lag;
    if (lag > 0.02) ++n_lag20_;
    if (lag > 0.05) ++n_lag50_;
    double t = ros::Time::now().toSec();

    // what the planner gets: getDynamicObstacles(boxes, robotSize = 0)
    std::vector<box3D> dyn;
    det_.getDynamicObstacles(dyn, Eigen::Vector3d::Zero());
    Sig sd = sigOf(dyn);
    if (!(have_dyn_ && sd == last_dyn_)) {
      char buf[256];
      for (const auto& b : dyn) {
        snprintf(buf, sizeof(buf), "%.4f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", t, (int)b.id, b.x, b.y, b.Vx, b.Vy,
                 b.x_width, b.y_width);
        dyn_ << buf;
        ++rows_dyn_;
      }
      dyn_.flush();
      last_dyn_ = sd;
      have_dyn_ = true;
    }

    // diagnostics: all tracked boxes (private members)
    const auto& tr = det_.trackedBBoxes_;
    Sig st = sigOf(tr);
    if (!(have_trk_ && st == last_trk_)) {
      char buf[256];
      for (size_t i = 0; i < tr.size(); ++i) {
        const box3D& b = tr[i];
        int hl = (i < det_.boxHist_.size()) ? (int)det_.boxHist_[i].size() : -1;
        snprintf(buf, sizeof(buf), "%.4f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d\n", t, (int)b.id, b.x, b.y, b.Vx, b.Vy,
                 b.x_width, b.y_width, (int)b.is_dynamic, hl);
        trk_ << buf;
        ++rows_trk_;
      }
      trk_.flush();
      last_trk_ = st;
      have_trk_ = true;
    }
  }

  onboardDetector::dynamicDetector& det_;
  ros::Timer timer_;
  std::ofstream dyn_, trk_;
  std::string diag_path_;
  Sig last_dyn_, last_trk_;
  bool have_dyn_ = false, have_trk_ = false, csv_ = true;
  long ticks_ = 0, rows_dyn_ = 0, rows_trk_ = 0, n_lag20_ = 0, n_lag50_ = 0;
  double max_lag_ = 0, sum_lag_ = 0;
};

// Live front end: publishes /frontend/tracks right after each classification tick (see header comment).
class DodtLive {
public:
  DodtLive(onboardDetector::dynamicDetector& det, ros::NodeHandle& nh, ros::NodeHandle& pnh) : det_(det) {
    std::string topic;
    pnh.param<std::string>("tracks_topic", topic, "/frontend/tracks");
    pnh.param<std::string>("frame_id", frame_id_, "odom");
    pub_ = nh.advertise<frontend_msgs::ScotTrackArray>(topic, 10);

    // newest depth stamp: second slot on DODT's own (depth, odom) synchronizer (localization_mode 1)
    if (!det_.depthOdomSync_) {
      ROS_FATAL("dodt live: depthOdomSync_ missing (localization_mode must be 1)");
      ros::shutdown();
      return;
    }
    det_.depthOdomSync_->registerCallback(
        boost::bind(&DodtLive::depthCb, this, boost::placeholders::_1, boost::placeholders::_2));

    // re-create the three pipeline timers in DODT's creation order, around DODT's own callbacks
    ros::Duration per(det_.dt_);
    det_.detectionTimer_.stop();
    det_.trackingTimer_.stop();
    det_.classificationTimer_.stop();
    det_.visTimer_.stop();
    det_.detectionTimer_ = nh.createTimer(per, &DodtLive::detectionTick, this);
    det_.trackingTimer_ = nh.createTimer(per, &DodtLive::trackingTick, this);
    det_.classificationTimer_ = nh.createTimer(per, &DodtLive::classificationTick, this);
    // visTimer_ must stay AFTER detection (its publishUVImages reads the detector's images; run before the first detection it
    // segfaults), i.e. it is re-created last, as in DODT's own registerCallback order
    det_.visTimer_ = nh.createTimer(per, &DodtLive::visTick, this);
    ROS_INFO("dodt live: publishing %s every classification tick (period %.4f s), frame_id %s", topic.c_str(), det_.dt_,
             frame_id_.c_str());
  }

private:
  void depthCb(const sensor_msgs::ImageConstPtr& img, const nav_msgs::OdometryConstPtr&) {
    last_depth_stamp_ = img->header.stamp;
    have_depth_ = true;
  }
  void detectionTick(const ros::TimerEvent& e) {
    det_.detectionCB(e);
    if (have_depth_) { proc_stamp_ = last_depth_stamp_; have_proc_ = true; }
  }
  void trackingTick(const ros::TimerEvent& e) { det_.trackingCB(e); }
  void visTick(const ros::TimerEvent& e) { det_.visCB(e); }
  void classificationTick(const ros::TimerEvent& e) {
    det_.classificationCB(e);
    if (!have_proc_) return;
    std::vector<box3D> dyn;
    det_.getDynamicObstacles(dyn, Eigen::Vector3d::Zero());
    std::vector<bf::LiveTrack> trs;
    trs.reserve(dyn.size());
    for (const auto& b : dyn) {
      bf::LiveTrack t;
      t.id = (int)b.id; t.x = b.x; t.y = b.y; t.vx = b.Vx; t.vy = b.Vy; t.z = b.z; t.height = b.z_width;
      t.radius = 0.5 * std::hypot(b.x_width, b.y_width);   // enclosing circle of DODT's own box (robotSize 0: no robot inflation)
      trs.push_back(t);
    }
    pub_.publish(bf::makeArray(proc_stamp_, frame_id_, trs));
  }

  onboardDetector::dynamicDetector& det_;
  ros::Publisher pub_;
  std::string frame_id_;
  ros::Time last_depth_stamp_, proc_stamp_;
  bool have_depth_ = false, have_proc_ = false;
};

int main(int argc, char** argv) {
  // as onboard_detector/src/detector_node.cpp (node name incl. its typo)
  ros::init(argc, argv, "dyanmic_detector_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  ros::Time::waitForValid();  // sim time: wait for the first /clock (the native node does not, we start before the bag)

  onboardDetector::dynamicDetector d(nh);
  DodtLogger logger(d, pnh);
  bool publish = false;
  pnh.param("publish_tracks", publish, false);
  std::unique_ptr<DodtLive> live;
  if (publish) live.reset(new DodtLive(d, nh, pnh));

  ros::spin();
  return 0;
}
