// global_planner_node: the stock ROS `global_planner/planner` executable (global_planner/src/plan_node.cpp: GlobalPlanner + Costmap2DROS,
// navfn/MakeNavPlan service ~make_plan, planner params under ~planner, costmap under ~costmap) with ONE addition:
//   ~clear_obstacle_layers (std_srvs/Trigger): empties every ObstacleLayer / VoxelLayer of the costmap (the static layer and the inflation layer are
//   untouched) and forces the next update cycle to rebuild the master grid over the WHOLE map, so that marks the layer no longer holds really
//   disappear from the master grid (the master grid is only reset inside the update bounds, and the bounds of an emptied layer do not cover the old marks).
//   After the call the layer holds only what the next update cycle marks from the observation buffers (the newest cloud) and from the clouds that
//   arrive afterwards. This is the costmap_2d layer reset (Layer::reset()), as move_base's clear_costmaps / Costmap2DROS::resetLayers do it, restricted
//   to the obstacle layers and made whole-map.
// plan_node.cpp is BSD-licensed (Willow Garage); the planner class is copied from it unchanged except for the added service.
#include <global_planner/planner_core.h>
#include <navfn/MakeNavPlan.h>
#include <std_srvs/Trigger.h>
#include <boost/shared_ptr.hpp>
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/costmap_layer.h>
#include <costmap_2d/layer.h>
#include <tf2_ros/transform_listener.h>

namespace cm = costmap_2d;
namespace rm = geometry_msgs;
using std::string;
using std::vector;

namespace global_planner {

class PlannerWithCostmap : public GlobalPlanner {
 public:
  PlannerWithCostmap(string name, cm::Costmap2DROS* cmap)
      : GlobalPlanner(name, cmap->getCostmap(), cmap->getGlobalFrameID()), cmap_(cmap) {
    ros::NodeHandle private_nh("~");
    make_plan_service_ = private_nh.advertiseService("make_plan", &PlannerWithCostmap::makePlanService, this);
    clear_service_ = private_nh.advertiseService("clear_obstacle_layers", &PlannerWithCostmap::clearService, this);
  }

 private:
  bool makePlanService(navfn::MakeNavPlan::Request& req, navfn::MakeNavPlan::Response& resp) {
    vector<rm::PoseStamped> path;
    req.start.header.frame_id = "map";
    req.goal.header.frame_id = "map";
    bool success = makePlan(req.start, req.goal, path);
    resp.plan_found = success;
    if (success) resp.path = path;
    return true;
  }

  bool clearService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& resp) {
    cm::Costmap2D* master = cmap_->getCostmap();
    // LayeredCostmap::updateMap holds the master grid's mutex for a whole update cycle: with it held, no update runs while the layers are reset
    boost::unique_lock<cm::Costmap2D::mutex_t> lock(*(master->getMutex()));
    int n = 0;
    vector<boost::shared_ptr<cm::Layer> >* plugins = cmap_->getLayeredCostmap()->getPlugins();
    for (size_t i = 0; i < plugins->size(); ++i) {
      const string& nm = (*plugins)[i]->getName();
      if (nm.find("obstacle") == string::npos && nm.find("voxel") == string::npos) continue;
      boost::shared_ptr<cm::CostmapLayer> cl = boost::dynamic_pointer_cast<cm::CostmapLayer>((*plugins)[i]);
      if (!cl) { ROS_ERROR("layer %s is not a CostmapLayer, not cleared", nm.c_str()); continue; }
      cl->reset();   // ObstacleLayer::reset: deactivate (unsubscribe), resetMaps (empty grid), activate (resubscribe, observation buffers keep their newest cloud)
      cl->addExtraBounds(master->getOriginX(), master->getOriginY(), master->getOriginX() + master->getSizeInMetersX(),
                         master->getOriginY() + master->getSizeInMetersY());   // next update: bounds = whole map, master reset + static layer re-copied everywhere
      ++n;
    }
    resp.success = n > 0;
    resp.message = "cleared " + std::to_string(n) + " obstacle layer(s)";
    return true;
  }

  cm::Costmap2DROS* cmap_;
  ros::ServiceServer make_plan_service_, clear_service_;
};

}  // namespace global_planner

int main(int argc, char** argv) {
  ros::init(argc, argv, "global_planner");
  tf2_ros::Buffer buffer(ros::Duration(10));
  tf2_ros::TransformListener tf(buffer);
  cm::Costmap2DROS lcr("costmap", buffer);
  global_planner::PlannerWithCostmap planner("planner", &lcr);
  ros::spin();
  return 0;
}
