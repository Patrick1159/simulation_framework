#ifndef __ROS1_JACKAL_PLANNER_H__
#define __ROS1_JACKAL_PLANNER_H__

#include <mpc_planner_jackalsimulator/jackalsimulator_reconfigure.h>
#include <mpc_planner_solver/solver_interface.h>
#include <mpc_planner_types/realtime_data.h>

#include <mpc_planner_msgs/ObstacleArray.h>
#include <mpc_nav/MPCStatus.h>

#include <ros_tools/profiling.h>

#include <ros/ros.h>

#include <std_msgs/Float64.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/cost_values.h>
#include <nav_msgs/Path.h>
#include <derived_object_msgs/ObjectArray.h>
#include <sensor_msgs/Joy.h>

#include <tf2_ros/transform_broadcaster.h>

#include <memory>

#define CAMERA_BUFFER 10

using namespace MPCPlanner;

namespace MPCPlanner
{
    class Planner;
}
class JackalPlanner
{
public:
    JackalPlanner(ros::NodeHandle &nh);
    ~JackalPlanner();

    void initializeSubscribersAndPublishers(ros::NodeHandle &nh);

    void startEnvironment();
    bool objectiveReached();

    void loop(const ros::TimerEvent &event);

    void stateCallback(const nav_msgs::Odometry::ConstPtr &msg);
    void statePoseCallback(const geometry_msgs::PoseStamped::ConstPtr &msg); /** @note: Connects to the JackalSimulator */
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);
    void pathCallback(const nav_msgs::Path::ConstPtr &msg);
    void obstacleCallback(const mpc_planner_msgs::ObstacleArray::ConstPtr &msg);
    void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg); /** static channel: perception costmap (/input/costmap) */

    void reset(bool success = true);

    void publishPose();
    void publishCamera();

private:
    std::unique_ptr<Planner> _planner; // MPC

    std::unique_ptr<JackalsimulatorReconfigure> _reconfigure;

    RealTimeData _data; // All planner data
    State _state;       // The robot state

    ros::Timer _timer;

    bool _enable_output{false};

    RosTools::Timer _timeout_timer;

    // Subscribers and publishers
    ros::Subscriber _state_sub, _state_pose_sub;
    ros::Subscriber _goal_sub;
    ros::Subscriber _path_sub;
    ros::Subscriber _obstacle_sub, _obstacle_sim_sub;
    ros::Subscriber _costmap_sub;

    // Static channel: latest costmap (OccupancyGrid -> costmap_2d::Costmap2D, cells >= 50 are LETHAL) and its age bookkeeping
    std::unique_ptr<costmap_2d::Costmap2D> _costmap;
    ros::Time _costmap_stamp;      // header stamp of the latest costmap (publication time of costmap_2d_node)
    ros::Time _costmap_received;   // time the callback ran
    double _costmap_timeout{1.0};  // [s] decomp.costmap_timeout
    ros::Publisher _costmap_stats_pub; /// /mpc/costmap_stats: [stamp, age_at_solve_s, receive_delay_s, n_lethal_cells]
    int _costmap_lethal{0};

    ros::Publisher _cmd_pub;
    ros::Publisher _status_pub; /// per-solve status on /mpc/status (mpc_nav/MPCStatus)
    ros::Publisher _pose_pub;

    tf2_ros::TransformBroadcaster _camera_pub;
    ros::Time _prev_stamp;

    double _x_buffer[CAMERA_BUFFER];
    double _y_buffer[CAMERA_BUFFER];

    bool isPathTheSame(const nav_msgs::Path::ConstPtr &path);

    void visualize();
};

#endif // __ROS1_JACKAL_PLANNER_H__
