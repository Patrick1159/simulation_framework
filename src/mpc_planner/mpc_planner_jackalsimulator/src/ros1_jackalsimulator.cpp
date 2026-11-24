#include <mpc_planner_jackalsimulator/ros1_jackalsimulator.h>

#include <mpc_planner/planner.h>

#include <mpc_planner/data_preparation.h>

#include <mpc_planner_util/parameters.h>
#include <mpc_planner_util/load_yaml.hpp>

#include <ros_tools/visuals.h>
#include <ros_tools/logging.h>
#include <ros_tools/convertions.h>
#include <ros_tools/math.h>
#include <ros_tools/data_saver.h>

#include <ros_tools/profiling.h>

#include <std_msgs/Float64MultiArray.h>

#include <algorithm>
#include <chrono>
#include <limits>

using namespace MPCPlanner;

JackalPlanner::JackalPlanner(ros::NodeHandle &nh)
{
    LOG_INFO("Started Jackal Planner");

    Configuration::getInstance().initialize(SYSTEM_CONFIG_PATH(__FILE__, "settings")); // Initialize the configuration

    // Per-run override of the reference velocity (private ROS param ~reference_velocity), so a sweep needs no yaml edit.
    // All readers (mpc_base weights, contouring, guidance_constraints) read CONFIG["weights"]["reference_velocity"] after this point.
    {
        ros::NodeHandle nh_priv("~");
        double vref_override;
        const double vref_yaml = CONFIG["weights"]["reference_velocity"].as<double>();
        if (nh_priv.getParam("reference_velocity", vref_override))
        {
            CONFIG["weights"]["reference_velocity"] = vref_override;
            LOG_INFO("reference_velocity overridden by ROS param: " << vref_override << " (yaml: " << vref_yaml << ")");
        }
        LOG_INFO("reference_velocity in use: " << CONFIG["weights"]["reference_velocity"].as<double>());
    }

    // ONE robot disc: settings.yaml `robot_radius` is the only radius (ellipsoid/guidance/decomp constraints, guidance planner via
    // robot_area, decomp offset, visualisation). The robot is a cylinder (TurtleBot3-Burger type, Arena entity scot_disc), so a single
    // zero-offset disc is exact. `robot.length/width` are derived from it (they used to define a second, different radius = width/2).
    ROSTOOLS_ASSERT(CONFIG["n_discs"].as<int>() == 1, "the cylindrical robot is modelled with n_discs = 1");
    {
        const double robot_radius = CONFIG["robot_radius"].as<double>();
        CONFIG["robot"]["length"] = 2. * robot_radius;
        CONFIG["robot"]["width"] = 2. * robot_radius;
        _data.robot_area = {Disc(0., robot_radius)};
        LOG_INFO("robot disc radius (settings.yaml robot_radius): " << robot_radius << " m");
    }

    _planner = std::make_unique<Planner>(); // Initialize the planner

    initializeSubscribersAndPublishers(nh); // Initialize the ROS interface

    startEnvironment(); // Start the simulation

    _reconfigure = std::make_unique<JackalsimulatorReconfigure>(); // Initialize RQT reconfigure

    RosTools::Instrumentor::Get().BeginSession("mpc_planner_jackalsimulator");

    // Start the control loop
    _timer = nh.createTimer(
        ros::Duration(1.0 / CONFIG["control_frequency"].as<double>()),
        &JackalPlanner::loop,
        this);

    LOG_DIVIDER();
}

JackalPlanner::~JackalPlanner()
{
    LOG_INFO("Stopped Jackal Planner");
    BENCHMARKERS.print();
    RosTools::Instrumentor::Get().EndSession();
}

void JackalPlanner::initializeSubscribersAndPublishers(ros::NodeHandle &nh)
{
    LOG_INFO("initializeSubscribersAndPublishers");

    /** @note Topics are mapped in the launch file! */
    _state_sub = nh.subscribe<nav_msgs::Odometry>(
        "/input/state", 5,
        boost::bind(&JackalPlanner::stateCallback, this, _1));

    _state_pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(
        "/input/state_pose", 5,
        boost::bind(&JackalPlanner::statePoseCallback, this, _1));

    _goal_sub = nh.subscribe<geometry_msgs::PoseStamped>(
        "/input/goal", 1,
        boost::bind(&JackalPlanner::goalCallback, this, _1));

    _path_sub = nh.subscribe<nav_msgs::Path>(
        "/input/reference_path", 1,
        boost::bind(&JackalPlanner::pathCallback, this, _1));

    _obstacle_sim_sub = nh.subscribe<mpc_planner_msgs::ObstacleArray>(
        "/input/obstacles", 1,
        boost::bind(&JackalPlanner::obstacleCallback, this, _1));

    // Static channel (absolute-name remap in the launch file): costmap_2d_node's OccupancyGrid built from perception only
    _costmap_sub = nh.subscribe<nav_msgs::OccupancyGrid>(
        "/input/costmap", 1,
        boost::bind(&JackalPlanner::costmapCallback, this, _1));
    _costmap_timeout = CONFIG["decomp"]["costmap_timeout"].as<double>();
    _costmap_stats_pub = nh.advertise<std_msgs::Float64MultiArray>("/mpc/costmap_stats", 10);

    _cmd_pub = nh.advertise<geometry_msgs::Twist>(
        "/output/command", 1);

    _pose_pub = nh.advertise<geometry_msgs::PoseStamped>(
        "/output/pose", 1);

    // Absolute topic: consumed by exp/scripts/stats_viz/calc_planning_metrics.py
    _status_pub = nh.advertise<mpc_nav::MPCStatus>("/mpc/status", 10);

}

void JackalPlanner::startEnvironment()
{
    _enable_output = CONFIG["enable_output"].as<bool>();

    // Initialize simulation utilities
    _timeout_timer.setDuration(60.);
    _timeout_timer.start();
    for (int i = 0; i < CAMERA_BUFFER; i++)
    {
        _x_buffer[i] = 0.;
        _y_buffer[i] = 0.;
    }

    LOG_INFO("Environment ready (no pedestrian simulator).");
}

bool JackalPlanner::objectiveReached()
{
    // Upstream demo condition "x > 25 -> reset the simulation" removed (SCOT harness, 2026-11-08): the Arena harness ends every run itself
    // (arena_wait.py), and a robot that starts or drives at x > 25 in world coordinates (map_empty library scenes) made the planner reset at
    // every loop, so it never solved (mpc_status_msgs = 0, robot static). Runs that never reach x > 25 behave exactly as before.
    return false;
    // return RosTools::distance(_state.getPos(), Eigen::Vector2d(24., 24.)) < 4.0; // Diagonal
}

void JackalPlanner::loop(const ros::TimerEvent &event)
{
    (void)event;

    _data.planning_start_time = std::chrono::system_clock::now();

    LOG_DEBUG("============= Loop =============");

    if (_timeout_timer.hasFinished()) // Timeout
        reset(false);

    if (objectiveReached()) // Objective reached
    {
        reset();
        // BENCHMARKERS.print();
    }

    // Print the state
    if (CONFIG["debug_output"].as<bool>())
        _state.print();

    auto &loop_benchmarker = BENCHMARKERS.getBenchmarker("loop");
    loop_benchmarker.start();

    // Static channel: a stale costmap is NOT replaced by an old one. Without a fresh costmap the planner has no static data,
    // solveMPC reports "data missing" and the loop brakes (the failure shows in /mpc/status and the metrics).
    if (_costmap)
    {
        const double age = (ros::Time::now() - _costmap_received).toSec();
        std_msgs::Float64MultiArray cs;
        cs.data = {ros::Time::now().toSec(), (ros::Time::now() - _costmap_stamp).toSec(), (_costmap_received - _costmap_stamp).toSec(),
                   (double)_costmap_lethal};
        _costmap_stats_pub.publish(cs);
        if (age > _costmap_timeout)
        {
            if (_data.costmap != nullptr)
                LOG_WARN("costmap older than " << _costmap_timeout << " s (age " << age << " s): planner has no static data until a new one arrives");
            _data.costmap = nullptr;
        }
        else
            _data.costmap = _costmap.get();
    }

    const auto solve_t0 = std::chrono::steady_clock::now();
    auto output = _planner->solveMPC(_state, _data); // Main MPC Function
    const double solve_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - solve_t0).count();

    if (_planner->isDataReady()) // skip loops where solveMPC returned before solving (missing goal/obstacles)
    {
        mpc_nav::MPCStatus status_msg;
        status_msg.header.stamp = ros::Time::now();
        status_msg.header.frame_id = "odom";
        status_msg.success = output.success;
        status_msg.solve_time_ms = static_cast<float>(solve_time_ms); // wall clock around solveMPC
        status_msg.cost = std::numeric_limits<float>::quiet_NaN();    // solver cost not exposed by Planner
        status_msg.status_text = output.success ? "ok" : "infeasible";
        status_msg.exit_flag = output.exit_flag;   // solver exit code and its explanation (logging only, no effect on the control)
        status_msg.exit_text = output.exit_text;
        // T-MPC diagnostics (logging only): guidance classes found, selected solver / class, every parallel solver's exit code
        status_msg.n_guidance = output.guidance.n_guidance;
        status_msg.best_solver = output.guidance.best_solver;
        status_msg.best_class = output.guidance.best_class;
        status_msg.solver_exit_codes.assign(output.guidance.solver_exit_codes.begin(), output.guidance.solver_exit_codes.end());
        status_msg.solver_classes.assign(output.guidance.solver_classes.begin(), output.guidance.solver_classes.end());
        status_msg.solver_objectives.assign(output.guidance.solver_objectives.begin(), output.guidance.solver_objectives.end());
        _status_pub.publish(status_msg);
    }

    LOG_MARK("Success: " << output.success);

    geometry_msgs::Twist cmd;
    if (_enable_output && output.success) // Retrieve the MPC input
    {

        cmd.linear.x = _planner->getSolution(1, "v");  // = x1
        cmd.angular.z = _planner->getSolution(0, "w"); // = u0
        LOG_VALUE_DEBUG("Commanded v", cmd.linear.x);
        LOG_VALUE_DEBUG("Commanded w", cmd.angular.z);
    }
    else // Braking input
    {
        double deceleration = CONFIG["deceleration_at_infeasible"].as<double>();
        double velocity_after_braking;
        double velocity;
        double dt = 1. / CONFIG["control_frequency"].as<double>();

        velocity = _state.get("v");
        velocity_after_braking = velocity - deceleration * dt; // Brake with the given deceleration
        cmd.linear.x = std::max(velocity_after_braking, 0.);   // Don't drive backwards when braking
        cmd.angular.z = 0.0;
    }
    _cmd_pub.publish(cmd);

    publishPose();
    publishCamera();

    loop_benchmarker.stop();

    if (CONFIG["recording"]["enable"].as<bool>()) // Record data
    {
        if (output.success) // Save control inputs
        {
            auto &data_saver = _planner->getDataSaver();
            data_saver.AddData("input_a", _state.get("a"));
            data_saver.AddData("input_v", _planner->getSolution(1, "v"));
            data_saver.AddData("input_w", _planner->getSolution(0, "w"));
        }

        _planner->saveData(_state, _data);
    }

    _planner->visualize(_state, _data);
    visualize();

    LOG_DEBUG("============= End Loop =============");
}

void JackalPlanner::stateCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    _state.set("x", msg->pose.pose.position.x);
    _state.set("y", msg->pose.pose.position.y);
    _state.set("psi", RosTools::quaternionToAngle(msg->pose.pose.orientation));
    _state.set("v", std::sqrt(std::pow(msg->twist.twist.linear.x, 2.) + std::pow(msg->twist.twist.linear.y, 2.)));

    if (std::abs(msg->pose.pose.orientation.x) > (M_PI / 8.) || std::abs(msg->pose.pose.orientation.y) > (M_PI / 8.))
    {
        LOG_WARN("Detected flipped robot. Resetting.");
        reset(false); // Reset without success
    }
}

void JackalPlanner::statePoseCallback(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
    _state.set("x", msg->pose.position.x);
    _state.set("y", msg->pose.position.y);
    _state.set("psi", msg->pose.orientation.z);
    _state.set("v", msg->pose.position.z); // Encoded here in this case

    if (std::abs(msg->pose.orientation.x) > (M_PI / 8.) || std::abs(msg->pose.orientation.y) > (M_PI / 8.))
    {
        LOG_ERROR("Detected flipped robot. Resetting.");
        reset(false); // Reset without success
    }
}

void JackalPlanner::goalCallback(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
    LOG_DEBUG("Goal callback");
    _data.goal(0) = msg->pose.position.x;
    _data.goal(1) = msg->pose.position.y;
    _data.goal_received = true;
}

bool JackalPlanner::isPathTheSame(const nav_msgs::Path::ConstPtr &msg)
{
    // Check if the path is the same
    if (_data.reference_path.x.size() != msg->poses.size())
        return false;

    // Check up to the first two points
    int num_points = std::min(2, (int)_data.reference_path.x.size());
    for (int i = 0; i < num_points; i++)
    {
        if (!_data.reference_path.pointInPath(i, msg->poses[i].pose.position.x, msg->poses[i].pose.position.y))
            return false;
    }
    return true;
}

void JackalPlanner::pathCallback(const nav_msgs::Path::ConstPtr &msg)
{
    LOG_DEBUG("Path callback");

    if (isPathTheSame(msg))
        return;

    _data.reference_path.clear();

    for (auto &pose : msg->poses)
    {
        _data.reference_path.x.push_back(pose.pose.position.x);
        _data.reference_path.y.push_back(pose.pose.position.y);
    }
    _data.reference_path.psi.push_back(0.0);
    _planner->onDataReceived(_data, "reference_path");
}

void JackalPlanner::costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg)
{
    // costmap_2d_node publishes cost scaled to 0..100 (obstacle_layer LETHAL -> 100), -1 unknown (not tracked here).
    // The decomp module treats every cell != FREE_SPACE as occupied, so only >= 50 is turned into LETHAL_OBSTACLE.
    const unsigned int w = msg->info.width, h = msg->info.height;
    if (w == 0 || h == 0 || msg->data.size() != (size_t)w * h)
    {
        LOG_WARN("empty or inconsistent costmap message ignored");
        return;
    }
    // A fresh Costmap2D per message (origin = world position of the lower-left corner of cell (0,0), as in OccupancyGrid; the
    // rolling window moves the origin every update). 280 x 280 cells = 78 kB.
    _costmap = std::make_unique<costmap_2d::Costmap2D>(w, h, msg->info.resolution, msg->info.origin.position.x, msg->info.origin.position.y);

    unsigned char *cells = _costmap->getCharMap(); // row-major, index = y * size_x + x, same layout as OccupancyGrid
    int lethal = 0;
    for (size_t i = 0; i < msg->data.size(); i++)
    {
        const bool occ = msg->data[i] >= 50;
        cells[i] = occ ? costmap_2d::LETHAL_OBSTACLE : costmap_2d::FREE_SPACE;
        lethal += occ;
    }
    _costmap_lethal = lethal;
    _costmap_stamp = msg->header.stamp;
    _costmap_received = ros::Time::now();
}

// Per-obstacle disc radius: the message value when > 0, else the planner config obstacle_radius
// (old publishers and bags leave the field at 0, so they behave as before).
static double obstacleRadius(const mpc_planner_msgs::ObstacleGMM &obstacle)
{
    return obstacle.radius > 0. ? obstacle.radius : CONFIG["obstacle_radius"].as<double>();
}

void JackalPlanner::obstacleCallback(const mpc_planner_msgs::ObstacleArray::ConstPtr &msg)
{
    _data.dynamic_obstacles.clear();

    const double eps = CONFIG["probabilistic"]["risk"].as<double>();

    for (auto &obstacle : msg->obstacles)
    {
        if (obstacle.probabilities.size() == 0 || obstacle.gaussians.size() == 0) // No Predictions!
        {
            _data.dynamic_obstacles.emplace_back(
                obstacle.id,
                Eigen::Vector2d(obstacle.pose.position.x, obstacle.pose.position.y),
                RosTools::quaternionToAngle(obstacle.pose),
                obstacleRadius(obstacle));
            continue;
        }

        // Mixture: every mode with enough probability becomes its own Gaussian pseudo-obstacle with the
        // risk eps_h = eps / (M_kept * p_h) (SCOT mixture chance constraint, n1_upgrade_plan 3.7).
        // M_kept = number of modes with eps / (M * p_h) < 1. Modes with eps_h >= 1 are not avoided at all.
        // One mode with p = 1 gives eps_h = eps, i.e. the previous single-mode behaviour.
        const size_t n_modes = std::min(obstacle.probabilities.size(), obstacle.gaussians.size());
        size_t m_kept = 0;
        for (size_t h = 0; h < n_modes; h++)
        {
            if (obstacle.probabilities[h] > 0. && eps / (double(n_modes) * obstacle.probabilities[h]) < 1.)
                m_kept++;
        }

        for (size_t h = 0; h < n_modes; h++)
        {
            if (m_kept == 0 || !(obstacle.probabilities[h] > 0.))
                continue;
            const double eps_h = eps / (double(m_kept) * obstacle.probabilities[h]);
            if (eps_h >= 1.)
                continue;

            const auto &mode = obstacle.gaussians[h];

            // Current position of THIS mode. Modes of one track can start at different positions (e.g. keep vs
            // swap hypotheses), so obstacle.pose (the first mode) is not used for h > 0. The SCOT adapter sends
            // poses at now + (k+1)*dt of a constant-velocity mode, so now = 2*p0 - p1 exactly.
            Eigen::Vector2d mode_now(obstacle.pose.position.x, obstacle.pose.position.y);
            const auto &mp = mode.mean.poses;
            if (h > 0 && mp.size() >= 2)
                mode_now = Eigen::Vector2d(2. * mp[0].pose.position.x - mp[1].pose.position.x,
                                           2. * mp[0].pose.position.y - mp[1].pose.position.y);

            // Save the obstacle (index, position, orientation, radius); index is made unique after the loop
            _data.dynamic_obstacles.emplace_back(
                obstacle.id,
                mode_now,
                RosTools::quaternionToAngle(obstacle.pose),
                obstacleRadius(obstacle));
            auto &dynamic_obstacle = _data.dynamic_obstacles.back();
            dynamic_obstacle.risk = eps_h;

            // Save the prediction
            dynamic_obstacle.prediction = Prediction(PredictionType::GAUSSIAN);

            for (size_t k = 0; k < mode.mean.poses.size(); k++)
            {
                // Add prediction at time step k (position, orientation, major/minor bivariate Gaussian size)
                dynamic_obstacle.prediction.modes[0].emplace_back(
                    Eigen::Vector2d(mode.mean.poses[k].pose.position.x, mode.mean.poses[k].pose.position.y),
                    RosTools::quaternionToAngle(mode.mean.poses[k].pose.orientation),
                    mode.major_semiaxis[k],
                    mode.minor_semiaxis[k]);
            }

            if (mode.major_semiaxis.back() == 0. || !CONFIG["probabilistic"]["enable"].as<bool>()) // If uncertainty is zero
                dynamic_obstacle.prediction.type = PredictionType::DETERMINISTIC;
            else
                dynamic_obstacle.prediction.type = PredictionType::GAUSSIAN;
        }
    }
    // Pseudo-obstacles of one track share its id; give every obstacle a unique index (as ensureObstacleSize does
    // when it truncates), so guidance and visualisation never see duplicate indices.
    for (size_t i = 0; i < _data.dynamic_obstacles.size(); i++)
        _data.dynamic_obstacles[i].index = static_cast<int>(i);
    ensureObstacleSize(_data.dynamic_obstacles, _state); // Ensure that there are `max_obstacles` obstacles (possibly adding dummies)

    if (CONFIG["probabilistic"]["propagate_uncertainty"].as<bool>())
        propagatePredictionUncertainty(_data.dynamic_obstacles);

    _planner->onDataReceived(_data, "dynamic obstacles"); // Call modules that need this data
}

void JackalPlanner::visualize() // Function to visualize anything in this wrapper
{
    auto &publisher = VISUALS.getPublisher("angle");
    auto &line = publisher.getNewLine();

    line.addLine(Eigen::Vector2d(_state.get("x"), _state.get("y")),
                 Eigen::Vector2d(_state.get("x") + 1.0 * std::cos(_state.get("psi")), _state.get("y") + 1.0 * std::sin(_state.get("psi"))));
    publisher.publish();
}

void JackalPlanner::reset(bool success)
{
    LOG_MARK("Resetting");

    for (int i = 0; i < CAMERA_BUFFER; i++)
    {
        _x_buffer[i] = 0.;
        _y_buffer[i] = 0.;
    }

    ros::Duration(1.0 / CONFIG["control_frequency"].as<double>()).sleep();

    _planner->reset(_state, _data, success);

    _timeout_timer.start();
}

void JackalPlanner::publishPose() // Used for the social forces model to avoid the robot
{
    geometry_msgs::PoseStamped pose;
    pose.pose.position.x = _state.get("x");
    pose.pose.position.y = _state.get("y");
    pose.pose.orientation = RosTools::angleToQuaternion(_state.get("psi"));

    pose.header.stamp = ros::Time::now();
    pose.header.frame_id = "map";

    _pose_pub.publish(pose);
}

void JackalPlanner::publishCamera() // For a smoothened RViz camera
{
    geometry_msgs::TransformStamped msg;
    msg.header.stamp = ros::Time::now();

    if ((msg.header.stamp - _prev_stamp) < ros::Duration(0.5 / CONFIG["control_frequency"].as<double>()))
        return;

    _prev_stamp = msg.header.stamp;

    msg.header.frame_id = "map";
    msg.child_frame_id = "camera";

    // Smoothen the camera
    for (int i = 0; i < CAMERA_BUFFER - 1; i++)
    {
        _x_buffer[i] = _x_buffer[i + 1];
        _y_buffer[i] = _y_buffer[i + 1];
    }
    _x_buffer[CAMERA_BUFFER - 1] = _state.get("x");
    _y_buffer[CAMERA_BUFFER - 1] = _state.get("y");
    double camera_x = 0., camera_y = 0.;
    for (int i = 0; i < CAMERA_BUFFER; i++)
    {
        camera_x += _x_buffer[i];
        camera_y += _y_buffer[i];
    }
    msg.transform.translation.x = camera_x / (double)CAMERA_BUFFER;
    msg.transform.translation.y = camera_y / (double)CAMERA_BUFFER;
    msg.transform.translation.z = 0.0;
    msg.transform.rotation.x = 0;
    msg.transform.rotation.y = 0;
    msg.transform.rotation.z = 0;
    msg.transform.rotation.w = 1;

    _camera_pub.sendTransform(msg);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, ros::this_node::getName());

    ros::NodeHandle nh;
    auto jackal_planner = std::make_shared<JackalPlanner>(nh);
    VISUALS.init(&nh);

    ros::spin();

    BENCHMARKERS.print();

    return 0;
}