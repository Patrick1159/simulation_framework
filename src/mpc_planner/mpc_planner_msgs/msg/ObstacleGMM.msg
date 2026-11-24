# ID for obstacle association
int32 id

# Current pose of the obstacle
geometry_msgs/Pose pose

# List of Gaussians and their probabilities
mpc_planner_msgs/Gaussian[] gaussians
float64[] probabilities

# Per-obstacle disc radius the planner uses for this obstacle (enclosing circle of its footprint)
float64 radius  # [m] per-obstacle disc radius; <= 0: use the planner config obstacle_radius
