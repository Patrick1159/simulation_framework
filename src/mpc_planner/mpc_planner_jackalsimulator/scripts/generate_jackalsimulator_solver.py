#!/usr/bin/python3

import os
import sys
import numpy as np

sys.path.append(os.path.join(sys.path[0], "..", "..", "solver_generator"))
sys.path.append(os.path.join(sys.path[0], "..", "..", "mpc_planner_modules", "scripts"))

# SET YOUR FORCES PATH HERE (can also be in PYTHONPATH)
forces_path = os.path.join(os.path.expanduser("~"), "forces_pro_client")
sys.path.append(forces_path)

from util.files import load_settings, get_current_package
from control_modules import ModuleManager
from generate_solver import generate_solver

# Import modules here from mpc_planner_modules
from mpc_base import MPCBaseModule
from contouring import ContouringModule
from curvature_aware_contouring import CurvatureAwareContouringModule
from goal_module import GoalModule
from path_reference_velocity import PathReferenceVelocityModule

from ellipsoid_constraints import EllipsoidConstraintModule
from gaussian_constraints import GaussianConstraintModule
from guidance_constraints import GuidanceConstraintModule
from linearized_constraints import LinearizedConstraintModule
from decomp_constraints import DecompConstraintModule
from scenario_constraints import ScenarioConstraintModule

# Import solver models that you want to use
from solver_model import ContouringSecondOrderUnicycleModel, ContouringSecondOrderUnicycleModelWithSlack
from solver_model import ContouringSecondOrderUnicycleModelCurvatureAware


def configuration_no_obstacles(settings):
    modules = ModuleManager()
    model = ContouringSecondOrderUnicycleModel()

    # You can manually set state/input bounds
    # lower_bound = [-2.0, -0.8, -2000.0, -2000.0, -np.pi * 2, -1.0, -1.0]
    # upper_bound = [2.0, 0.8, 2000.0, 2000.0, np.pi * 2, 3.0, 10000.0]
    # model.set_bounds(lower_bound, upper_bound)

    base_module = modules.add_module(MPCBaseModule(settings))
    base_module.weigh_variable(var_name="a", weight_names="acceleration") # w_a * ||a||_2^2
    base_module.weigh_variable(var_name="w", weight_names="angular_velocity") # w_w * ||w||_2^2

    if not settings["contouring"]["dynamic_velocity_reference"]:
        base_module.weigh_variable(var_name="v",    
                                weight_names=["velocity", "reference_velocity"], 
                                cost_function=lambda x, w: w[0] * (x-w[1])**2) # w_v * ||v - v_ref||_2^2

    modules.add_module(ContouringModule(settings)) # Contouring costs
    if settings["contouring"]["dynamic_velocity_reference"]:
        modules.add_module(PathReferenceVelocityModule(settings)) # Possibly adaptive v_ref

    return model, modules


def configuration_basic(settings):
    model, modules = configuration_no_obstacles(settings)

    modules.add_module(EllipsoidConstraintModule(settings))

    return model, modules


def configuration_safe_horizon(settings):
    modules = ModuleManager()
    model = ContouringSecondOrderUnicycleModelWithSlack()

    # Module that allows for penalization of variables
    base_module = modules.add_module(MPCBaseModule(settings))

    # Penalize ||a||_2^2 and ||w||_2^2
    base_module.weigh_variable(var_name="a", weight_names="acceleration")
    base_module.weigh_variable(var_name="w", weight_names="angular_velocity")
    base_module.weigh_variable(var_name="slack", weight_names="slack", rqt_max_value=10000.0)

    if not settings["contouring"]["dynamic_velocity_reference"]:
        base_module.weigh_variable(var_name="v",    
                                weight_names=["velocity", "reference_velocity"], 
                                cost_function=lambda x, w: w[0] * (x-w[1])**2) # w_v * ||v - v_ref||_2^2

    modules.add_module(ContouringModule(settings)) # Contouring costs
    if settings["contouring"]["dynamic_velocity_reference"]:
        modules.add_module(PathReferenceVelocityModule(settings)) # Possibly adaptive v_ref

    modules.add_module(ScenarioConstraintModule(settings))
    return model, modules


def configuration_tmpc(settings):
    model, modules = configuration_no_obstacles(settings)

    modules.add_module(GuidanceConstraintModule(
        settings, 
        constraint_submodule=EllipsoidConstraintModule # This configures the obstacle avoidance used in each planner
    ))
    # modules.add_module(GuidanceConstraintModule(settings, constraint_submodule=GaussianConstraintModule))

    return model, modules


def configuration_tmpc_static(settings):
    """T-MPC + perception-based static obstacles (DecompUtil half-spaces from the costmap, hard with a slack variable).

    Same objective, dynamics bounds and guidance constraints as `tmpc`; adds DecompConstraintModule, whose constraints
    a x <= b + slack share ONE slack state (weight `weights.slack`, 10000: the half-spaces are violated only when infeasible).
    """
    modules = ModuleManager()
    model = ContouringSecondOrderUnicycleModelWithSlack()

    base_module = modules.add_module(MPCBaseModule(settings))
    base_module.weigh_variable(var_name="a", weight_names="acceleration")
    base_module.weigh_variable(var_name="w", weight_names="angular_velocity")
    base_module.weigh_variable(var_name="slack", weight_names="slack")
    if not settings["contouring"]["dynamic_velocity_reference"]:
        base_module.weigh_variable(var_name="v",
                                   weight_names=["velocity", "reference_velocity"],
                                   cost_function=lambda x, w: w[0] * (x - w[1]) ** 2)

    modules.add_module(ContouringModule(settings))
    if settings["contouring"]["dynamic_velocity_reference"]:
        modules.add_module(PathReferenceVelocityModule(settings))

    modules.add_module(GuidanceConstraintModule(settings, constraint_submodule=EllipsoidConstraintModule))
    modules.add_module(DecompConstraintModule(settings))
    return model, modules


def configuration_lmpcc(settings):
    modules = ModuleManager()
    model = ContouringSecondOrderUnicycleModel()

    # Penalize ||a||_2^2 and ||w||_2^2
    base_module = modules.add_module(MPCBaseModule(settings))
    base_module.weigh_variable(var_name="a", weight_names="acceleration")
    base_module.weigh_variable(var_name="w", weight_names="angular_velocity")

    # modules.add_module(ContouringModule(settings))
    modules.add_module(GoalModule(settings))

    modules.add_module(PathReferenceVelocityModule(settings))

    modules.add_module(EllipsoidConstraintModule(settings))

    return model, modules


settings = load_settings()

# model, modules = configuration_basic(settings)
# model, modules = configuration_no_obstacles(settings)

# Select the configuration with env var MPC_CONFIG (default: lmpcc_goal).
#   lmpcc_goal : goal-tracking LMPCC (GoalModule + EllipsoidConstraint), goal from /move_base_simple/goal
#   lmpcc      : contouring + EllipsoidConstraint (needs a reference path)
#   tmpc       : contouring + GuidanceConstraint(Ellipsoid) + DecompConstraint (static half-spaces from a costmap, needs
#                data.costmap = /input/costmap OccupancyGrid) -- since 2026-11-07 (static channel)
#   tmpc_nostatic : the previous tmpc (contouring + GuidanceConstraint(Ellipsoid) only), the no-static-channel ablation
#   (needs a reference path)
CONFIGURATIONS = {
    "lmpcc_goal": configuration_lmpcc,
    "lmpcc": configuration_basic,
    "tmpc": configuration_tmpc_static,
    "tmpc_nostatic": configuration_tmpc,
}
config_name = os.environ.get("MPC_CONFIG", "lmpcc_goal") or "lmpcc_goal"
if config_name not in CONFIGURATIONS:
    sys.exit("ERROR: unknown MPC_CONFIG '%s' (allowed: %s)" % (config_name, ", ".join(CONFIGURATIONS)))
print("Generating solver with MPC_CONFIG=%s" % config_name)
model, modules = CONFIGURATIONS[config_name](settings)

# NOTE: SH-MPC - MPC incorporating non Gaussian uncertainty in obstacle motion. 
# More configuration parameters in `scenario_module/config/params.yaml`
# model, modules = configuration_safe_horizon(settings)

generate_solver(modules, model, settings)

# Record the chosen config at the workspace root (directory containing src/).
_ws_root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", ".."))
with open(os.path.join(_ws_root, ".planner_config"), "w") as _f:
    _f.write(config_name + "\n")
exit(0)
