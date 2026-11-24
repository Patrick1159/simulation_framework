#ifndef MODULE_DATA_H
#define MODULE_DATA_H

#include <mpc_planner_types/data_types.h>

#include <vector>
#include <memory>

namespace RosTools
{
    class Spline2D;
}

namespace tk
{
    class spline;
}

namespace MPCPlanner
{
    /**
     * Logging only (diag since 2026-11-24): what the guidance module (T-MPC) found and how its parallel solvers ended in one planner cycle.
     * Written by GuidanceConstraints (update / optimize), copied to PlannerOutput and published on /mpc/status. NOTHING in the control path
     * reads these fields.
     */
    struct GuidanceDiag
    {
        int n_guidance{-1};  /// guidance trajectories (topology classes, at most n_paths) the guidance search returned this cycle; -1: not computed
        int best_solver{-1}; /// index into the solver arrays of the solution that was used; -1: no parallel solver succeeded (or no guidance module)
        int best_class{-1};  /// topology class of that solution; 2 * n_paths = the unguided T-MPC++ solver; -1: none
        std::vector<int> solver_exit_codes;      /// per parallel solver, index = planner id (guided 0..n_paths-1, the unguided one last); -1 = not run
        std::vector<int> solver_classes;         /// topology class each solver was guided by (2 * n_paths: unguided), -1 = not run
        std::vector<float> solver_objectives;    /// objective used for the selection (NaN = not run)
    };

    struct ModuleData
    {
        std::vector<StaticObstacle> static_obstacles;

        // These are shared between different modules
        std::shared_ptr<RosTools::Spline2D> path{nullptr};
        std::shared_ptr<tk::spline> path_width_left{nullptr};
        std::shared_ptr<tk::spline> path_width_right{nullptr};
        std::shared_ptr<tk::spline> path_velocity{nullptr};

        int current_path_segment{-1};

        GuidanceDiag guidance_diag; // logging only, see GuidanceDiag

        void reset();
    };
}

#endif // MODULE_DATA_H
