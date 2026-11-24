std_msgs/Header header
bool success
float32 solve_time_ms
float32 cost
string status_text
int32 exit_flag   # solver exit flag of this solve (1 = success; acados/Forces codes, see exit_text); -1 = not solved
string exit_text  # Solver::explainExitFlag(exit_flag)
int32 n_guidance  # T-MPC: guidance trajectories (topology classes, <= n_paths) found this cycle; -1 = not computed / no guidance module
int32 best_solver # T-MPC: index into the solver_* arrays of the solution that was used; -1 = none succeeded
int32 best_class  # T-MPC: topology class of that solution (2*n_paths = the unguided T-MPC++ solver); -1 = none
int32[] solver_exit_codes  # per parallel solver (guided 0..n_paths-1, unguided last): exit code, -1 = not run this cycle
int32[] solver_classes     # topology class each solver was guided by (2*n_paths = unguided), -1 = not run
float32[] solver_objectives # objective used for the selection, NaN = not run
