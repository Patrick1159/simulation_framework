# pointcloud_generator

Depth image to world-frame point cloud for FAPP's `mot_mapping` (the FAPP baseline of `src/bf_baselines`): camera-frame points from the
depth image, transformed with the camera pose, range pass-through, voxel filter, Euclidean noise filter and ground cut.

- `processor` (`src/processor.cpp`, `src/pointcloud_process.cpp`): the node; parameters come from `src/bf_baselines/config/pcgen_*.yaml`.
- `scripts/camera_pose.py`: republishes the camera pose from tf for the processor.

Third-party package under the MIT licence (`LICENSE`); its source comments are the original author's.
