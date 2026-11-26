-- Cartographer 2D SLAM: LiDAR + the FCU's odometry (/mavros/local_position/odom,
-- the optical-flow + rangefinder EKF). Includes nidar_2d.lua (all its settings).
--
-- Why: LiDAR-only scan matching cannot tell how far it moved along a long,
-- featureless 1 m corridor. In Gazebo annex5 (2026-11-26, grid run 142326)
-- the SLAM pose slipped 1.3 m behind the drone in ~2 s on a 6 m straight
-- corridor and the map was shifted from then on. The FCU's flow odometry
-- measures that motion; the scan matcher still corrects it where walls give
-- it something to match.
--
-- Needs: the TF base_link -> laser (start_sim.sh / start_jetson.sh publish it
-- with static_transform_publisher) and the remap odom:=/mavros/local_position/odom.
-- The TF tree becomes map -> odom -> base_link -> laser (the mission looks
-- up map -> laser, unchanged).
-- Sim: start_sim.sh uses it by default (NIDAR_SIM_SLAM=lidar for LiDAR only).
-- Real drone: NOT enabled -- start_jetson.sh still chooses nidar_2d.lua or
-- nidar_2d_imu.lua; try it on the bench first.

include "nidar_2d.lua"

options.tracking_frame = "base_link"
options.published_frame = "base_link"
options.provide_odom_frame = true  -- mavros does not publish TF (local_position tf.send false)
options.use_odometry = true
options.odometry_sampling_ratio = 1.

return options
