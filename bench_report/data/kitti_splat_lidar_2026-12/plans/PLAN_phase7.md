# Phase 7 (preregistered 2026-11-29 04:15Z, before any measurement): the splat as a simulated LiDAR
Question: does a LiDAR rendered from the LiDAR-SLAM splat match the real Velodyne, and does depth
supervision (w10) make it a usable LiDAR simulator (the X post showed a camera-only simulator)?
Data: KITTI 2011_09_30_drive_0018 segments c and e (the phase-2 confirm segments), existing splats
c.ply / e.ply (photometric) and c_w10.ply / e_w10.ply (--depth-weight 10 --depth-every 4).
Frames: gsplat_train's held-out views (every 8th image by name, 25 per segment); the real
/kitti/velo scan of the same frame (KITTI sync, |dt| <= 0.05 s).
Simulation: at the Velodyne's pose (SLAM camera pose x KITTI calib cam2<-velo), render 4 pinhole
depth faces (yaw 0/90/180/270 deg, 90x90 deg, 512x512) with gsplat_render_server --depth; for each
real return (range 3..60 m) take its own direction and read the simulated range = face z / cos.
Metric per frame: median |r_sim - r_real| / r_real over returns with a simulated hit; hit rate.
Groups: returns inside the camera's image (cam2 FOV) and outside it. Score = median over frames.
Rule (claim "with depth supervision the splat is a usable LiDAR simulator in the camera's view"):
  on BOTH c and e, in-FOV: w10 score <= 0.5 x base score AND w10 score <= 5 %.
Outside the FOV: reported only (the camera never saw most of it; expect low hit rate / large error).
