# compute

The `rover-compute` image: the Earth Rover's SLAM and semantics stack, built for x86 + CUDA as a stand-in for the
Jetson AGX Orin. See [ARCHITECTURE.md](../ARCHITECTURE.md) sections 6 and 8.

```bash
docker build --build-arg JOBS=4 -t rover-compute:dev compute/
```

## Offline runs on a recorded drive

1. Export a drive to the EuRoC layout the ORB-SLAM3 examples read: 1024x768 grayscale, the raw IMU, GPS, and the
   Pixhawk's fused odometry as a reference.
   ```bash
   python3 compute/tools/euroc_export.py <drive>.mcap <out>
   ```
2. Mask the rider's head out of the wide camera. The camera numbering inside `<out>` is cam0 = left (wide) and
   cam1 = right (narrow).
   ```bash
   python3 compute/tools/mask_left.py <out> <out>_left
   ```
3. Run ORB-SLAM3 inside the container. Every example is built headless.
   ```bash
   mono_inertial_euroc ORBvoc.txt compute/config/gs3_wide_mono_inertial.yaml <out>_left <out>_left/cam0_times.txt name
   ```
4. Compare the trajectory with the drive's GPS track. The script reports the scale and the horizontal position
   error, both with scale fitted (sim3) and with it fixed at 1 (se3).
   ```bash
   python3 compute/tools/traj_eval.py f_name.txt <out>/ref/gps.csv 1
   ```

`gs3_wide_*.yaml` hold the left lens calibration, halved for 1024 x 768. The camera-to-IMU transform in the
inertial file is hand-estimated, not calibrated.