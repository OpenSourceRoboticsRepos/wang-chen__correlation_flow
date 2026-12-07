# CLAUDE.md

## What this is
Correlation Flow (ICRA 2018, Wang, Ji, Nguyen, Xie): a ROS 1 (Kinetic) catkin package that estimates
the velocity of a downward-looking camera (vx, vy, vz, wz) with kernel cross-correlators (KCC) computed
in the Fourier domain (FFTW3, single precision) on 320x240 grayscale images.
- Kernel translation correlator (KTC): Gaussian-kernel correlation filter between consecutive frames;
  the response peak gives the pixel shift -> vx, vy = -(shift/dt)/focal (metric only up to the
  depth: no altimeter is used in the node).
- Kernel scale-rotation correlator (KSRC, `rs_switch`): the same correlator on the log-polar image;
  the peak gives scale (-> vz = (s-1)/dt) and rotation (-> wz in rad/s, the log says "degree/s").
- vx, vy, vz are low-pass filtered (`lowpass_weight`, 0.1 in the launch); wz is not.

## Layout
- `src/correlation_flow/correlation_flow.cc`, `include/correlation_flow/correlation_flow.h`: the
  `CorrelationFlow` class (FFT helpers, Gaussian kernels, log-polar, PSR, velocity).
- `src/correlation_flow_node.cc`: node; subscribes `~camera/image` (remapped to `/camera/image_raw`),
  publishes `~vision_speed/speed_twist` (TwistStamped) and `~vision_speed/speed_vector`.
- `launch/correlation_flow.launch`: node + parameters (image 320x240, focal 531.2/531.78, sigma 0.2,
  lambda 0.1 / 0.001, rs_switch false). `camera.launch`, `record.launch` need the authors' hardware
  drivers (ueye_cam, vicon_xb, px4flow) and are not used.
- `script/`: Python 2 analysis helpers (compare.py, evaluate_ate.py, bag_to_text.py, body2ned.py,
  imagepub.py, ...) with hard-coded file names; `script/results/` holds the authors' recorded
  CF / PX4Flow / Vicon velocities of 4 flights (text) and plots. The rosbags are not public.
- `doc/kcc.pdf`: the companion AAAI-18 Kernel Cross-Correlator paper.
- Intel MKL is mentioned in the README but not referenced by the build or the code (FFTW only).

## Build
    source /opt/ros/kinetic/setup.bash
    cd ~/catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3
Dependencies: libfftw3-dev, OpenCV 3 (ROS), Eigen3, cv_bridge, image_transport, eigen_conversions.
`package.xml` lists `px_comm`, which is not needed (catkin_make ignores it).

## Docker (replication)
    docker build --progress=plain -t osrr/wang-chen__correlation_flow:demo .
    docker run --rm --cpus=3 --name osrr_corrflow -e ROS_DOMAIN_ID=383 osrr/wang-chen__correlation_flow:demo
Base `ros:kinetic-perception` (apt points at snapshots.ros.org, works as is). `docker/run_demo.sh`:
1. `docker/reanalyze_results.py`: Table I RMSE / median abs. error re-computed from `script/results`;
2. upstream `correlation_flow.launch` on a synthetic translation sequence (`docker/synthetic_flow_test.py
   trans`, panda3.jpg mosaic, integer pixel shifts, 30 Hz stamps, lock-step publishing) -> PASS if the
   steady-state RMSE < 10 % of the max speed; 2b. the same on a smooth 3x-upscaled image (informational);
3. `docker/correlation_flow_rs.launch` (rs_switch true, lowpass 1.0) on rotation / zoom -> wz, vz check.
Prints per-frame callback runtime and `[demo] RESULT: PASS|FAIL`. ROS master on port 11300+ROS_DOMAIN_ID.
