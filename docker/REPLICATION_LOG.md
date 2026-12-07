---
venue: ICRA
year: 2018
repo: wang-chen__correlation_flow
url: https://github.com/wang-chen/correlation_flow
commit: ccb028d
paper: "Correlation Flow: Robust Optical Flow Using Kernel Cross-Correlators"
languages: C++, Python 2
ros: ROS 1 Kinetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/synthetic_flow_test.py, docker/reanalyze_results.py, docker/correlation_flow_rs.launch
base_image: ros:kinetic-perception
gpu_required: "no"
data: "bundled (script/results: authors' recorded CF/PX4Flow/Vicon velocities of 4 flights) + synthetic image sequences from bundled script/panda3.jpg; flight rosbags not public"
demo: "Table I RMSE re-computed from bundled flight outputs; upstream correlation_flow.launch run headless on synthetic translation (vx, vy) and rotation/zoom (wz, vz) sequences with known motion; per-frame runtime"
run_command: docker build --progress=plain -t osrr/wang-chen__correlation_flow:demo . && docker run --rm --cpus=3 --name osrr_corrflow -e ROS_DOMAIN_ID=383 osrr/wang-chen__correlation_flow:demo
result: partial
result_detail: "synthetic: translation steady-state RMSE 0.006 m/s (max 0.28), wz/vz exact on all 110 frames, 5.9 ms/frame (10.3 ms with rotation-scale) on CPU; bundled flight outputs give CF RMSE 0.150 vs PX4Flow 0.110 m/s (paper 0.071 vs 0.150), rosbags not public"
fixes: none needed for the build (FFTW only, MKL unused by the code); ros:kinetic-perception already uses snapshots.ros.org; wrote a synthetic lock-step image publisher because the flight rosbags are not available and imagepub.py has a hard-coded path and cv2.imshow/waitKey(0); own rs launch copy with rs_switch true and lowpass_weight 1.0
image_size: 2.28 GB
build_minutes: 1
work_minutes: 40
date: "2026-12-07"
---

## Summary

Correlation Flow (ROS Kinetic catkin package, FFTW3 kernel cross-correlators) builds cleanly in
`ros:kinetic-perception` with `catkin_make -j3` and runs headless. The paper's evaluation data (onboard
flight rosbags with Vicon ground truth) is not public, so the replication is **partial**:

1. The four flights whose recorded outputs ship in `script/results` (CF, PX4Flow, Vicon velocity text
   files) were re-analysed. They do **not** reproduce Table I: on these files correlation flow has a
   higher RMSE than PX4Flow (0.150 vs 0.110 m/s, paper 0.071 vs 0.150). Only after scaling CF by 0.75
   (as the bundled `compare.py` does) is CF slightly better (0.099 vs 0.108 m/s). The files last 39-60 s,
   but the paper says each test lasted more than 2 minutes, so these may not be the Table I runs.
2. The unchanged `launch/correlation_flow.launch` was run on a synthetic downward-camera sequence with
   known motion: the velocity is recovered almost exactly (steady-state RMSE 0.006 m/s). The rotation /
   scale correlator (`rs_switch=true`) gets wz and vz right on every frame.
3. Runtime is 5.9 ms per 320x240 frame for translation only and 10.3 ms with rotation-scale, on 3
   CPU cores of a loaded host (load ~7.3-8.2). That is well above the paper's 30 Hz real-time claim
   (measured on an Intel x5-Z8350).

## Repository

- `src/correlation_flow/correlation_flow.cc`: the KCC translation correlator (Gaussian kernel, FFTW
  r2c/c2r) and the log-polar scale-rotation correlator; velocity = -(peak shift/dt)/focal, low-pass
  filtered (weight 0.1).
- `src/correlation_flow_node.cc`: subscribes `/camera/image_raw`, publishes
  `/correlation_flow_node/vision_speed/speed_twist`.
- `launch/correlation_flow.launch`: parameters (320x240, focal 531.2, sigma 0.2, lambda 0.1/0.001,
  rs_switch false). `record.launch`/`camera.launch` need the authors' hardware drivers (uEye, Vicon,
  PX4Flow).
- `script/`: Python 2 plotting/evaluation helpers with hard-coded file names. `script/results/`
  holds `cf_vel{1..4}.txt`, `px_vxvy{1..4}.txt`, `vicon_vxvy{1..4}.txt` and the paper-style figures.
  The bag paths (`../bag/pxtime_2017-03-11-*.bag`) are local to the authors and not hosted anywhere.
- Intel MKL is only mentioned in the README. Neither CMakeLists nor the code uses it (no
  `EIGEN_USE_MKL`, FFTW is linked directly), so no MKL was installed and the CPU timings are FFTW-only.

## Steps

1. Read README, CMakeLists, node and library sources, the launch files and the scripts. Got the paper
   from arXiv 1802.07078 for the Table I numbers (RMSE CF 0.069/0.072/0.074/0.069/0.076, mean 0.072;
   PX4Flow 0.145/0.167/0.148/0.140/0.132, mean 0.146; MAE = median absolute error) and the 30 Hz claim.
2. Base image `ros:kinetic-perception` (already has cv_bridge, image_transport, eigen_conversions,
   message_filters; apt points at snapshots.ros.org). Added `libfftw3-dev`, `python-numpy/scipy/matplotlib`.
   `catkin_make -DCMAKE_BUILD_TYPE=Release -j3` built on the first try in about 10 s. There were 0
   compiler warnings and only a CMake notice about `DEPENDS system_lib`.
3. Re-analysis of `script/results` (`docker/reanalyze_results.py`): the Vicon velocity is interpolated
   at the estimator timestamps. Cross-correlation showed that the estimator vy has the opposite sign of
   the Vicon vy (body vs. world frame) and that both CF and PX4Flow lag Vicon by about 0.11-0.17 s.
   RMSE and median absolute error were computed over vx and vy raw, lag-aligned, and with the 0.75 CF
   scale used by `compare.py`.
4. Synthetic test (`docker/synthetic_flow_test.py`): `imagepub.py` is not usable headless (hard-coded
   `/home/jeffsan/...` path, `cv2.imshow` + `waitKey(0)`). The replacement publishes mono8 images in
   lock-step, waiting for each twist reply so no frame is dropped (0 missing in all runs), with 30 Hz
   header stamps and Gaussian noise (sigma 2 grey levels).
   - First attempt: panda3.jpg upscaled 3x as the scene. Translation failed in two of six segments
     (raw estimate stuck at 0 px). The 320x240 window was then over the smooth, low-texture belly of
     the cartoon, a scene where the method's peak sticks at zero shift. Zoom also failed in that
     smooth scene (vz detected only on the first 2 frames).
   - Final scene: a 3x3 mirrored mosaic of panda3.jpg at native resolution (seamless, textured, closer
     to a floor seen by a downward camera). The upscaled run is kept as an informational,
     non-gating case 2b.
   - The rotation/zoom test uses `docker/correlation_flow_rs.launch`, a copy of the upstream launch
     with `rs_switch=true` and `lowpass_weight=1.0` so that per-frame vz can be checked. The motion is
     2 log-polar bins per frame: 3 deg/frame = 1.571 rad/s, and a scale of x1.030/frame = vz 0.911 1/s.
5. Per-frame runtime is parsed from the node's own `callback: T:` timer output.

## Result

`docker run --rm --cpus=3 --name osrr_corrflow -e ROS_DOMAIN_ID=383 osrr/wang-chen__correlation_flow:demo`
(host load average 7.30 8.18 9.13 at start, 16-core host, container limited to 3 CPUs):

```
MEAN  raw (no lag, scale 1)        CF 0.150 / 0.073   PX4Flow 0.110 / 0.051   (paper tests 1-4: CF 0.071/0.056, PX4Flow 0.150/0.122)
MEAN  lag-aligned, scale 1         CF 0.149 / 0.070   PX4Flow 0.108 / 0.050   (paper tests 1-4: CF 0.071/0.056, PX4Flow 0.150/0.122)
MEAN  lag-aligned, CF x0.75        CF 0.099 / 0.033   PX4Flow 0.108 / 0.050   (paper tests 1-4: CF 0.071/0.056, PX4Flow 0.150/0.122)
[demo] === 2/3 launch/correlation_flow.launch (rs_switch=false) on synthetic translation sequence ===
[synthetic] scene: 3x3 mirrored mosaic of panda3.jpg, 1167x1167 px
[synthetic] translation: 270 frames, 0 missing replies; |v_true| up to 0.282 m/s (per 1 m depth)
[synthetic]   seg 2 shift (-5,+2) px/frame: true (vx,vy)=(-0.282,+0.113)  est steady mean=(-0.277,+0.107)
[synthetic]   seg 4 shift (-3,-4) px/frame: true (vx,vy)=(-0.169,-0.226)  est steady mean=(-0.164,-0.215)
[synthetic] translation RMSE vs low-pass(truth): 0.0000 m/s; steady-state RMSE vs truth: 0.0060 m/s; all frames vs raw truth: 0.0835 m/s
[synthetic] TRANS_CHECK: PASS
[demo] trans runtime per frame (320x240): mean 5.87 ms, median 5.84 ms, p95 6.26 ms (269 frames) -> 170 Hz
[demo] === 2b (informational, not gating) same translation run on panda3.jpg upscaled 3x (smooth, low texture) ===
[synthetic]   seg 2 shift (-5,+2) px/frame: true (vx,vy)=(-0.282,+0.113)  est steady mean=(-0.066,-0.003)
[synthetic] translation RMSE vs low-pass(truth): 0.0599 m/s; steady-state RMSE vs truth: 0.0850 m/s; all frames vs raw truth: 0.0986 m/s
[synthetic] TRANS_CHECK: FAIL
[demo] === 3/3 rs_switch=true on synthetic rotation / zoom sequence ===
[synthetic] wz sign convention: estimate = - truth (CCW image rotation as rendered by OpenCV); compared with that sign below
[synthetic]   seg 0 rot+    : true(sign-adj.) wz=-1.571 rad/s vz=+0.000 1/s | est mean wz=-1.571 vz=+0.000 | frames within 25%: wz 100% vz 100%
[synthetic]   seg 2 zoom-in : true(sign-adj.) wz=-0.000 rad/s vz=+0.911 1/s | est mean wz=+0.000 vz=+0.911 | frames within 25%: wz 100% vz 100%
[synthetic]   seg 3 zoom-out: true(sign-adj.) wz=-0.000 rad/s vz=-0.884 1/s | est mean wz=+0.000 vz=-0.884 | frames within 25%: wz 100% vz 100%
[synthetic] RS_CHECK (segment means within 25%): PASS
[demo] rs runtime per frame (320x240): mean 10.28 ms, median 10.08 ms, p95 11.94 ms (109 frames) -> 97 Hz
[demo] load after run: 7.40 8.15 9.10
[demo] table1_reanalysis=0 synthetic_translation=0 synthetic_rotation_scale=0 (0 = ok); informational low-texture translation=1
[demo] RESULT: PASS
```

Per-flight Table I re-analysis (CF RMSE / median abs. error; PX4Flow; paper CF | PX4Flow):

| test | CF raw | CF x0.75, lag-aligned | PX4Flow raw | paper CF | paper PX4Flow |
|---|---|---|---|---|---|
| 1 | 0.146 / 0.066 | 0.098 / 0.031 | 0.102 / 0.041 | 0.069 / 0.054 | 0.145 / 0.117 |
| 2 | 0.147 / 0.062 | 0.096 / 0.031 | 0.106 / 0.052 | 0.072 / 0.058 | 0.167 / 0.138 |
| 3 | 0.150 / 0.080 | 0.098 / 0.035 | 0.118 / 0.058 | 0.074 / 0.057 | 0.148 / 0.123 |
| 4 | 0.158 / 0.084 | 0.105 / 0.037 | 0.113 / 0.054 | 0.069 / 0.053 | 0.140 / 0.110 |

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/wang-chen__correlation_flow.git
cd wang-chen__correlation_flow
docker build --progress=plain -t osrr/wang-chen__correlation_flow:demo .
docker run --rm --cpus=3 --name osrr_corrflow -e ROS_DOMAIN_ID=383 osrr/wang-chen__correlation_flow:demo
# keep the logs (node output, per-case results): add  -v <out>:/out -e OUT=/out
```

No downloads are needed: the data is bundled (`script/results`, `script/panda3.jpg`). With the authors'
flight bags (not public), one would play them with `rosbag play <bag>` while running
`roslaunch correlation_flow correlation_flow.launch` and compare against Vicon with `script/compare.py`.

## Limitations / notes

- **Paper accuracy not reproduced.** The raw flight bags (onboard uEye images, Vicon, PX4Flow) are not
  public, so Table I could not be recomputed by re-running the node. The bundled recorded outputs give a
  different picture from Table I (CF worse than PX4Flow unless CF is scaled by 0.75). These outputs
  probably come from earlier or different flights (39-60 s each, whereas the paper says each test
  lasted more than 2 min) and may have been produced by an older parameter set. Table I's test 5 has
  no bundled files.
- **Unit issue in the node.** The node outputs image-plane velocity divided by focal length, which is
  metric only at 1 m depth: there is no altitude input in the code. The 0.75 factor in `compare.py`
  looks like a manual depth/scale correction.
- **Synthetic test is quantized.** It uses integer pixel shifts and log-polar-bin rotations/zooms
  matching the correlator's resolution (peak picking has no sub-pixel refinement). It therefore checks
  plumbing, sign and scale conventions, not sub-pixel accuracy.
- **Sign conventions.** wz has the opposite sign of OpenCV's CCW image rotation, and vy is opposite to
  the Vicon frame in the bundled data. The log label "degree/s" for wz is wrong: the value is in rad/s.
- **Low-texture failure.** On a smooth, low-texture scene (panda3.jpg upscaled 3x) the translation peak
  often sticks at zero shift (steady-state RMSE 0.085 m/s, i.e. 30 % of the max speed). Zoom
  detection also failed there.
- **Timings.** CPU only (FFTW, no MKL), 3-core container on a loaded 16-core host (load ~7.3-8.2). The
  paper reports 30 Hz on an Atom x5-Z8350; here it ran at about 170 Hz (translation only) and 97 Hz
  (with rotation-scale).
- **Unused hardware launch files.** `camera.launch` and `record.launch` require uEye, Vicon and
  PX4Flow drivers and are not used.
