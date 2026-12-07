# Correlation Flow (ICRA 2018, Wang, Ji, Nguyen, Xie) - replication image, CPU only, headless.
# ROS Kinetic catkin package (FFTW3 + Eigen + OpenCV 3); Intel MKL is not used (see CLAUDE.md).
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/wang-chen__correlation_flow:demo .
# Run the default headless demo:
#   docker run --rm --cpus=3 --name osrr_corrflow -e ROS_DOMAIN_ID=383 osrr/wang-chen__correlation_flow:demo
# The demo (docker/run_demo.sh):
#   1. re-computes Table I (RMSE/median abs. error) from the authors' bundled flight outputs
#      in script/results (CF, PX4Flow, Vicon text files; the raw rosbags are not public);
#   2. runs launch/correlation_flow.launch (unchanged) on a SYNTHETIC downward-camera sequence
#      (script/panda3.jpg translated with known pixel velocity, 30 Hz stamps) and checks the
#      published vx, vy against the known velocity;
#   3. runs the node with rs_switch=true on a rotating / zooming sequence and checks wz, vz;
#   prints per-frame runtime and "[demo] RESULT: PASS|FAIL".
# The ROS master listens on 11300 + ROS_DOMAIN_ID (11683 for 383) inside the container.
FROM ros:kinetic-perception

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        libfftw3-dev python-numpy python-scipy python-matplotlib \
    && rm -rf /var/lib/apt/lists/*

COPY CMakeLists.txt package.xml /catkin_ws/src/correlation_flow/
COPY cmake /catkin_ws/src/correlation_flow/cmake
COPY include /catkin_ws/src/correlation_flow/include
COPY src /catkin_ws/src/correlation_flow/src
COPY launch /catkin_ws/src/correlation_flow/launch
COPY script /catkin_ws/src/correlation_flow/script
RUN . /opt/ros/kinetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

COPY docker /opt/demo
ENV ROS_DOMAIN_ID=383 OMP_NUM_THREADS=3
CMD ["/opt/demo/run_demo.sh"]
