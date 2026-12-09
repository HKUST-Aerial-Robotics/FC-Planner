# FC-Planner (ICRA 2024) -- headless replication image (ROS 1 Noetic, CPU only)
#
# Build:
#   docker build --progress=plain -t osrr/hkust-aerial-robotics__fc-planner:demo .
# Run the default demo (skeleton-based space decomposition + full FC-Planner
# coverage planning on Marina Bay Sands; prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=353 -e ROS_MASTER_PORT=11653 \
#       --name osrr_fcplanner osrr/hkust-aerial-robotics__fc-planner:demo
# Choose scenes (mbs, christ, pipe) and copy results out:
#   docker run --rm --cpus=3 -e SCENES="mbs christ pipe" -v $PWD/out:/out \
#       osrr/hkust-aerial-robotics__fc-planner:demo
# Interactive shell:
#   docker run --rm -it osrr/hkust-aerial-robotics__fc-planner:demo bash
FROM ros:noetic-ros-base-focal

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential python3-catkin-tools \
        libpcl-dev ros-noetic-pcl-ros ros-noetic-pcl-conversions \
        libeigen3-dev libompl-dev libopencv-dev ros-noetic-cv-bridge \
        ros-noetic-tf ros-noetic-visualization-msgs ros-noetic-nav-msgs \
        ros-noetic-geometry-msgs ros-noetic-message-filters \
        python3-numpy procps bc \
    && rm -rf /var/lib/apt/lists/*

COPY FC-Planner /ws
WORKDIR /ws
RUN rm -rf build devel logs \
 && . /opt/ros/noetic/setup.sh \
 && catkin config -DCMAKE_BUILD_TYPE=Release \
 && catkin build -j${JOBS} -p1 --no-status --cmake-args -Wno-dev \
 && cd src/hierarchical_coverage_planner/solution/LKH \
 && make clean && make -j${JOBS}

COPY docker /docker
RUN chmod +x /docker/*.sh /docker/*.py 2>/dev/null || true
ENV OMP_NUM_THREADS=3
CMD ["/docker/run_demo.sh"]
