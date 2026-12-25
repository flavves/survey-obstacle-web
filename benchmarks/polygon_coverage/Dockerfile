# polygon_coverage_planning (Bähnemann et al.) on ROS Noetic, with a small driver instead of its ROS nodes.
# Its GTSP solver (Gutin and Karapetyan) is free of charge for non-commercial use only.
FROM ros:noetic-ros-base-focal@sha256:72b8bc59035dc0a5b8e07aae28c16caa84192971d72d207c72ed734fb1d5e97d

# Everything needed comes from Ubuntu. The ROS package list has an expired key and is not used.
RUN rm -f /etc/apt/sources.list.d/ros*.list \
 && apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential ca-certificates cmake git libcgal-dev mono-devel nlohmann-json3-dev patch pkg-config unzip \
 && rm -rf /var/lib/apt/lists/*

ARG COMMIT=e4e977e5a52de72665f6f5f82e5770cf092068e1
WORKDIR /ws
RUN git init -q src/polygon_coverage_planning && cd src/polygon_coverage_planning \
 && git fetch -q --depth 1 https://github.com/ethz-asl/polygon_coverage_planning.git $COMMIT \
 && git checkout -q FETCH_HEAD \
 && sed -i '/# Download GTSP test instances/,/^)/d' polygon_coverage_solvers/CMakeLists.txt

COPY driver src/okmen_bench
# The solver source is downloaded during the build and checked against the MD5 pinned by the authors.
RUN . /opt/ros/noetic/setup.sh \
 && catkin_make -j6 -DCMAKE_BUILD_TYPE=Release \
      -DCATKIN_WHITELIST_PACKAGES="polygon_coverage_solvers;polygon_coverage_geometry;polygon_coverage_planners;okmen_bench"

COPY run_tasks.py /run_tasks.py
ENTRYPOINT ["/bin/bash", "-c", ". /ws/devel/setup.bash && exec python3 /run_tasks.py"]
