# Replication image for DISCOWER/space_validation (ICRA 2026)
# "Validation of Space Robotics in Underwater Environments via Disturbance Robustness Equivalency"
#
# Contents: ROS 2 Humble (Ubuntu 22.04, Python 3.10) + acados v0.5.3 (C library and
# acados_template, built from source) + px4_msgs (release/1.16) + the space_validation
# package (colcon --symlink-install) + the smarc_modelling submodule (BlueROV model)
# fetched over https at the pinned commit. gurobipy from pip ships a size-limited
# licence (no registration); no other licence is installed.
#
# Build:
#   docker build --progress=plain -t osrr/discower__space_validation:demo .
# Run the full headless demo (planner size check + small-horizon planner run,
# bundled-plan equivalency check, upstream test scripts, closed-loop MPC + EKF
# simulation with the real ROS 2 mpc_node against a simulated vehicle):
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=354 --name osrr_space_validation \
#       osrr/discower__space_validation:demo
# Individual parts: docker/run_demo.bash {planner|plans|tests|sim|all}
FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive \
    OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=3 MKL_NUM_THREADS=3 \
    MPLBACKEND=Agg PYTHONUNBUFFERED=1
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        git cmake build-essential wget ca-certificates python3-pip python3-tk xvfb \
        python3-colcon-common-extensions ros-humble-nav-msgs ros-humble-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# Python deps (versions close to the authors' environment.yml: numpy 2.0 is not used because
# ROS 2 Humble's rclpy/msg typesupport is built against numpy 1.x)
RUN pip3 install --no-cache-dir "numpy==1.26.4" "scipy==1.15.1" "matplotlib==3.10.5" \
        "casadi==3.6.7" "pypolycontain==1.4" "cvxpy==1.6.0" "pandas==2.2.3" \
        "sympy==1.13.3" cython deprecated

# acados from source (-j3), Python interface, tera renderer
ARG ACADOS_VERSION=v0.5.3
RUN git clone --depth 1 --branch ${ACADOS_VERSION} --recurse-submodules --shallow-submodules \
        https://github.com/acados/acados.git /opt/acados \
    && mkdir -p /opt/acados/build && cd /opt/acados/build \
    && cmake .. -DACADOS_WITH_QPOASES=ON -DCMAKE_BUILD_TYPE=Release \
    && make install -j3 \
    && pip3 install --no-cache-dir -e /opt/acados/interfaces/acados_template \
    && wget -q -O /opt/acados/bin/t_renderer \
        https://github.com/acados/tera_renderer/releases/download/v0.2.0/t_renderer-v0.2.0-linux-amd64 \
    && chmod +x /opt/acados/bin/t_renderer
ENV ACADOS_SOURCE_DIR=/opt/acados \
    LD_LIBRARY_PATH=/opt/acados/lib

# px4_msgs (message definitions used by the MPC node)
RUN mkdir -p /ws/src && git clone --depth 1 --branch release/1.16 https://github.com/PX4/px4_msgs.git /ws/src/px4_msgs \
    && source /opt/ros/humble/setup.bash && cd /ws \
    && MAKEFLAGS=-j3 colcon build --parallel-workers 1 --packages-select px4_msgs \
       --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

# gurobipy: the size-limited licence bundled with each pip release expires (12.0.3's expired
# 2026-11-23); 13.0.3 ships one valid until 2027-11-29. No licence file / registration.
RUN pip3 install --no-cache-dir "gurobipy==13.0.3"

# space_validation + submodule (git@ URL in .gitmodules -> https, pinned commit)
COPY . /ws/src/space_validation
RUN cd /ws/src/space_validation/space_validation/Utilities && rm -rf smarc_modelling \
    && git clone https://github.com/joris997/smarc_modelling.git smarc_modelling \
    && cd smarc_modelling && git checkout c3f853aa2a3a3213163951b3d570ee6fba1097fa \
    && source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && cd /ws \
    && colcon build --symlink-install --packages-select space_validation

RUN chmod +x /ws/src/space_validation/docker/*.bash \
    && echo "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash" >> /root/.bashrc
WORKDIR /ws/src/space_validation
ENTRYPOINT ["/ws/src/space_validation/docker/entrypoint.bash"]
CMD ["/ws/src/space_validation/docker/run_demo.bash", "all"]
