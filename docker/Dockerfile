# syntax=docker/dockerfile:1

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=noetic
ENV C_PERIPHERY_VERSION=v2.5.0
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y \
    git \
    build-essential \
    cmake \
    ca-certificates \
    pkg-config \
    python3-rosdep \
    python3-wstool \
    python3-catkin-tools \
    python3-vcstool \
    python3-pip \
    python-is-python3 \
    ros-noetic-jsk-tools \
    i2c-tools \
    emacs \
    vim \
    tmux \
    net-tools \
    iputils-ping \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 --branch ${C_PERIPHERY_VERSION} https://github.com/vsergeev/c-periphery.git /tmp/c-periphery && \
    make -C /tmp/c-periphery -j"$(nproc)" all shared && \
    install -d /usr/local/lib /usr/local/include/periphery /usr/local/lib/pkgconfig /usr/local/lib/cmake/periphery && \
    install -m 0644 /tmp/c-periphery/periphery.a /usr/local/lib/libperiphery.a && \
    install -m 0755 /tmp/c-periphery/libperiphery.so.${C_PERIPHERY_VERSION#v} /usr/local/lib/ && \
    ln -sf libperiphery.so.${C_PERIPHERY_VERSION#v} /usr/local/lib/libperiphery.so.2.5 && \
    ln -sf libperiphery.so.2.5 /usr/local/lib/libperiphery.so && \
    install -m 0644 /tmp/c-periphery/src/*.h /usr/local/include/periphery/ && \
    printf 'prefix=/usr/local\nexec_prefix=${prefix}\nlibdir=${exec_prefix}/lib\nincludedir=${prefix}/include/periphery\n\nName: libperiphery\nDescription: Library for peripheral I/O (GPIO, LED, PWM, SPI, I2C, MMIO, Serial) in Linux\nVersion: %s\nLibs: -L${libdir} -lperiphery\nCflags: -I${includedir}\n' "${C_PERIPHERY_VERSION#v}" > /usr/local/lib/pkgconfig/libperiphery.pc && \
    printf 'add_library(periphery::periphery SHARED IMPORTED)\nset_target_properties(periphery::periphery PROPERTIES\n  IMPORTED_LOCATION "/usr/local/lib/libperiphery.so"\n  INTERFACE_INCLUDE_DIRECTORIES "/usr/local/include/periphery"\n)\n' > /usr/local/lib/cmake/periphery/periphery-config.cmake && \
    ldconfig && \
    rm -rf /tmp/c-periphery

RUN rosdep init || true && \
    rosdep update --include-eol-distros

# Reproduce the repository's documented Noetic setup in a temporary workspace
# and install dependencies for every source package. Only the packages installed
# by rosdep remain in the image; the temporary source checkout is removed when
# this RUN instruction exits.
ARG JSK_AERIAL_ROBOT_REPOSITORY=https://github.com/kazukinumazato/jsk_aerial_robot.git
ARG JSK_AERIAL_ROBOT_REVISION=e8248af4f66e0d5821fd2233266ff4fc356bae39
RUN set -Ee -o pipefail; \
    ros_src="$(mktemp -d /tmp/jsk-aerial-robot-rosdep.XXXXXX)"; \
    trap 'rm -rf -- "${ros_src}"' EXIT; \
    wstool init "${ros_src}"; \
    wstool set -u -y -t "${ros_src}" \
      jsk_aerial_robot \
      "${JSK_AERIAL_ROBOT_REPOSITORY}" \
      --git \
      --version-new "${JSK_AERIAL_ROBOT_REVISION}"; \
    "${ros_src}/jsk_aerial_robot/configure.sh"; \
    wstool merge -t "${ros_src}" \
      "${ros_src}/jsk_aerial_robot/aerial_robot_${ROS_DISTRO}.rosinstall"; \
    wstool update -t "${ros_src}"; \
    source "/opt/ros/${ROS_DISTRO}/setup.bash"; \
    apt-get update; \
    rosdep install -y -r \
      --from-paths "${ros_src}" \
      --ignore-src \
      --rosdistro "${ROS_DISTRO}"; \
    rm -rf /var/lib/apt/lists/*

RUN mkdir -p /root/ros/jsk_aerial_robot_ws/src

WORKDIR /root/ros/jsk_aerial_robot_ws

# The Cubie A7Z flight container does not build the optional simulation/GNSS
# source packages. Keep them out of `catkin build crobat`'s dependency closure,
# and disable only Crobat's MuJoCo model-generation step. The CMake option stays
# ON by default outside this image.
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" && \
    catkin config \
      --extend "/opt/ros/${ROS_DISTRO}" \
      --skiplist \
        aerial_robot_simulation \
        mujoco_ros_control \
        ntrip_ros \
        ublox_gps \
        ublox_msgs \
        ublox_serialization \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DCROBAT_BUILD_MUJOCO_MODEL=OFF

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo "[ -f /root/ros/jsk_aerial_robot_ws/devel/setup.bash ] && source /root/ros/jsk_aerial_robot_ws/devel/setup.bash" >> /root/.bashrc

CMD ["bash"]
