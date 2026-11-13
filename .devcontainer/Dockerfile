ARG ROS_DISTRO=jazzy
FROM osrf/ros:${ROS_DISTRO}-desktop

ARG USERNAME=stefano
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive

# Install development and build essentials
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    ninja-build \
    gdb \
    git \
    curl \
    wget \
    sudo \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    clang-format \
    clang-tidy \
    libyaml-cpp-dev \
    libgtest-dev \
    && rm -rf /var/lib/apt/lists/*

# Setup non-root user matching host UID/GID
RUN EXISTING_USER=$(getent passwd ${USER_UID} | cut -d: -f1) && \
    if [ -n "$EXISTING_USER" ]; then \
        usermod -l ${USERNAME} -d /home/${USERNAME} -m $EXISTING_USER && \
        groupmod -n ${USERNAME} $(getent group ${USER_GID} | cut -d: -f1) 2>/dev/null || true; \
    else \
        groupadd --gid ${USER_GID} ${USERNAME} 2>/dev/null || true && \
        useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME}; \
    fi && \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} && \
    chmod 0440 /etc/sudoers.d/${USERNAME}

# Set up user environment
USER ${USERNAME}
WORKDIR /home/${USERNAME}

# Auto-source ROS 2 setup in bashrc
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc && \
    echo "if [ -f /workspaces/robotpipe/install/setup.bash ]; then source /workspaces/robotpipe/install/setup.bash; fi" >> ~/.bashrc

ENV SHELL=/bin/bash
CMD ["/bin/bash"]
