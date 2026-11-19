##############################################################################
# Base Image: ros2-humble (ros-base + rviz2, builds natively on amd64 and arm64)
##############################################################################

FROM ros:humble-ros-base-jammy

##############################################################################
# Arguments
##############################################################################

ARG USERNAME=user
ARG USERID=1000
ARG USERGID=${USERID}

##############################################################################
# Set environment variables
##############################################################################

ENV USERNAME=${USERNAME}
ENV SHELL=/bin/bash
ENV TERM=xterm-256color
ENV ROS_DISTRO=humble

##############################################################################
# Cache Setting
##############################################################################

RUN rm -f /etc/apt/apt.conf.d/docker-clean; echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

##############################################################################
# Install packages
##############################################################################

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    DEBIAN_FRONTEND=noninteractive apt-get install -y \
    sudo \
    vim \
    curl \
    wget \
    tmux \
    htop \
    git \
    locales \
    tzdata \
    bash-completion \
    build-essential \
    python3-pip \
    python3-colcon-common-extensions \
    ros-humble-rviz2 \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

##############################################################################
# Set Language & Timezone (Taipei)
##############################################################################

RUN echo "en_US.UTF-8 UTF-8" > /etc/locale.gen && locale-gen en_US.UTF-8
ENV LC_ALL=en_US.UTF-8
ENV LANG=en_US.UTF-8

RUN ln -snf /usr/share/zoneinfo/Asia/Taipei /etc/localtime && echo Asia/Taipei > /etc/timezone

##############################################################################
# Add new user (Passwordless with sudo)
##############################################################################

RUN groupadd --gid ${USERGID} ${USERNAME} \
    && useradd --uid ${USERID} --gid ${USERGID} -m ${USERNAME} -s /bin/bash \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

##############################################################################
# Set Default User & Working Directory & Default .bashrc
##############################################################################

USER ${USERNAME}
WORKDIR /home/${USERNAME}
COPY --chown=${USERNAME}:${USERNAME} ./settings/.bashrc /home/${USERNAME}/.bashrc
COPY --chown=${USERNAME}:${USERNAME} ./settings/.tmux.conf /home/${USERNAME}/.tmux.conf

SHELL ["/bin/bash", "-c"]
CMD ["bash"]
