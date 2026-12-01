FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git python3-colcon-common-extensions \
    software-properties-common libpcl-dev libopencv-dev \
    ros-humble-cv-bridge ros-humble-pcl-conversions \
    ros-humble-image-transport ros-humble-visualization-msgs ros-humble-rviz2 \
    && add-apt-repository -y ppa:borglab/gtsam-release-4.2 \
    && apt-get update && apt-get install -y --no-install-recommends libgtsam-dev \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /root/ros2_ws
COPY . src/Lifelong/LT-Mapper/
ENV CMAKE_BUILD_PARALLEL_LEVEL=2
RUN source /opt/ros/humble/setup.bash && \
    colcon build --packages-select ltslam removert --executor sequential
RUN echo 'source /root/ros2_ws/install/setup.bash' >> /root/.bashrc
CMD ["bash"]
