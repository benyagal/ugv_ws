# Dead chicken detector container (plan 8.3): Jetson GPU + TensorRT + ROS 2 Humble.
# The main ROS container (sbsa CUDA image) cannot use the Jetson GPU, this one can.
# Build on the Jetson:  docker build -t chickcheck_detector ugv_ws/docker/detector
FROM nvcr.io/nvidia/l4t-jetpack:r36.3.0

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends curl gnupg2 lsb-release \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
       > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
       ros-humble-ros-base ros-humble-vision-msgs python3-numpy \
    && (python3 -c "import cv2" 2>/dev/null || apt-get install -y --no-install-recommends python3-opencv) \
    && (test -d /usr/lib/python3.10/dist-packages/tensorrt || apt-get install -y --no-install-recommends python3-libnvinfer) \
    && rm -rf /var/lib/apt/lists/*

COPY fastdds_udp.xml /fastdds_udp.xml
# The main container has its own /dev/shm: shared-memory transport would discover but deliver nothing.
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_udp.xml \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PYTHONPATH=/ugv_vision

# tensorrt only imports at run time: --runtime nvidia mounts the Jetson libs (libnvdla_compiler...) from the host
RUN python3 -c "import cv2, numpy; print('OpenCV', cv2.__version__)" \
    && test -d /usr/lib/python3.10/dist-packages/tensorrt

CMD ["bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 -m ugv_vision.dead_chicken_detector --ros-args -p engine:=/weights/best.engine"]
