#!/bin/bash
# Run the detector container on the Jetson. Extra args go to the node, e.g.
#   ./run_detector.sh -p conf_threshold:=0.2
WS=${WS:-$HOME/ugv_ws}
WEIGHTS=${WEIGHTS:-$HOME/weights}
docker run --rm -it --name chickcheck_detector \
  --runtime nvidia --network host \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -v "$WS/src/ugv_main/ugv_vision:/ugv_vision:ro" \
  -v "$WEIGHTS:/weights:ro" \
  chickcheck_detector \
  bash -c "source /opt/ros/humble/setup.bash && exec python3 -m ugv_vision.dead_chicken_detector --ros-args -p engine:=/weights/best.engine $*"
