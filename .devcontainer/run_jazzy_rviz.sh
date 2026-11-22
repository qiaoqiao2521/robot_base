#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# run_jazzy_rviz.sh
# -----------------------------------------------------------------------------
# Launch a ROS 2 Jazzy desktop container for visualizing / debugging a remote
# robot_base car. Works with the project source mounted as a colcon workspace.
#
# Usage:
#   ./run_jazzy_rviz.sh                 # default: fastdds, domain 0
#   RMW=rmw_cyclonedds_cpp ./run_jazzy_rviz.sh
#   ROS_DOMAIN_ID=42 ./run_jazzy_rviz.sh
#   IMAGE=osrf/ros:jazzy-desktop ./run_jazzy_rviz.sh   # lighter variant
#
# Requirements (host, Ubuntu 22.04+):
#   sudo apt install -y docker.io
#   sudo usermod -aG docker $USER   # then log out/in
#   docker pull osrf/ros:jazzy-desktop-full
# -----------------------------------------------------------------------------
set -euo pipefail

# ---- configurable defaults ---------------------------------------------------
IMAGE="${IMAGE:-osrf/ros:jazzy-desktop-full}"
CONTAINER_NAME="${CONTAINER_NAME:-ros_jazzy_rviz}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
RMW="${RMW:-rmw_fastrtps_cpp}"          # or rmw_cyclonedds_cpp — must match car
WORKSPACE_HOST="${WORKSPACE_HOST:-$HOME/ros2_ws}"
WORKSPACE_CONT="${WORKSPACE_CONT:-/root/ros2_ws}"

# Map topic QoS profile (optional): if you have a fastdds.xml in repo, mount it
DDS_PROFILE_HOST="${DDS_PROFILE_HOST:-}"
DDS_PROFILE_CONT="${DDS_PROFILE_CONT:-/root/fastdds_profile.xml}"

# ---- pre-flight --------------------------------------------------------------
if ! command -v docker >/dev/null 2>&1; then
  echo "[!] docker not found. Install with:  sudo apt install -y docker.io" >&2
  exit 1
fi

if ! docker info >/dev/null 2>&1; then
  echo "[!] docker daemon unreachable. Did you log out/in after 'usermod -aG docker'?" >&2
  exit 1
fi

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "[!] image '$IMAGE' not present locally." >&2
  if ! docker info 2>/dev/null | grep -q "Registry Mirrors"; then
    echo "" >&2
    echo "    It looks like Docker Hub mirrors are NOT configured." >&2
    echo "    On Ubuntu 22.04 with mainland-ISP IP space, direct pulls often fail" >&2
    echo "    (Cloudflare CDN resets large flows). To fix:" >&2
    echo "" >&2
    echo "      sudo cp .devcontainer/docker-daemon-mirrors.json /etc/docker/daemon.json" >&2
    echo "      sudo systemctl restart docker" >&2
    echo "      docker pull $IMAGE" >&2
    echo "" >&2
  else
    echo "    Pull it with:    docker pull $IMAGE" >&2
  fi
  exit 1
fi

if [[ -z "${DISPLAY:-}" ]]; then
  echo "[!] \$DISPLAY is empty. This script is for X11 hosts (Ubuntu 22.04 default)." >&2
  echo "    For Wayland, see: https://github.com/muqiao215/robot_base/blob/main/.devcontainer/WAYLAND.md" >&2
  exit 1
fi

# ---- X11 access --------------------------------------------------------------
# Allow local docker user to reach the X server. Safe scope; does NOT open
# the X server to the network.
xhost +local:docker >/dev/null 2>&1 || true

# ---- build docker run args ---------------------------------------------------
DOCKER_ARGS=(
  -it --rm
  --name "$CONTAINER_NAME"
  --net=host
  --env "DISPLAY=${DISPLAY}"
  --env "QT_X11_NO_MITSHM=1"
  --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
  --env "ROS_LOCALHOST_ONLY=0"
  --env "RMW_IMPLEMENTATION=${RMW}"
  --env "LIBGL_ALWAYS_SOFTWARE=1"   # software-render fallback for VMs/IGPs
  --volume "/tmp/.X11-unix:/tmp/.X11-unix:rw"
  --volume "${WORKSPACE_HOST}:${WORKSPACE_CONT}"
  --workdir "${WORKSPACE_CONT}"
)

# Optional DDS profile mount (uncomment to use)
# if [[ -n "$DDS_PROFILE_HOST" && -f "$DDS_PROFILE_HOST" ]]; then
#   DOCKER_ARGS+=( --volume "${DDS_PROFILE_HOST}:${DDS_PROFILE_CONT}:ro" )
#   DOCKER_ARGS+=( --env "FASTRTPS_DEFAULT_PROFILES_FILE=${DDS_PROFILE_CONT}" )
# fi

# ---- run ---------------------------------------------------------------------
echo "[*] Launching $IMAGE"
echo "    ROS_DOMAIN_ID = $ROS_DOMAIN_ID"
echo "    RMW           = $RMW"
echo "    Workspace     = $WORKSPACE_HOST -> $WORKSPACE_CONT"
echo "    Container     = $CONTAINER_NAME"
echo

docker run "${DOCKER_ARGS[@]}" \
  "$IMAGE" \
  bash -lc '
    set -e
    # Source the base ROS 2 Jazzy setup
    source /opt/ros/jazzy/setup.bash
    # Build the mounted workspace if install/ is missing
    if [[ ! -f /root/ros2_ws/install/setup.bash ]]; then
      echo "[*] /root/ros2_ws/install/setup.bash not found — running colcon build"
      cd /root/ros2_ws
      rosdep update -q || true
      rosdep install --from-paths src --ignore-src -r -y || true
      colcon build --symlink-install
    fi
    source /root/ros2_ws/install/setup.bash
    # Drop into a shell with everything ready
    exec "${SHELL:-bash}"
  '

# After exit, the --rm flag removes the container.
