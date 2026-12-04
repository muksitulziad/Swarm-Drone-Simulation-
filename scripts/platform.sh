# Shared by Bash entry points. Select a binary-compatible ROS/Gazebo pair.
[[ $(uname -s) == Linux ]] || { echo 'Requires native Ubuntu Linux.' >&2; return 1; }
source /etc/os-release
case "$ID:$VERSION_ID:$(dpkg --print-architecture)" in
  ubuntu:22.04:amd64) distro=humble; gazebo=harmonic ;;
  ubuntu:26.04:amd64) distro=lyrical; gazebo=jetty ;;
  *) echo "Unsupported platform: $PRETTY_NAME $(uname -m)" >&2; return 1 ;;
esac
[[ ${ROS_DISTRO:-$distro} == "$distro" && ${GZ_VERSION:-$gazebo} == "$gazebo" ]] ||
  { echo "Open a clean shell for $distro / $gazebo." >&2; return 1; }
PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search}
if [[ $distro == lyrical ]]; then PREFIX=${SWARM_PREFIX:-$HOME/.local/share/two_drone_search-lyrical}; fi

check_install_space() {
  local path available required
  for path in / "$PREFIX"; do
    required=12
    [[ $path != / ]] || required=6
    path=$(realpath -m -- "$path") || return 1
    while [[ ! -e $path ]]; do path=$(dirname -- "$path"); done
    available=$(df -Pk -- "$path" | awk 'END {print $4}')
    if [[ ! $available =~ ^[0-9]+$ ]] || (( available < required*1024*1024 )); then
      echo "Provisioning blocked: $path has ${available:-unknown} KiB free; allow at least $required GiB. Review storage before installing." >&2
      return 1
    fi
  done
}
