# NOMAD Raspberry Pi 5: native Humble environment.
# Usage: source ~/nomad_ros.sh
if [ -n "${ROS_DISTRO:-}" ] && [ "$ROS_DISTRO" != humble ]; then
    printf '다른 ROS 환경이 이미 활성화돼 있습니다. 새 터미널에서 Humble을 사용하세요.\n' >&2
    return 1
fi
_nomad_ros_prefix=/home/user/nomad_native_tools/mamba/envs/nomad_humble
case ":$PATH:" in
    *":$_nomad_ros_prefix/bin:"*) ;;
    *) export PATH="$_nomad_ros_prefix/bin:$PATH" ;;
esac
case ":${LD_LIBRARY_PATH:-}:" in
    *":$_nomad_ros_prefix/lib:"*) ;;
    *) export LD_LIBRARY_PATH="$_nomad_ros_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
esac
source "$_nomad_ros_prefix/setup.bash"
unset _nomad_ros_prefix
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
