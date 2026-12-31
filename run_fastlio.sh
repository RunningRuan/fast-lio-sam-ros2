#!/usr/bin/env bash
set -eo pipefail

mode=${1:-localize}
if (( $# > 0 )); then
    shift
fi
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)

# Invoked by ROS launch with the same ROS environment as the mapping node.
record_live_bag() {
    # ROS launch can stop the recorder while this shell is still preparing it.
    trap 'exit 130' INT
    local bag_name=${1:-}
    case "$bag_name" in
        map_bag|extend_bag) ;;
        *) printf '无效的自动录包名称 %s\n' "$bag_name" >&2; return 1 ;;
    esac
    shift
    local bag="$workspace/$bag_name"
    exec 9>"$workspace/.$bag_name.lock"
    if ! flock -n 9; then
        printf '数据包正在录制 %s\n' "$bag" >&2
        return 1
    fi
    if [[ -L "$bag" || ( -e "$bag" && ! -d "$bag" ) ]]; then
        printf '录包路径应为普通目录 %s\n' "$bag" >&2
        return 1
    fi
    # Check that rosbag2 is available before replacing the previous recording.
    ros2 bag record --help >/dev/null
    rm -rf --one-file-system -- "$bag"
    printf '自动录包 %s\n' "$bag"
    exec ros2 bag record -o "$bag" "$@"
}

case "$mode" in
    _record_live_bag) record_live_bag "$@"; exit ;;
    -h|--help|help)
        cat <<'EOF'
用法
  ./run_fastlio.sh build
  ./run_fastlio.sh map [launch 参数...]
  ./run_fastlio.sh localize [launch 参数...]
  ./run_fastlio.sh localize extend_map:=true [extension_map_path:=/path/to/new.pcd]
  ./run_fastlio.sh replay bag_path:=/data/rosbag2
  ./run_fastlio.sh ros bag record [ros2 参数...]

省略模式时加载旧地图定位。使用 rviz:=true 启动 RViz 2。
extend_map:=true 时续建结果默认保存到本次加载的 PCD。
默认不录包。建图或续建加 record:=true 时，分别写入工作区的 map_bag 或 extend_bag，
并覆盖该模式的上一个包。
EOF
        exit 0
        ;;
    build|map|localize|replay|ros) ;;
    *) printf '未知模式 %s\n' "$mode" >&2; exit 1 ;;
esac

default_distro=humble
if [[ ! -r /opt/ros/humble/setup.bash && -r /opt/ros/foxy/setup.bash ]]; then
    default_distro=foxy
fi
ros_distro=${FASTLIO_ROS2_DISTRO:-${ROS_DISTRO:-$default_distro}}
ros_setup=${FASTLIO_ROS2_SETUP:-/opt/ros/$ros_distro/setup.bash}
if [[ "${ROS_VERSION:-}" == 1 ]]; then
    printf '请从未加载 ROS 1 的终端启动 ROS 2 版。\n' >&2
    exit 1
fi
if [[ ! -r "$ros_setup" ]]; then
    printf '找不到 ROS 2 环境 %s\n' "$ros_setup" >&2
    exit 1
fi
source "$ros_setup"
if [[ "${ROS_VERSION:-}" != 2 ]]; then
    printf '该脚本需要 ROS 2。\n' >&2
    exit 1
fi

if [[ "$mode" == build ]]; then
    cd -- "$workspace"
    jobs=${FASTLIO_JOBS:-1}
    [[ "$jobs" =~ ^[1-9][0-9]*$ ]] || { printf 'FASTLIO_JOBS 应为正整数。\n' >&2; exit 1; }
    export MAKEFLAGS=${MAKEFLAGS:--j$jobs}
    export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-$jobs}
    exec colcon --log-base log-fastlio build --base-paths src \
        --build-base build-fastlio --install-base install-fastlio \
        --packages-select fast_lio_sam_ros2 --executor sequential "$@"
fi

if [[ -r "$workspace/install-fastlio/local_setup.bash" ]]; then
    source "$workspace/install-fastlio/local_setup.bash"
elif [[ "$mode" != ros ]]; then
    printf '请先运行 %s/run_fastlio.sh build。\n' "$workspace" >&2
    exit 1
fi
if [[ "$ROS_DISTRO" == foxy ]]; then
    unitree_dds=${FASTLIO_CYCLONEDDS_LIB-$HOME/unitree_sdk2-main/thirdparty/lib/$(uname -m)/libddsc.so}
    if [[ -r "$unitree_dds" && "${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" == rmw_cyclonedds_cpp ]]; then
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        export LD_PRELOAD="$unitree_dds${LD_PRELOAD:+:$LD_PRELOAD}"
    fi
fi
if [[ "$mode" == ros ]]; then
    exec ros2 "$@"
fi

record=false
launch_args=()
for arg in "$@"; do
    case "$arg" in
        record:=true|record:=false) record=${arg#record:=} ;;
        record:=*) printf 'record 必须为 true 或 false。\n' >&2; exit 1 ;;
        *) launch_args+=("$arg") ;;
    esac
done
unset FASTLIO_RECORD_RUNNER
if [[ "$record" == true ]]; then
    export FASTLIO_RECORD_RUNNER="$workspace/run_fastlio.sh"
fi
exec ros2 launch fast_lio_sam_ros2 unitree.launch.py "mode:=$mode" "${launch_args[@]}"
