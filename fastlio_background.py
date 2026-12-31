"""Start and stop one detached FAST-LIO launcher in this ROS 2 workspace."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


WORKSPACE = Path(__file__).resolve().parent
RUNTIME = WORKSPACE / ".fastlio-background"
STATE = RUNTIME / "state.json"
LOG = RUNTIME / "fastlio.log"
START_TIMEOUT = 5
STOP_TIMEOUT = 120
LOCALIZATION_TIMEOUT = 60
MODES = {
    "mapping": ["map"],
    "continue": ["localize", "extend_map:=true"],
}


def boot_id():
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def process_start(pid):
    if pid < 2:
        return None
    try:
        fields = (Path("/proc") / str(pid) / "stat").read_text().rsplit(")", 1)[1].split()
    except (FileNotFoundError, ProcessLookupError):
        return None
    return int(fields[19]) if fields[0] not in ("Z", "X") else None


def running(process):
    started = process_start(process["pid"])
    return started is not None and started == process["started"]


def read_state():
    try:
        state = json.loads(STATE.read_text())
    except FileNotFoundError:
        return None
    return state if state["boot"] == boot_id() else None


def write_state(state):
    with tempfile.NamedTemporaryFile(mode="w", dir=RUNTIME, prefix="state-", delete=False) as stream:
        json.dump(state, stream)
    os.replace(stream.name, STATE)


def bag_path(mode):
    return WORKSPACE / ("map_bag" if mode == "mapping" else "extend_bag")


def supervise(lock_fd, log_offset, mode, launch_args):
    record = os.environ.get("FASTLIO_BACKGROUND_RECORD") == "1"
    try:
        # Give the ROS launcher the same SIGINT disposition as a foreground invocation.
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        recording_arg = "record:=true" if record else "record:=false"
        launcher = subprocess.Popen(
            [str(WORKSPACE / "run_fastlio.sh"), *MODES[mode], *launch_args, "rviz:=false", recording_arg],
            cwd=WORKSPACE,
        )
        state = {
            "boot": boot_id(),
            "mode": mode,
            "record": record,
            "worker": {"pid": os.getpid(), "started": process_start(os.getpid())},
            "launcher": {"pid": launcher.pid, "started": process_start(launcher.pid)},
            "log_offset": log_offset,
            "exit_code": None,
        }
        write_state(state)
    finally:
        # The start command holds the same lock until it has seen the state above.
        os.close(lock_fd)
    state["exit_code"] = launcher.wait()
    write_state(state)


def start(mode, launch_args, record, lock):
    previous = read_state()
    if previous and (running(previous["worker"]) or running(previous["launcher"])):
        raise RuntimeError(f"后台 {previous['mode']} 已在运行，PID {previous['launcher']['pid']}。")

    with LOG.open("ab") as log:
        log.write(f"\n--- {time.strftime('%Y-%m-%d %H:%M:%S %z')} {mode} ---\n".encode())
        log.flush()
        worker = subprocess.Popen(
            [sys.executable, str(Path(__file__).resolve()), "_supervise", str(lock.fileno()),
             str(log.tell()), mode, *launch_args],
            cwd=WORKSPACE,
            env={**os.environ, "FASTLIO_BACKGROUND_RECORD": "1" if record else "0"},
            # With non-terminal stdin, ROS 2 launch forwards SIGINT to its nodes.
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            pass_fds=(lock.fileno(),),
        )

    deadline = time.monotonic() + START_TIMEOUT
    while time.monotonic() < deadline:
        if worker.poll() is not None:
            break
        state = read_state()
        if state and state["worker"]["pid"] == worker.pid:
            time.sleep(0.75)
            if running(state["launcher"]):
                print(f"已后台启动 {mode}，PID {state['launcher']['pid']}。")
                if record:
                    print(f"自动录包目录 {bag_path(mode)}")
                print(f"日志在 {LOG}", flush=True)
                return state
            break
        time.sleep(0.05)
    raise RuntimeError(f"未确认后台启动成功，请查看 {LOG}")


def wait_for_localization(state):
    if not state or state["mode"] != "continue":
        raise RuntimeError("当前没有后台续建任务。")
    deadline = time.monotonic() + LOCALIZATION_TIMEOUT
    print("请保持静止，正在等待旧图重定位。", flush=True)
    messages = {
        "IMU Initial Done": "IMU 初始化完成。",
        "Searching the saved map": "正在旧图中搜索起点。",
        "Global relocalization awaiting confirmation": "已有候选位姿，正在用下一帧独立确认。",
        "Global relocalization ambiguous": "发现相似位置，正在重试。",
        "No verified global candidate": "尚未匹配到旧图，正在重试。",
        "Current scan rejected": "最新扫描未通过验证，正在重试。",
    }
    anchor = "Map extension anchored to the reference."
    retries = 0
    with LOG.open("rb") as stream:
        stream.seek(state["log_offset"])
        while time.monotonic() < deadline:
            if not running(state["launcher"]):
                raise RuntimeError(f"续建进程已退出，请查看 {LOG}")
            offset = stream.tell()
            line = stream.readline()
            if not line.endswith(b"\n"):
                stream.seek(offset)
                time.sleep(0.2)
                continue
            text = line.decode(errors="replace")
            if "[FATAL]" in text or "process has died" in text:
                raise RuntimeError(text.strip())
            if anchor in text and "Published /Odometry" in text:
                print("重定位成功，已开始续建。首条 /Odometry" + text.split("Published /Odometry", 1)[1], end="", flush=True)
                print("可以拔掉网线，开始移动。", flush=True)
                return
            for marker, message in messages.items():
                if marker in text:
                    print(message, flush=True)
                    break
            if "Global relocalization ambiguous" in text or "No verified global candidate" in text:
                retries += 1
                if retries == 2:
                    print("若仍无法确认，可在旧图范围内缓慢移动到门洞或拐角附近。", flush=True)
    print("等待超时，后台续建仍在运行。用 ./start_fastlio.sh wait 继续查看，"
          "或用 ./stop_fastlio.sh 停止并保存。", file=sys.stderr)
    sys.exit(2)


def send_interrupt(process):
    pid = process["pid"]
    try:
        if hasattr(os, "pidfd_open") and hasattr(signal, "pidfd_send_signal"):
            fd = os.pidfd_open(pid)
            try:
                if running(process):
                    signal.pidfd_send_signal(fd, signal.SIGINT)
            finally:
                os.close(fd)
        elif running(process):
            os.kill(pid, signal.SIGINT)
    except ProcessLookupError:
        pass


def save_result(state):
    if state["exit_code"] != 0:
        raise RuntimeError(f"进程已结束，退出码 {state['exit_code']}。请查看 {LOG}")

    mapping = state["mode"] == "mapping"
    messages = (
        (b"Saving map to pcd files completed",) if mapping else
        (b"Saved extended map", b"Map extension added no verified keyframes", b"Map extension added no new voxels")
    )
    result = None
    map_save_started = not mapping
    map_save_failed = False
    bag = bag_path(state["mode"]) if state.get("record") else None
    bag_marker = f"自动录包 {bag}\n".encode() if bag else None
    bag_started = False
    with LOG.open("rb") as stream:
        stream.seek(state["log_offset"])
        for line in stream:
            if bag_marker and bag_marker in line:
                bag_started = True
            if b"Saving final map after mapping has stopped" in line:
                map_save_started = True
            if mapping and b"Final map was not saved" in line:
                map_save_failed = True
            if map_save_started and any(message in line for message in messages):
                result = line.decode(errors="replace").strip()
    if bag:
        if not bag_started or not (bag / "metadata.yaml").is_file():
            raise RuntimeError(f"进程已退出，但数据包未完成保存。请查看 {LOG}")
        print(f"数据包已保存至 {bag}")
    if map_save_failed:
        raise RuntimeError(f"进程已退出，最终地图保存失败。请查看 {LOG}")
    if result is None:
        raise RuntimeError(f"进程已退出，日志中未确认 PCD 保存结果。请查看 {LOG}")
    print("后台程序已退出。")
    print(result)


def stop():
    state = read_state()
    if state is None:
        print("当前没有由启动脚本管理的后台进程。")
        return
    if running(state["launcher"]):
        send_interrupt(state["launcher"])
        outputs = "地图和数据包" if state.get("record") else "地图"
        print(f"正在等待 {state['mode']} 正常退出和保存{outputs}。", flush=True)

    deadline = time.monotonic() + STOP_TIMEOUT
    while running(state["worker"]) or running(state["launcher"]):
        if time.monotonic() >= deadline:
            raise RuntimeError(f"后台程序仍在运行，请查看 {LOG}")
        time.sleep(0.2)
    finished = read_state()
    if finished is None or finished["worker"] != state["worker"]:
        raise RuntimeError(f"后台进程的退出记录不可用，请查看 {LOG}")
    save_result(finished)


def main():
    if sys.argv[1:2] == ["_supervise"]:
        _, _, lock_fd, log_offset, mode, *launch_args = sys.argv
        supervise(int(lock_fd), int(log_offset), mode, launch_args)
        return

    parser = argparse.ArgumentParser(description="在板端后台启动或关闭 FAST-LIO。")
    commands = parser.add_subparsers(dest="command", required=True)
    starter = commands.add_parser("start", prog="./start_fastlio.sh")
    starter.add_argument("mode", choices=("map", *MODES, "wait"))
    starter.add_argument("launch_args", nargs="*", metavar="参数:=值",
                         help="record:=true 同时录包，continue 可加 wait:=false 跳过等待。")
    commands.add_parser("stop", prog="./stop_fastlio.sh")
    args = parser.parse_args()
    if args.command == "start":
        launch_args = []
        record = False
        wait = args.mode == "continue"
        if args.mode == "wait" and args.launch_args:
            starter.error("wait 只查看已启动的续建任务。")
        for arg in args.launch_args:
            name, separator, value = arg.partition(":=")
            if not separator or not name or name in ("mode", "extend_map", "rviz"):
                starter.error(f"无效的后台启动参数 {arg}")
            if name == "record":
                if value not in ("true", "false"):
                    starter.error("record 必须为 true 或 false")
                record = value == "true"
            elif name == "wait" and args.mode == "continue":
                if value not in ("true", "false"):
                    starter.error("wait 必须为 true 或 false")
                wait = value == "true"
            else:
                launch_args.append(arg)
        if record and any(arg.startswith("bag_path:=") and arg != "bag_path:=" for arg in launch_args):
            starter.error("record:=true 用于现场采集，不能同时设置 bag_path")

    RUNTIME.mkdir(mode=0o700, exist_ok=True)
    with (RUNTIME / "control.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if args.command == "stop":
            stop()
            return
        if args.mode == "wait":
            state = read_state()
        else:
            state = start("mapping" if args.mode == "map" else args.mode, launch_args, record, lock)
            if not wait:
                return

    # A second terminal must be able to stop the detached job while we wait.
    try:
        wait_for_localization(state)
    except KeyboardInterrupt:
        print("已退出等待，后台任务继续运行。可用 ./start_fastlio.sh wait 重新查看。")
        sys.exit(130)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        print(f"FAST-LIO 后台管理失败。{error}", file=sys.stderr)
        sys.exit(1)
