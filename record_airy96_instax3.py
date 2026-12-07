#!/usr/bin/env python3
"""Ubuntu desktop recorder for Airy96 and Insta360 X3."""

import argparse
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread


def export_videos(folder):
    from instax3.unpack_streams import unpack
    with TemporaryDirectory(dir=folder) as tmp:
        stage = Path(tmp)
        streams = unpack(folder, stage / "raw")
        if len(streams) != 2:
            raise ValueError(f"预期两路视频，实际检测到 {len(streams)} 路")
        output = stage / "videos"
        output.mkdir()
        for stream in streams:
            subprocess.run([
                "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
                "-framerate", "30", "-i", stream, "-map", "0:v:0",
                "-c:v", "copy", output / (stream.stem + ".mp4"),
            ], check=True)
        output.rename(folder / "videos")


def choose_session():
    import tkinter as tk
    from tkinter import messagebox, simpledialog

    window = tk.Tk()
    window.withdraw()
    name = datetime.now().strftime("采集_%Y%m%d_%H%M%S")
    try:
        while True:
            name = simpledialog.askstring(
                "雷达与相机联合采集",
                "输入本次文件夹名称（保存在主文件夹），或输入新文件夹的绝对路径。\n"
                "雷达保存到 Airy96，相机 IMU 保存到 InstaX3，视频录到 X3 存储卡。",
                initialvalue=name, parent=window,
            )
            if name is None:
                return None
            name = name.strip()
            target = Path(name).expanduser()
            if not name or (not target.is_absolute() and target.name != name):
                messagebox.showerror("文件夹名称无效", "请输入单个名称或绝对路径。", parent=window)
                continue
            target = Path.home() / target
            while subprocess.run(
                ["lsusb", "-d", "2e1a:0002"], stdout=subprocess.DEVNULL
            ).returncode != 0:
                if not messagebox.askretrycancel(
                    "等待 Insta360 X3",
                    "Ubuntu 尚未识别到 X3。请将相机开机，选择 Android USB 模式并连接数据线，"
                    "然后点击重试。雷达和相机将在识别成功后启动。",
                    parent=window,
                ):
                    return None
            try:
                target.mkdir()
            except OSError as error:
                messagebox.showerror("无法新建文件夹", str(error), parent=window)
                continue
            return target
    finally:
        window.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=30)
    parser.add_argument("--imu-port", type=int, default=7799)
    parser.add_argument("--output", type=Path, help="直接指定新实验目录，相对路径从主文件夹开始")
    args = parser.parse_args()
    if not 0 < args.seconds <= 2147483647 or not 0 < args.imu_port <= 65535:
        parser.error("采集时长或 IMU 端口无效")

    root = Path(__file__).resolve().parent
    camera = root / "build/instax3/instax3_sample"
    config = root / "airy96/airy96_ros/config/airy96.yaml"
    if not camera.is_file():
        parser.error(f"请先在当前仓库编译 X3 程序：{camera}")
    camera_cwd = None
    cache = camera.parent / "CMakeCache.txt"
    if cache.is_file():
        for line in cache.read_text().splitlines():
            if line.startswith("INSTA360_CAMERA_LIBRARY:FILEPATH="):
                sdk_bin = Path(line.partition("=")[2]).parent.parent / "bin"
                if (sdk_bin / "jsons").is_dir():
                    camera_cwd = sdk_bin
                break
    prefix = subprocess.check_output(["ros2", "pkg", "prefix", "airy96_ros"], text=True).strip()
    lidar = Path(prefix) / "lib/airy96_ros/airy96_node"
    for path in (camera, config, lidar):
        if not path.is_file():
            raise FileNotFoundError(path)

    if args.output is None:
        session = choose_session()
    else:
        session = Path.home() / args.output.expanduser()
        session.mkdir()
    if session is None:
        return 0
    bag = session / "Airy96"
    lidar_times = session / "airy96_host_time.csv"
    video = session / "InstaX3"
    print(f"雷达：{bag}\n相机：{video}", flush=True)
    stopped = False

    def request_stop(signum, frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    commands = [
        ["ros2", "bag", "record", "-o", bag, "/points", "/imu"],
        [lidar, "--ros-args", "--params-file", config, "-p", f"imu_port:={args.imu_port}",
         "-p", f"host_time_csv:={lidar_times}"],
    ]
    def start_camera():
        process = subprocess.Popen(
            [camera, "--card", video, str(args.seconds)], start_new_session=True,
            cwd=camera_cwd,
            stderr=subprocess.PIPE, text=True, errors="replace",
        )
        timeout = Event()

        def forward_errors():
            with process.stderr as stream:
                for line in stream:
                    sys.stderr.write(line)
                    if line.strip() == "[X3_WARMUP] timeout before recording":
                        timeout.set()

        reader = Thread(target=forward_errors, daemon=True)
        reader.start()
        return process, reader, timeout

    processes = []
    failed = False
    try:
        for command in commands:
            if stopped:
                break
            processes.append(subprocess.Popen(command, start_new_session=True))
        retried = False
        if not stopped:
            capture, reader, timeout = start_camera()
            processes.append(capture)
        while not stopped:
            recorder, driver, capture = processes
            if recorder.poll() is not None or driver.poll() is not None:
                print("雷达驱动或录包程序提前退出。", file=sys.stderr)
                failed = True
                break
            if capture.poll() is not None:
                reader.join()
                if capture.returncode and timeout.is_set() and not retried and not stopped:
                    retried = True
                    video.rename(session / "InstaX3_warmup_failed")
                    print("X3 录像前预热超时，正在重新连接一次。", flush=True)
                    if stopped:
                        break
                    capture, reader, timeout = start_camera()
                    processes[2] = capture
                    continue
                break
            time.sleep(0.1)
    finally:
        # Stop both producers first, then let rosbag2 flush and write metadata.
        for process in processes[1:]:
            if process.poll() is None:
                process.terminate()
        for process in processes[1:]:
            process.wait()
        if processes:
            recorder = processes[0]
            if recorder.poll() is None:
                recorder.send_signal(signal.SIGINT)
            recorder.wait()

    manifest = video / "camera_files.txt"
    if manifest.is_file():
        for name in manifest.read_text().splitlines():
            print(f"X3 卡上原片：{name}")

    camera_imu = video / "imu.csv"
    imu_rows = 0
    if camera_imu.is_file():
        with camera_imu.open() as samples:
            next(samples, None)
            imu_rows = sum(1 for row in samples if row.strip())
    print(f"X3 IMU：{imu_rows} 条")
    if not imu_rows:
        print("缺少 X3 IMU 数据，请确认已重编 X3 驱动并检查 SDK 回调。", file=sys.stderr)
        failed = True

    metadata = bag / "metadata.yaml"
    if not metadata.is_file():
        print("未生成雷达录包元数据，请检查录包日志。", file=sys.stderr)
        return 1
    import yaml
    details = yaml.safe_load(metadata.read_text())["rosbag2_bagfile_information"]
    counts = {entry["topic_metadata"]["name"]: entry["message_count"]
              for entry in details["topics_with_message_count"]}
    for topic in ("/points", "/imu"):
        count = counts.get(topic, 0)
        print(f"{topic}：{count} 条")
        if not count:
            failed = True
    if not lidar_times.is_file() or lidar_times.stat().st_size <= len(
        "stream,header_sec,header_nanosec,host_monotonic_ns\n"
    ):
        print("缺少雷达主机时间记录，请确认已重新编译 Airy96 节点。", file=sys.stderr)
        failed = True
    if len(processes) < 3 or processes[2].returncode or not manifest.is_file() or not manifest.stat().st_size:
        print("相机采集未完整结束，请检查相机日志。", file=sys.stderr)
        failed = True
    return int(failed)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, subprocess.CalledProcessError, ImportError) as error:
        sys.exit(str(error))
