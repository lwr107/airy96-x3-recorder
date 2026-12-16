#!/usr/bin/env python3
"""Select and verify a complete X3 pair from this recording's SD card snapshots."""
import hashlib
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from collections import defaultdict
from pathlib import Path
from urllib.parse import unquote, urlsplit

PATTERN = re.compile(r"(.+)_(00|10)_(\d+)\.insv$", re.I)


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(4 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def local_key(remote):
    return unquote(urlsplit(remote).path).casefold()


def select_pair(before, after, confirmed):
    old = {local_key(path) for path in before if path}
    confirmed_names = {local_key(path).rsplit("/", 1)[-1] for path in confirmed if path}
    groups = defaultdict(lambda: defaultdict(set))
    for remote in after:
        key = local_key(remote)
        if key in old:
            continue
        parent, _, name = key.rpartition("/")
        match = PATTERN.fullmatch(name)
        if match:
            groups[parent, match[1], match[3]][match[2]].add(remote)
    # An unconfirmed extra group, duplicate lens, or segmented recording is
    # ambiguous. Preserve the snapshots for recovery instead of selecting latest.
    if len(groups) != 1 or not confirmed_names:
        return None
    lenses = next(iter(groups.values()))
    if any(len(lenses.get(lens, ())) != 1 for lens in ("00", "10")):
        return None
    pair = tuple(next(iter(lenses[lens])) for lens in ("00", "10"))
    names = {local_key(path).rsplit("/", 1)[-1] for path in pair}
    confirmed_insv = {name for name in confirmed_names if PATTERN.fullmatch(name)}
    return pair if names & confirmed_names and confirmed_insv <= names else None


def notice(message, log):
    print(message, flush=True)
    print(message, file=log, flush=True)


def stop(process):
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def invoke(command, seconds, log, progress=None, idle_seconds=60):
    print(*command, file=log, flush=True)
    with subprocess.Popen(command, stdout=log, stderr=log) as process:
        try:
            started = last_growth = last_notice = time.monotonic()
            size = 0
            while True:
                wait_seconds = min(5, idle_seconds, seconds) if progress else seconds
                try:
                    return process.wait(timeout=wait_seconds)
                except subprocess.TimeoutExpired:
                    now = time.monotonic()
                    if progress:
                        try:
                            current = progress.stat().st_size
                        except FileNotFoundError:
                            current = 0
                        if current > size:
                            size, last_growth = current, now
                        if now-last_growth >= idle_seconds:
                            notice(f"{progress.name} 已连续 {idle_seconds} 秒未收到新数据，"
                                   f"当前 {size:,} 字节，结束本次尝试", log)
                            break
                        if now-last_notice >= 10:
                            notice(f"{progress.name} 已下载 {size:,} 字节，"
                                   f"等待 {int(now-started)} 秒", log)
                            last_notice = now
                    if now-started >= seconds:
                        notice(f"命令超过 {seconds} 秒，结束本次尝试", log)
                        break
            stop(process)
            return 124
        except BaseException:
            stop(process)
            raise


def verify_video(path):
    proc = subprocess.run(["ffprobe", "-v", "error", "-count_packets", "-select_streams", "v:0",
                           "-show_entries", "stream=codec_name,width,height,nb_frames,nb_read_packets",
                           "-of", "json", str(path)], capture_output=True, text=True, timeout=180)
    stream = json.loads(proc.stdout or "{}").get("streams", [])
    if (proc.returncode or proc.stderr.strip() or len(stream) != 1 or
            min(int(stream[0].get(field, 0)) for field in ("width", "height", "nb_read_packets")) <= 0):
        raise ValueError(f"ffprobe failed on {path.name}: {proc.stderr.strip()}")
    declared = stream[0].get("nb_frames")
    if declared and declared != "N/A" and int(declared) != int(stream[0]["nb_read_packets"]):
        raise ValueError("ffprobe declared frame and scanned packet counts differ")
    return stream[0]


def downloaded_files(root):
    """Match the saved SDK manifest to the two files confirmed for this recording."""
    pair = select_pair(*[(root/name).read_text().splitlines() for name in (
        "camera_files_before.txt", "camera_files_after.txt", "card_capture/camera_files.txt")])
    entries = json.loads((root/"download_manifest.json").read_text())["files"]
    if not pair or len(entries) != 2:
        raise ValueError("Missing confirmed two-lens download manifest")
    for remote in pair:
        name = Path(unquote(urlsplit(remote).path)).name
        data = entries[name]
        path = root/name
        if (path.is_symlink() or not path.is_file() or data["sd_path"] != remote or
                data["sdk_return"] is not True or data["progress_complete"] is not True or
                not data["sdk_total_bytes"] == data["sdk_current_bytes"] == data["size_bytes"] == path.stat().st_size > 0):
            raise ValueError(f"Invalid downloaded original: {name}")
        if "sha256" in data and data["sha256"] != sha(path):
            raise ValueError(f"Downloaded original checksum mismatch: {name}")
        yield path, data


def remux(path, timeout, log):
    target = path.with_suffix(".mp4")
    with tempfile.TemporaryDirectory(dir=path.parent, prefix=".remux-") as tmp:
        pending = Path(tmp)/target.name
        notice(f"正在生成并验证 {target.name}", log)
        rc = invoke(["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-xerror", "-i",
                     str(path), "-map", "0:v:0", "-map", "0:a?", "-c", "copy",
                     "-movflags", "+faststart", str(pending)], timeout, log)
        if rc:
            raise ValueError(f"{target.name}: ffmpeg returned {rc}")
        verify_video(pending)
        pending.rename(target)


def run(binary, root, timeout, resume=False, idle_seconds=60, download_only=False):
    before = (root/"camera_files_before.txt").read_text().splitlines()
    confirmed = (root/"card_capture"/"camera_files.txt").read_text().splitlines()
    attempts = root/"transfer_attempts"
    attempts.mkdir(exist_ok=resume)
    if resume:
        attempts = Path(tempfile.mkdtemp(prefix="retry_", dir=attempts))
    with (root/"export.log").open("a") as log:
        after = root/"camera_files_after.txt"
        pair = select_pair(before, after.read_text().splitlines(), confirmed) if resume and after.is_file() else None
        if not pair:
            notice("正在核对 X3 SD 卡上的双路文件", log)
            for i in range(1, 16):
                snapshot = attempts/f"after_{i:02}.txt"
                if invoke([binary, "list", str(snapshot)], 20, log) == 0:
                    pair = select_pair(before, snapshot.read_text().splitlines(), confirmed)
                    if pair:
                        if not after.exists():
                            with after.open("xb") as destination:
                                destination.write(snapshot.read_bytes())
                        break
                time.sleep(2)
        if not pair:
            raise ValueError("Unique complete recording group missing from SD card snapshots")

        expected_names = [unquote(urlsplit(remote).path).rsplit("/", 1)[-1] for remote in pair]
        destinations = [root/"download_manifest.json"]
        for name in expected_names:
            destinations.extend((root/name, root/Path(name).with_suffix(".mp4")))
        if any(path.exists() or path.is_symlink() for path in destinations):
            raise ValueError("录制目录中已有导出文件，请检查现有文件。补导出不会覆盖它们")

        files = {}
        staged = []
        for lens, remote, name in zip(("00", "10"), pair, expected_names):
            for i in range(1, 3):
                notice(f"下载镜头 {lens}，第 {i}/2 次尝试：{name}", log)
                folder = attempts/f"lens{lens}_attempt{i}"
                folder.mkdir()
                path, evidence = folder/name, folder/"download.json"
                rc = invoke([binary, "download", remote, str(path), str(evidence)], timeout, log,
                            progress=path, idle_seconds=idle_seconds)
                if rc != 0:
                    notice(f"{name} 下载未完成（返回码 {rc}）", log)
                    continue
                data = json.loads(evidence.read_text())
                actual = path.stat().st_size
                if (data.get("sdk_return") is not True or data.get("progress_complete") is not True or
                        not data["sdk_total_bytes"] == data["sdk_current_bytes"] == data["size_bytes"] == actual > 0):
                    continue
                try:
                    notice(f"正在验证 {name}", log)
                    data["video_packet_scan"] = verify_video(path)
                except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
                    notice(f"{name} 校验失败：{exc}", log)
                    continue
                with path.open("rb") as downloaded:
                    os.fsync(downloaded.fileno())
                files[name] = {**data, "sha256": sha(path), "sd_path": remote, "evidence": str(evidence.relative_to(root))}
                staged.append(path)
                break
            else:
                raise ValueError(f"镜头 {lens} 未能下载完整 INSV，已保留本次传输证据")

        pending_manifest = attempts/"download_manifest.json"
        pending_manifest.write_text(json.dumps({"files": files}, indent=2)+"\n")
        for src in staged:
            src.rename(root/src.name)
        pending_manifest.rename(root/"download_manifest.json")
        if not download_only:
            for path in staged:
                remux(root/path.name, timeout, log)
        return 0


def terminate(signum, _):
    raise SystemExit(128 + signum)


def resume_download(binary, root, timeout):
    status_file = root.parent/"Airy96/capture_status.json"
    capture = json.loads(status_file.read_text()) if status_file.is_file() else {}
    if "delete_from_camera" not in capture:
        return run(binary, root, timeout, resume=True)
    if not (root/"download_manifest.json").exists():
        run(binary, root, timeout, resume=True, download_only=True)
    list(downloaded_files(root))
    if capture["recording_status"] != "complete" or capture["forced_child_stop"]:
        raise ValueError("INSVs saved, but the original sensor capture was incomplete")
    capture.update(last_stage="finished", exit_code=0, export_exit_code=0)
    tmp = status_file.with_suffix(".tmp")
    tmp.write_text(json.dumps(capture, indent=2)+"\n")
    tmp.replace(status_file)
    if capture["delete_from_camera"]:
        subprocess.run([sys.executable, str(Path(__file__).with_name("clean_camera.py")),
                        binary, str(root.parent)], check=True)
    return 0


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, terminate)
    try:
        binary, root, timeout = sys.argv[1], Path(sys.argv[2]), int(sys.argv[3])
        if "--resume" in sys.argv[4:]:
            sys.exit(resume_download(binary, root, timeout))
        sys.exit(run(binary, root, timeout, download_only="--download-only" in sys.argv[4:]))
    except (KeyError, OSError, ValueError, subprocess.SubprocessError) as exc:
        print(exc, file=sys.stderr)
        sys.exit(6)
