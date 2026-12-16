"""Resolve one downloaded pair and verify its Pico copies before card removal."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
from urllib.parse import unquote, urlsplit

from archive_recording import check, info
from export_pair import PATTERN


def verified_pair(session):
    report = json.loads((session/"recording_summary.json").read_text())
    check(report.get("archive_validation") == "pass", "Archive validation did not pass")
    serials, groups, paths = set(), set(), []
    for i, lens in enumerate(("00", "10")):
        cam = report["camera"][f"lens{i}"]
        name = cam["insv"]
        match = PATTERN.fullmatch(name)
        check(Path(name).name == name and match and match[2] == lens, "Invalid archived lens name")
        mp4 = Path(name).with_suffix(".mp4").name
        check(cam["mp4"] == mp4 and cam["packet_validation"]["status"] == "identical",
              "MP4 packet validation missing")
        evidence = cam["download"]
        remote = evidence["sd_path"]
        path = Path(unquote(urlsplit(remote).path))
        check(path.name == name and evidence["status"] == "measured" and
              evidence["sdk_return"] is True and evidence["progress_complete"] is True,
              "Invalid SDK download evidence")
        serial = evidence.get("camera_serial")
        check(isinstance(serial, str) and serial, "Archive has no download camera serial")
        serials.add(serial)
        groups.add((str(path.parent), match[1], match[3]))
        paths.append(remote)
        for file in (name, mp4):
            local = session/"InstaX3"/file
            expected = report["outputs"]["InstaX3/"+file]
            check(local.is_file() and not local.is_symlink() and expected["bytes"] > 0 and
                  info(local) == {"bytes": expected["bytes"], "sha256": expected["sha256"]},
                  f"Archived copy failed verification: {local}")
    check(len(serials) == len(groups) == 1, "Camera serial or recording group differs across lenses")
    return serials.pop(), paths


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("transfer")
    parser.add_argument("session", type=Path)
    args = parser.parse_args()
    try:
        serial, paths = verified_pair(args.session)
        subprocess.run([args.transfer, "delete-pair", serial, *paths], check=True, timeout=120)
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        sys.exit(f"Camera cleanup incomplete: {exc}")
