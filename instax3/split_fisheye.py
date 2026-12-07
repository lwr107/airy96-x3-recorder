"""Inspect and split the side-by-side X3 preview captured by instax3_sample."""

import argparse
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["preview", "split"])
    parser.add_argument("video", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if not args.video.is_file():
        parser.error(f"Missing video: {args.video}")

    base = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-n",
            "-xerror", "-i", str(args.video)]
    if args.mode == "preview":
        subprocess.run(base + ["-frames:v", "1", str(args.output)], check=True)
        if not args.output.is_file() or args.output.stat().st_size == 0:
            parser.exit(1, "No frame decoded.\n")
        return

    if args.output.exists():
        parser.error("Choose a new output directory.")
    args.output.mkdir()
    command = base + ["-filter_complex",
                      "[0:v]split=2[a][b];[a]crop=iw/2:ih:0:0[L];[b]crop=iw/2:ih:iw/2:0[R]"]
    help_text = subprocess.check_output(["ffmpeg", "-hide_banner", "-h", "full"])
    timing = ["-fps_mode", "passthrough"] if b"-fps_mode" in help_text else ["-vsync", "0"]
    for side, label in [("left", "L"), ("right", "R")]:
        folder = args.output / side
        folder.mkdir()
        command.extend(["-map", f"[{label}]", *timing, str(folder / "%06d.png")])
    subprocess.run(command, check=True)
    left = {p.name for p in (args.output / "left").glob("*.png")}
    right = {p.name for p in (args.output / "right").glob("*.png")}
    if not left or left != right:
        parser.exit(1, "Incomplete frame pairs.\n")
    print(f"{len(left)} frame pairs")


if __name__ == "__main__":
    main()
