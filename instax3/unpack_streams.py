"""Extract X3 SDK streams from a capture directory into a new subdirectory."""
import argparse
import csv
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory


def unpack(folder, dest=None):
    dest = dest or folder / "streams"
    if dest.exists():
        raise ValueError(f"输出目录已存在：{dest}")
    with TemporaryDirectory(dir=folder) as tmp:
        stage = Path(tmp) / "streams"
        stage.mkdir()
        with ExitStack() as stack:
            data = stack.enter_context((folder / "video.bin").open("rb"))
            index = stack.enter_context((folder / "packets.csv").open(newline=""))
            outputs = {}
            for row in csv.DictReader(index):
                offset, size = int(row["offset"]), int(row["size"])
                if offset != data.tell() or size <= 0:
                    raise ValueError(f"无效的包索引：{offset}, {size}")
                packet = data.read(size)
                if len(packet) != size:
                    raise ValueError("video.bin 提前结束")
                key = int(row["stream_index"]), int(row["stream_type"])
                if key not in outputs:
                    path = stage / f"stream_{key[0]}_type_{key[1]}.bin"
                    outputs[key] = stack.enter_context(path.open("xb"))
                outputs[key].write(packet)
            if not outputs or data.read(1):
                raise ValueError("视频数据与索引不完整或不匹配")
        stage.rename(dest)
    return sorted(dest.iterdir())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    try:
        for path in unpack(parser.parse_args().folder):
            print(path)
    except (OSError, KeyError, ValueError) as error:
        parser.exit(1, f"{error}\n")
