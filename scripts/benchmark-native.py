"""Exercise fsd-apviz's built-in benchmark on a local X11 display."""
import argparse
import ctypes as c
import json
from pathlib import Path
import shutil
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def window(x11, display, width, height):
    x11.XDefaultRootWindow.restype = c.c_ulong
    root = c.c_ulong(x11.XDefaultRootWindow(display))
    x11.XCreateSimpleWindow.restype = c.c_ulong
    xid = x11.XCreateSimpleWindow(display, root, 0, 0, width, height, 0, 0, 0)
    x11.XSync(display, 0)
    return xid  # Leave it unmapped. Closing the display destroys it.


def assets():
    # The controller requires a firmware slot name. Use only the public models.
    slots = [("plate", None), ("Model3", "car"), ("carmidsize", None),
             ("suv", None), ("pickuptruck", None), ("smalltruck", None),
             ("largetruck", None), ("walking_ped", "pedestrian")]
    for name, model in slots:
        data = (ROOT / "assets/models" / f"{model}.glb").read_bytes() if model else b""
        yield struct.pack("<16sI", name.encode(), len(data)) + data


def run(args, xid):
    finish = dict(color=0x2D44AF, metallic=0.6, roughness=0.3, trim="black")
    command = [args.binary, str(xid), str(args.width), str(args.height), "Model3",
               json.dumps(finish), "--benchmark-night" if args.night else "--benchmark-day"]
    if args.recording:
        command.append(str(round(args.start * 1e9)))
    with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
        try:
            with process.stdin as stream:
                stream.writelines(assets())
                if args.recording:
                    with args.recording.open("rb") as source:
                        shutil.copyfileobj(source, stream)
        except BrokenPipeError:
            # The benchmark exits after sampling even on a longer recording.
            pass
        return process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "viewer/target/apviz/fsd-apviz")
    parser.add_argument("--width", type=int, default=480)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--night", action="store_true")
    parser.add_argument("--start", type=float, default=0, help="seconds into the recording")
    parser.add_argument("recording", nargs="?", type=Path, help="local FSDLOG v2 file")
    args = parser.parse_args()
    if args.start < 0 or (args.start and not args.recording):
        parser.error("--start requires a recording and a nonnegative offset")
    if not (0 < args.width <= 65535 and 0 < args.height <= 65535):
        parser.error("invalid X11 window size")
    x11 = c.CDLL("libX11.so.6")
    x11.XOpenDisplay.restype = c.c_void_p
    display = c.c_void_p(x11.XOpenDisplay(None))
    if not display:
        parser.error("cannot open DISPLAY")
    try:
        return run(args, window(x11, display, args.width, args.height))
    finally:
        x11.XCloseDisplay(display)


if __name__ == "__main__":
    raise SystemExit(main())
