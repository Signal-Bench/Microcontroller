"""Build/run the status renderer tests; optionally export the actual screen as PNG."""
import argparse
import os
from pathlib import Path
import shlex
import shutil
import struct
import subprocess
import zlib

ROOT = Path(__file__).resolve().parents[2]


def compiler_command():
    if os.environ.get("CC"):
        return shlex.split(os.environ["CC"], posix=os.name != "nt")
    for name in ("gcc", "clang", "zig"):
        executable = shutil.which(name)
        if executable:
            return [executable] + (["cc"] if name == "zig" else [])
    zig = ROOT / "build/host_tools/ziglang" / ("zig.exe" if os.name == "nt" else "zig")
    if zig.is_file():
        return [str(zig), "cc"]
    raise SystemExit("No host C compiler found; set CC or use gcc, clang, or Zig.")


def write_png(raw_path, output_path):
    raw = raw_path.read_bytes()
    width, height = 240, 320
    assert len(raw) == width * height * 2
    rows = bytearray()
    for y in range(height):
        rows.append(0)  # PNG filter: none
        for x in range(width):
            offset = (y * width + x) * 2
            value = (raw[offset] << 8) | raw[offset + 1]
            rows.extend((((value >> 11) & 31) * 255 // 31,
                         ((value >> 5) & 63) * 255 // 63, (value & 31) * 255 // 31))

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_bytes(b"\x89PNG\r\n\x1a\n" +
                            chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)) +
                            chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))
    print(f"Screen preview: {output_path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", type=Path, help="Write a PNG rendered by the production C code.")
    args = parser.parse_args()
    output_dir = ROOT / "build/display_tests"
    output_dir.mkdir(parents=True, exist_ok=True)
    executable = output_dir / ("test_display.exe" if os.name == "nt" else "test_display")
    command = compiler_command() + ["-std=c11", "-Wall", "-Wextra", "-Werror", "-g",
                                    "-I", str(ROOT / "main"),
                                    str(ROOT / "main/display_tests/test_display.c"),
                                    str(ROOT / "main/signalbench_display_view.c"), "-o", str(executable)]
    subprocess.run(command, check=True)
    raw_path = output_dir / "preview.rgb565"
    subprocess.run([str(executable)] + ([str(raw_path)] if args.preview else []), check=True)
    if args.preview:
        write_png(raw_path, args.preview.resolve())


if __name__ == "__main__":
    main()
