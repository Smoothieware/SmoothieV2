#!/usr/bin/env python3
"""Render candidate colcon metadata from an immutable firmware snapshot.

Run inside a dispatched build. This configures inputs; it does not compile or
qualify a library. The caller owns the generated file's scratch directory.
"""
import argparse
import json
from pathlib import Path
import sys


CLOCK_ARGUMENT = "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE=@SRC@/microros/port/time_smoothie.c"


def render_metadata(source_root: Path) -> dict:
    root = Path(source_root).resolve(strict=True)
    clock = root / "microros/port/time_smoothie.c"
    if not clock.is_file() or not clock.resolve().is_relative_to(root):
        raise ValueError("ROS clock source is missing or outside the source snapshot")
    if any(character in str(clock) for character in (";", "\n", "\r")):
        raise ValueError("ROS clock source path contains a CMake list separator or newline")
    metadata = json.loads((root / "microros/colcon.meta").read_text())
    try:
        arguments = metadata["names"]["rcutils"]["cmake-args"]
    except (KeyError, TypeError) as error:
        raise ValueError("ROS clock source setting is missing") from error
    if not isinstance(arguments, list) or arguments.count(CLOCK_ARGUMENT) != 1:
        raise ValueError("ROS clock source must use the reviewed snapshot-relative setting exactly once")
    clock_settings = [argument for argument in arguments if isinstance(argument, str) and
                      argument.split("=", 1)[0].split(":", 1)[0] == "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE"]
    if len(clock_settings) != 1:
        raise ValueError("ROS clock source setting is duplicated")
    arguments[arguments.index(CLOCK_ARGUMENT)] = "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE=" + str(clock)
    if "@SRC@" in json.dumps(metadata):
        raise ValueError("metadata contains an unreviewed source placeholder")
    return metadata


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        root = args.source_root.resolve(strict=True)
        output = args.output.resolve()
        if output.is_relative_to(root):
            raise ValueError("generated metadata must be outside the immutable source snapshot")
        metadata = render_metadata(root)
        # Exclusive creation prevents accidentally replacing another build's file.
        with output.open("x", encoding="utf-8") as stream:
            stream.write(json.dumps(metadata, indent=2) + "\n")
    except (OSError, ValueError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        return 1
    print(json.dumps({"type": "artifact", "path": str(output), "kind": "colcon_metadata"}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
