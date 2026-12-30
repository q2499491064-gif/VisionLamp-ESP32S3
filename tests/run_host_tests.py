#!/usr/bin/env python3
"""Compile and run host-side C++17 unit tests directly against firmware algorithm sources."""

from __future__ import annotations

import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
CTRL_MAIN = ROOT / "firmware" / "controller_node" / "main"
CAM_MAIN = ROOT / "firmware" / "camera_node" / "main"

SOURCES = [
    ROOT / "tests" / "test_algorithms.cpp",
    CTRL_MAIN / "led_mixer.cpp",
    CTRL_MAIN / "face_pose.cpp",
    CTRL_MAIN / "pose_filter.cpp",
    CTRL_MAIN / "control_logic.cpp",
    CAM_MAIN / "pose_classifier.cpp",
]

INCLUDES = [CTRL_MAIN, CAM_MAIN]


def find_vcvars() -> pathlib.Path | None:
    if os.name != "nt":
        return None
    for base in [
        pathlib.Path(r"C:\Program Files\Microsoft Visual Studio"),
        pathlib.Path(r"C:\Program Files (x86)\Microsoft Visual Studio"),
    ]:
        if not base.exists():
            continue
        for hit in sorted(base.rglob("vcvars64.bat"), reverse=True):
            return hit
    return None


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="visionlamp_host_test_") as tmp:
        tmp_dir = pathlib.Path(tmp)
        exe_path = tmp_dir / ("test_algorithms.exe" if os.name == "nt" else "test_algorithms")

        compiler = shutil.which("g++") or shutil.which("clang++")
        if compiler:
            cmd = [
                compiler,
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-O2",
                *[f"-I{inc}" for inc in INCLUDES],
                *[str(src) for src in SOURCES],
                "-o",
                str(exe_path),
            ]
            if os.name != "nt":
                cmd.append("-lm")
            print("[host-test] compiling with", compiler)
            subprocess.run(cmd, check=True)
        else:
            vcvars = find_vcvars()
            if not vcvars:
                print("ERROR: No C++17 compiler found (g++, clang++, or MSVC Build Tools).", file=sys.stderr)
                return 1
            inc_flags = " ".join(f'/I"{inc}"' for inc in INCLUDES)
            src_args = " ".join(f'"{src}"' for src in SOURCES)
            build_cmd = tmp_dir / "build_host_tests.cmd"
            build_cmd.write_text(
                "@echo off\r\n"
                f'call "{vcvars}" >nul || exit /b 1\r\n'
                f'cl /nologo /std:c++17 /EHsc /W4 /WX /D_CRT_SECURE_NO_WARNINGS '
                f'{inc_flags} {src_args} /Fe:"{exe_path}" /Fo:"{tmp_dir}\\\\" || exit /b 1\r\n',
                encoding="utf-8",
            )
            print("[host-test] compiling with MSVC via", vcvars)
            subprocess.run(["cmd.exe", "/c", str(build_cmd)], check=True)

        print("[host-test] running", exe_path.name)
        subprocess.run([str(exe_path)], check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
