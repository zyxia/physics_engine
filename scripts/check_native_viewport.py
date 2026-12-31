#!/usr/bin/env python3
"""Open only self-owned native captures at two sizes and verify framebuffer metadata."""
import json
import math
from pathlib import Path
import struct
import subprocess
import sys


def main():
    root = Path(__file__).resolve().parent.parent
    output = root / "results" / "native-viewport"
    output.mkdir(parents=True, exist_ok=True)
    subprocess.run(["cargo", "build", "--offline", "--release", "-p", "physics-lab",
                    "-p", "physics-viewer", "--bin", "physics-server", "--bin", "physics-viewer"],
                   cwd=root, check=True)
    binary = root / "target/release" / ("physics-viewer.exe" if sys.platform == "win32" else "physics-viewer")
    reports = []
    for width, height in [(1280, 840), (1024, 768)]:
        name = f"{width}x{height}"
        png = output / f"{name}.png"
        # Clear only this test's generated files, so an old image cannot pass.
        for path in [png, png.with_suffix(".json")]:
            path.unlink(missing_ok=True)
        command = [str(binary), "--window-width", str(width), "--window-height", str(height),
                   "--scene", "stack", "--count", "5", "--capture", str(png),
                   "--capture-after-ticks", "120", "--exit-after-capture"]
        process = subprocess.Popen(command, cwd=root, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            stdout, stderr = process.communicate(timeout=75)
        except subprocess.TimeoutExpired:
            process.kill()  # This handle belongs only to this newly created test.
            stdout, stderr = process.communicate()
            stderr += "\nTest capture exceeded the 75 second outer deadline.\n"
        (output / f"{name}.stdout.log").write_text(stdout)
        (output / f"{name}.stderr.log").write_text(stderr)
        report = {"requested_logical_size": [width, height], "viewer_pid": process.pid,
                  "exit_code": process.returncode, "captured": False}
        if process.returncode == 0 and png.exists() and png.with_suffix(".json").exists():
            image = png.read_bytes()
            assert image[:8] == b"\x89PNG\r\n\x1a\n"
            pixels = struct.unpack_from(">II", image, 16)
            state = json.loads(png.with_suffix(".json").read_text())
            render = state["render"]
            fw, fh = render["framebuffer_width"], render["framebuffer_height"]
            assert pixels == (fw, fh)
            lw, lh = render["logical_width"], render["logical_height"]
            left = min(260, lw * 0.4)
            pixel = lambda value: math.floor(value + 0.5)
            x = pixel(left * fw / lw)
            top, bottom = pixel(74 * fh / lh), pixel((lh - 90) * fh / lh)
            expected = [x, fh - bottom, fw - x, bottom - top]
            assert render["viewport"] == expected
            assert render["scissor"] == [x, top, fw - x, bottom - top]
            assert abs(render["aspect"] - expected[2] / expected[3]) < 1e-5
            assert state["tick"] == 120 and state["telemetry"]["sampled"]
            assert render["fps"] is not None and render["fps"] > 0
            report.update(captured=True, render=render, telemetry=state["telemetry"])
            print(f"PASS {name}: {fw}x{fh} framebuffer, viewport={expected}, render FPS={render['fps']}", flush=True)
        else:
            print(f"BLOCKED {name}: native process exit {process.returncode}; see {name}.stderr.log", flush=True)
        reports.append(report)
    (output / "report.json").write_text(json.dumps(reports, indent=2))
    return 0 if all(report["captured"] for report in reports) else 1


if __name__ == "__main__":
    raise SystemExit(main())
