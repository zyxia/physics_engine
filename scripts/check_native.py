#!/usr/bin/env python3
"""Build and check the actual native consumer + physics producer without opening a window."""
import json
from pathlib import Path
import struct
import subprocess
import sys


ROOT = Path(__file__).resolve().parent.parent
OUTPUT = ROOT / "results" / "native-smoke"


def invalid_number(value):
    raise ValueError(f"non-finite JSON value: {value}")


def packets(path):
    """Read a snapshot capture, not a complete negotiated connection replay."""
    data = path.read_bytes()
    position = 0
    records = []
    while position < len(data):
        assert len(data) - position >= 24, "truncated header"
        magic, version, kind, size, sequence, tick = struct.unpack_from("<4sHHIIQ", data, position)
        assert magic == b"PHYS" and version == 1
        assert size <= 4 * 1024 * 1024
        assert sequence == len(records) + 1
        position += 24
        assert len(data) - position >= size, "truncated payload"
        records.append((kind, tick, data[position:position + size]))
        position += size
    return records


def run_case(viewer, name, scene, broad, solver, count, iterations, steps, debug=True):
    dump = OUTPUT / f"{name}.phys"
    command = [str(viewer), "--headless", "--scene", scene, "--broad", broad,
               "--solver", solver, "--count", str(count), "--iterations", str(iterations),
               "--steps", str(steps), "--dump", str(dump)]
    if not debug:
        command.append("--no-debug")
    process = subprocess.Popen(command, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        stdout, stderr = process.communicate(timeout=30)
    except subprocess.TimeoutExpired:
        process.kill()
        process.communicate()
        raise AssertionError(f"{name}: headless consumer exceeded deadline")
    assert process.returncode == 0, (name, stderr)
    summary = json.loads(stdout, parse_constant=invalid_number)
    assert summary["viewer_pid"] == process.pid
    assert summary["server_pid"] > 0 and summary["server_pid"] != process.pid
    assert summary["generation"] == 2 and summary["tick"] == steps
    assert summary["dynamic_count"] == count and summary["static_count"] == 1
    assert summary["collider_count"] == count + 1
    assert all(body["id"] != 0 for body in summary["bodies"])
    (OUTPUT / f"{name}.json").write_text(stdout)
    (OUTPUT / f"{name}.stderr.log").write_text(stderr)
    records = packets(dump)
    assert [kind for kind, tick, payload in records] == ([3, 4, 8, 9] if debug else [3, 4, 9])
    scene_record, frame_record = records[:2]
    assert scene_record[1] == 0 and frame_record[1] == steps
    generation, body_count = struct.unpack_from("<II", frame_record[2])
    assert generation == summary["generation"] and body_count == count
    assert len(frame_record[2]) == 8 + count * 32
    telemetry = summary["telemetry"]
    assert telemetry["sampled"] and telemetry["tick"] == steps
    assert telemetry["total_ns"] > 0
    assert sum(telemetry[name] for name in ["broad_ns", "narrow_ns", "solver_ns", "integration_ns"]) <= telemetry["total_ns"]
    if solver == "free":
        assert telemetry["solver_ns"] == 0
    kind, sample_tick, sample_bytes = records[-1]
    assert kind == 9 and sample_tick == steps and len(sample_bytes) == 48
    wire_gen, sampled, total, broad_ns, narrow_ns, solve_ns, integrate_ns = struct.unpack("<IB3x5Q", sample_bytes)
    assert wire_gen == generation and sampled == 1
    assert [total, broad_ns, narrow_ns, solve_ns, integrate_ns] == [telemetry[key] for key in ["total_ns", "broad_ns", "narrow_ns", "solver_ns", "integration_ns"]]
    for index, body in enumerate(summary["bodies"]):
        values = struct.unpack_from("<I7f", frame_record[2], 8 + index * 32)
        assert values[0] == body["id"]
        # The text report uses f32 roundtrip decimals. Compare their f32 bits.
        reported = body["position"] + body["rotation"]
        assert struct.pack("<7f", *values[1:]) == struct.pack("<7f", *reported)
    print(f"PASS {name}: viewer PID {summary['viewer_pid']} != server PID {summary['server_pid']}, "
          f"tick {steps}, {count} dynamic bodies, {24 + len(frame_record[2])}-byte state packet", flush=True)
    return summary


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    subprocess.run(["cargo", "build", "--offline", "--release", "-p", "physics-lab",
                    "-p", "physics-viewer", "--bin", "physics-server", "--bin", "physics-viewer"],
                   cwd=ROOT, check=True, timeout=180)
    viewer = ROOT / "target" / "release" / ("physics-viewer.exe" if sys.platform == "win32" else "physics-viewer")
    stack = run_case(viewer, "stack", "stack", "sap", "pgs", 5, 20, 600)
    assert abs(stack["bodies"][0]["position"][1] - 0.5) < 0.003
    nxn = run_case(viewer, "chain-nxn", "chain", "nxn", "pgs", 20, 40, 600)
    sap = run_case(viewer, "chain-sap", "chain", "sap", "pgs", 20, 40, 600)
    assert nxn["bodies"] == sap["bodies"]
    assert nxn["joint_count"] == sap["joint_count"] == 20
    assert nxn["contacts"] == sap["contacts"] and nxn["pairs"] == sap["pairs"]
    free = run_case(viewer, "free-flight", "stack", "sap", "free", 1, 0, 120)
    assert abs(free["bodies"][0]["position"][1] - (-4.395875)) < 1e-6
    run_case(viewer, "large-state", "stack", "sap", "free", 2048, 0, 1, debug=False)
    print("Native two-process headless check passed. No window/GPU initialization was requested.")


if __name__ == "__main__":
    main()
