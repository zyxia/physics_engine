#!/usr/bin/env python3
"""Exercise the actual viewer binary over HTTP, using only Python's standard library."""
import argparse
import json
import math
from pathlib import Path
import select
import subprocess
import urllib.error
import urllib.request


def invalid_number(value):
    raise ValueError(f"non-finite JSON number: {value}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--release", action="store_true")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    build = ["cargo", "build", "--offline", "--bin", "viewer"]
    if args.release:
        build.append("--release")
    subprocess.run(build, cwd=root, check=True)
    binary = root / "target" / ("release" if args.release else "debug") / "viewer"
    process = subprocess.Popen(
        [str(binary), "--port", "0"], cwd=root, stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, text=True,
    )
    try:
        if not select.select([process.stdout], [], [], 10)[0]:
            raise RuntimeError("viewer did not announce its URL within 10 seconds")
        first = process.stdout.readline().strip()
        if "http://127.0.0.1:" not in first:
            raise RuntimeError(f"viewer failed to start: {first}")
        base = first.split()[-1]
        # Explicitly bypass shell/browser proxy settings for the local smoke test.
        client = urllib.request.build_opener(urllib.request.ProxyHandler({}))

        def request(path, method="GET", status=200):
            req = urllib.request.Request(base + path, method=method)
            try:
                response = client.open(req, timeout=15)
            except urllib.error.HTTPError as error:
                response = error
            with response:
                assert response.status == status, (path, response.status)
                body = response.read()
                if "application/json" in response.headers.get("Content-Type", ""):
                    return json.loads(body, parse_constant=invalid_number)
                return body

        for path in ["/", "/viewer.js", "/viewer.css"]:
            assert len(request(path)) > 100
        initial = request("/api/state")
        assert initial["step"] == 0 and initial["time"] == 0
        assert len(initial["bodies"]) == 6 and len(initial["colliders"]) == 6
        assert initial["colliders"][0]["half_extents"] == [10, 0.5, 10]
        assert request("/api/state") == initial
        request("/api/step?steps=1", status=405)
        assert request("/api/state") == initial
        stepped = request("/api/step?steps=1", "POST")
        assert stepped["step"] == 1 and stepped["time"] == 1 / 120
        assert stepped["bodies"][1]["position"][1] < initial["bodies"][1]["position"][1]
        for path in ["/api/step?steps=0", "/api/step?steps=241", "/api/reset?count=65", "/api/reset?solver=xpbd"]:
            assert "error" in request(path, "POST", status=400)
            assert request("/api/state") == stepped
        assert request("/api/reset", "POST") == initial
        print("PASS: assets, state JSON, read-only inspection, exact single step, reset, invalid requests")

        request("/api/reset?scene=stack&count=1&solver=pgs", "POST")
        settled = request("/api/step?steps=240", "POST")
        assert abs(settled["bodies"][1]["position"][1] - 0.5) < 0.003
        request("/api/reset?scene=stack&count=1&solver=free&iterations=0", "POST")
        free = request("/api/step?steps=120", "POST")
        assert abs(free["bodies"][1]["position"][1] - (-4.395875)) < 1e-12
        print("PASS: PGS lands at y≈0.5; actual Rust FreeFlight reaches y=-4.395875 at t=1 s")

        snapshots = []
        for broad in ["nxn", "sap"]:
            chain = request(f"/api/reset?scene=chain&count=20&solver=pgs&broad={broad}&iterations=40", "POST")
            assert len(chain["joints"]) == 20
            for _ in range(5):
                chain = request("/api/step?steps=120", "POST")
            assert chain["step"] == 600 and chain["time"] == 5
            assert chain["stats"]["unsupported"] == 0
            assert math.isfinite(chain["stats"]["max_joint_error"])
            snapshots.append(chain)
        for key in ["bodies", "colliders", "joints", "pairs", "contacts", "stats"]:
            assert snapshots[0][key] == snapshots[1][key], key
        print("PASS: 20-link chain, 600 steps; NxN/SAP bodies, contacts, candidates, joints and statistics identical")
        print("Viewer HTTP smoke check passed.")
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        process.stdout.close()
        process.stderr.close()


if __name__ == "__main__":
    main()
