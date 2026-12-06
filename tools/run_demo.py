"""Build and run the existing SIL demos alongside a local synthetic dashboard."""
import argparse
import json
import subprocess
import sys
import time
from pathlib import Path
from urllib.error import URLError
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]


def run(command, cwd=ROOT):
    print("\n>>> " + subprocess.list2cmdline([str(part) for part in command]), flush=True)
    subprocess.run(command, cwd=cwd, check=True)


def executable(build_dir, name):
    suffix = ".exe" if sys.platform == "win32" else ""
    candidates = (
        build_dir / "Release" / (name + suffix),
        build_dir / name / "Release" / (name + suffix),
        build_dir / (name + suffix),
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError("Could not locate built executable: " + name)


def wait_for_dashboard(process, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError("Dashboard server exited before becoming ready")
        try:
            with urlopen("http://127.0.0.1:5000/health", timeout=0.5) as response:
                status = json.loads(response.read())
                if status.get("status") == "ok" and not status.get("engine_connected"):
                    return
        except (URLError, TimeoutError, json.JSONDecodeError):
            time.sleep(0.1)
    raise TimeoutError("Dashboard did not become ready at http://127.0.0.1:5000")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration-seconds", type=float, default=300.0,
                        help="How long to keep the local SIL dashboard available (default: 300)")
    args = parser.parse_args()
    if args.duration_seconds < 0:
        parser.error("--duration-seconds must be non-negative")

    build_dir = ROOT / "build"
    run(["cmake", "-S", str(ROOT), "-B", str(build_dir), "-DBUILD_TESTING=ON"])
    run(["cmake", "--build", str(build_dir), "--config", "Release", "--parallel"])
    run(["ctest", "--test-dir", str(build_dir), "-C", "Release", "--output-on-failure"])
    run([sys.executable, "-m", "unittest", "-v", "test_server"], cwd=ROOT / "dashboard_visualizer")
    run([sys.executable, "-m", "unittest", "discover", "-s", str(ROOT / "tests" / "sil"),
         "-p", "test_airframe_sizing.py", "-v"])

    server_process = subprocess.Popen(
        [sys.executable, str(ROOT / "dashboard_visualizer" / "server.py")],
        cwd=ROOT,
    )
    try:
        wait_for_dashboard(server_process)
        print("\nDashboard: http://127.0.0.1:5000")
        print("Synthetic SIL display only; faults toggle labels and do not reach the engine.")
        for name in ("aerospace_demo", "mission_demo", "maritime_patrol_demo"):
            run([str(executable(build_dir, name))])

        deadline = time.monotonic() + args.duration_seconds
        print("\nDashboard preview active for %.0f seconds. Press Ctrl+C to stop." %
              args.duration_seconds, flush=True)
        while time.monotonic() < deadline:
            if server_process.poll() is not None:
                raise RuntimeError("Dashboard server stopped unexpectedly")
            time.sleep(min(0.5, max(0.0, deadline - time.monotonic())))
    except KeyboardInterrupt:
        print("\nStopping SIL preview.")
    finally:
        if server_process.poll() is None:
            server_process.terminate()
            try:
                server_process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                server_process.kill()
                server_process.wait()


if __name__ == "__main__":
    main()
