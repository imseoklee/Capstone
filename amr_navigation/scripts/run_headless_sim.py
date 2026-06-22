#!/usr/bin/env python3
"""Headless launcher for the Capstone Isaac Sim scene + lift bridge.

Runs the same warehouse stage and the existing `isaac_lift_bridge.py` logic
WITHOUT the GUI viewport. The viewport RTX render is the measured bottleneck
("Stop에서도 12 FPS = 렌더가 병목"), so headless should raise the real-time
factor (RTF). RTX *sensors* (the RTX lidar that AMCL needs) still render to
off-screen targets in headless mode, so /scan should keep flowing.

This is NOT a ROS node — it embeds Isaac Sim. Run it with Isaac Sim's python:

    source /home/nsl/Capstone-version4_complete/use_v4_env.sh   # for ROS env
    ~/isaacsim/python.sh \
        /home/nsl/Capstone-version4_complete/amr_navigation/scripts/run_headless_sim.py

Then launch Nav2 (terminal 2) and the planner (terminal 3) exactly as usual.

It prints RTF every few seconds:  RTF = sim_time_elapsed / wall_time_elapsed.
Compare that number against the RTF shown in the Isaac Sim GUI to answer
"is headless faster?". RTF > 1.0 means faster than real time.

Flags:
    --gui          run with the window (for an apples-to-apples RTF baseline)
    --stage PATH   override the stage USD path
"""

import argparse
import os
import sys
import time

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_DEFAULT_STAGE = os.path.join(_REPO_ROOT, "environment", "usd", "Capston_Map01_RE.usd")
_BRIDGE_DIR = os.path.join(_REPO_ROOT, "amr_navigation")


def _parse_args():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gui", action="store_true",
                        help="run WITH the window (baseline RTF comparison)")
    parser.add_argument("--stage", default=_DEFAULT_STAGE, help="stage USD path")
    parser.add_argument("--rtf-interval", type=float, default=5.0,
                        help="seconds between RTF log lines (default 5)")
    return parser.parse_args()


def main():
    args = _parse_args()

    if not os.path.isfile(args.stage):
        print(f"[headless] ERROR: stage not found: {args.stage}")
        sys.exit(1)

    # SimulationApp MUST be created before importing any omni.* / pxr module.
    from isaacsim import SimulationApp
    simulation_app = SimulationApp({"headless": not args.gui})
    print(f"[headless] SimulationApp up (headless={not args.gui}).")

    # --- enable the ROS 2 bridge extension (name differs across versions) ---
    try:
        from isaacsim.core.utils.extensions import enable_extension
    except Exception:
        from omni.isaac.core.utils.extensions import enable_extension
    for ext in ("isaacsim.ros2.bridge", "omni.isaac.ros2_bridge"):
        try:
            enable_extension(ext)
            print(f"[headless] enabled extension: {ext}")
            break
        except Exception as exc:
            print(f"[headless] could not enable {ext}: {exc}")
    simulation_app.update()

    # --- open the warehouse stage ---
    import omni.usd
    print(f"[headless] opening stage: {args.stage}")
    omni.usd.get_context().open_stage(args.stage)
    # let the stage + render graph finish loading before the bridge binds to it
    for _ in range(120):
        simulation_app.update()
    print("[headless] stage loaded.")

    # --- start the existing lift bridge (module-level start_lift_bridge runs on import) ---
    if _BRIDGE_DIR not in sys.path:
        sys.path.insert(0, _BRIDGE_DIR)
    import isaac_lift_bridge  # noqa: F401  (import triggers start_lift_bridge())
    print("[headless] isaac_lift_bridge started.")

    # --- play the timeline ---
    import omni.timeline
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    simulation_app.update()
    print("[headless] timeline playing. Launch Nav2 + planner in other terminals now.")

    # --- spin, logging RTF (sim seconds advanced per wall second) ---
    wall_anchor = time.time()
    sim_anchor = timeline.get_current_time()
    last_log = wall_anchor
    try:
        while simulation_app.is_running():
            simulation_app.update()
            now = time.time()
            if now - last_log >= args.rtf_interval:
                sim_now = timeline.get_current_time()
                d_wall = now - wall_anchor
                d_sim = sim_now - sim_anchor
                rtf = (d_sim / d_wall) if d_wall > 1e-6 else 0.0
                print(f"[headless] RTF={rtf:.2f}  (sim +{d_sim:.1f}s / wall +{d_wall:.1f}s)")
                wall_anchor, sim_anchor, last_log = now, sim_now, now
    except KeyboardInterrupt:
        print("[headless] interrupted.")
    finally:
        timeline.stop()
        simulation_app.close()


if __name__ == "__main__":
    main()
