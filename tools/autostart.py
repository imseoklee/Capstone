# Isaac Sim full-autostart script (run via `kit ... --exec tools/autostart.py`).
#
# Reproduces the manual step 3 sequence, no GUI clicks:
#   open RE stage  ->  Play  ->  run isaac_lift_bridge.py  ->  Stop  ->  Play
#
# Why this exact order (matches the README "Play/Stop/Play dance"):
#   - The lift bridge calls dynamic_control.get_articulation(), which only
#     returns a valid handle while the timeline is PLAYING -> Play before it.
#   - The bridge enables GPU dynamics, which only takes effect on the *next*
#     Play -> Stop then Play again after the bridge has run.
#
# Paths come from env (exported by run_isaac.sh):
#   CAPSTONE_STAGE        the .usd stage to open
#   CAPSTONE_LIFT_BRIDGE  the isaac_lift_bridge.py to execute
#
# Frame-count waits below are deliberately generous; bump them with the env
# vars if your machine streams the warehouse assets slowly.
import os
import asyncio

import omni.usd
import omni.kit.app
import omni.timeline

try:
    import carb
except ImportError:  # pragma: no cover - Isaac Sim only
    carb = None


def _log(msg: str) -> None:
    if carb is not None:
        carb.log_warn(msg)
    else:
        print(msg)


_STAGE = os.path.expanduser(
    os.environ.get(
        "CAPSTONE_STAGE",
        "~/Capstone-Capstone_version4_2/environment/usd/Capston_Map01_RE.usd",
    )
)
_BRIDGE = os.path.expanduser(
    os.environ.get(
        "CAPSTONE_LIFT_BRIDGE",
        "~/Capstone-Capstone_version4_2/amr_navigation/isaac_lift_bridge.py",
    )
)

# Frame budgets (override via env if assets stream slowly).
_BOOT_FRAMES = int(os.environ.get("CAPSTONE_BOOT_FRAMES", "120"))
_STAGE_FRAMES = int(os.environ.get("CAPSTONE_STAGE_FRAMES", "180"))
_PLAY_FRAMES = int(os.environ.get("CAPSTONE_PLAY_FRAMES", "120"))
_STOP_FRAMES = int(os.environ.get("CAPSTONE_STOP_FRAMES", "60"))


async def _wait(app, frames: int) -> None:
    for _ in range(frames):
        await app.next_update_async()


# Stop->Play "dance" only enables GPU dynamics (a perf tweak). It is NOT needed
# for the sim to run, and doing it programmatically here proved unreliable
# (Play #2 sometimes never fired -> Isaac stuck Stopped -> no /clock -> Nav2 and
# the planner wait forever). So DEFAULT to a single Play, which is proven to bind
# the lift joints and publish /clock. Set CAPSTONE_STOP_PLAY=1 to opt back into
# the full Play/Stop/Play if you specifically want GPU dynamics this session.
_DO_STOP_PLAY = os.environ.get("CAPSTONE_STOP_PLAY", "0") == "1"


async def _autostart() -> None:
    import traceback

    try:
        app = omni.kit.app.get_app()

        # 0) let Kit finish its own boot (it makes an empty stage during startup)
        await _wait(app, _BOOT_FRAMES)

        # 1) open the RE stage
        if not os.path.isfile(_STAGE):
            _log(f"[autostart] ERROR: stage not found: {_STAGE}")
            return
        _log(f"[autostart] opening stage: {_STAGE}")
        ok, err = await omni.usd.get_context().open_stage_async(_STAGE)
        _log(f"[autostart] open_stage_async ok={ok} err={err}")
        await _wait(app, _STAGE_FRAMES)  # let assets/physics finish loading

        tl = omni.timeline.get_timeline_interface()

        # 2) Play — physics starts, articulations become resolvable
        _log("[autostart] Play")
        tl.play()
        await _wait(app, _PLAY_FRAMES)

        # 3) run the lift bridge exactly as the Script Editor would
        if not os.path.isfile(_BRIDGE):
            _log(f"[autostart] ERROR: lift bridge not found: {_BRIDGE}")
            return
        _log(f"[autostart] executing lift bridge: {_BRIDGE}")
        with open(_BRIDGE, "r", encoding="utf-8") as fh:
            code = fh.read()
        ns = {"__name__": "__lift_bridge__", "__file__": _BRIDGE}
        exec(compile(code, _BRIDGE, "exec"), ns)  # noqa: S102 - intentional
        _log("[autostart] lift bridge executed")

        if _DO_STOP_PLAY:
            # Optional GPU-dynamics dance. Note: this re-runs the bridge after the
            # second Play so it re-binds articulations on the fresh physics scene.
            await _wait(app, _STOP_FRAMES)
            _log("[autostart] Stop")
            tl.stop()
            await _wait(app, _STOP_FRAMES)
            _log("[autostart] Play #2")
            tl.play()
            await _wait(app, _PLAY_FRAMES)
            _log("[autostart] re-executing lift bridge after Play #2")
            exec(compile(code, _BRIDGE, "exec"), ns)  # noqa: S102 - intentional

        # 4) confirm we ended up actually playing
        playing = False
        try:
            playing = bool(tl.is_playing())
        except Exception:  # noqa: BLE001
            pass
        _log(f"[autostart] done. is_playing={playing} -> /clock should publish")
        if not playing:
            _log("[autostart] WARN: timeline not playing; forcing Play")
            tl.play()
    except Exception:  # noqa: BLE001
        _log("[autostart] FATAL:\n" + traceback.format_exc())


asyncio.ensure_future(_autostart())
