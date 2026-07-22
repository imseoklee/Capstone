# Isaac Sim startup script (run via `kit ... --exec tools/open_stage.py`).
# Opens the Capstone RE stage a few frames after the app has started, so the
# open "sticks" instead of being overwritten by Kit's default empty stage.
# The stage path comes from $CAPSTONE_STAGE (exported by run_isaac.sh).
import os
import asyncio

import omni.usd
import omni.kit.app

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


async def _open_stage_when_ready() -> None:
    app = omni.kit.app.get_app()
    # Let Kit finish its own startup (it creates an empty stage during boot).
    for _ in range(120):
        await app.next_update_async()

    if not os.path.isfile(_STAGE):
        _log(f"[open_stage] ERROR: stage not found: {_STAGE}")
        return

    _log(f"[open_stage] opening stage: {_STAGE}")
    ok, err = await omni.usd.get_context().open_stage_async(_STAGE)
    _log(f"[open_stage] open_stage_async -> ok={ok} err={err}")


asyncio.ensure_future(_open_stage_when_ready())
