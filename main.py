import importlib.util
import os
import sys

import omni
from pxr import Usd, UsdGeom

# Runs inside the Isaac Sim Script Editor (no ROS); resolve via $CAPSTONE_ROOT.
CAPSTONE_ROOT = os.path.expanduser(
    os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
)
CAPSTONE_LOGIC_PATH = os.path.join(
    CAPSTONE_ROOT, "amr_navigation", "amr_navigation", "capstone_logic.py"
)

spec = importlib.util.spec_from_file_location("capstone_logic", CAPSTONE_LOGIC_PATH)
if spec is None or spec.loader is None:
    raise RuntimeError(f"Unable to load capstone logic from {CAPSTONE_LOGIC_PATH}")

capstone_logic = importlib.util.module_from_spec(spec)
sys.modules["capstone_logic"] = capstone_logic
spec.loader.exec_module(capstone_logic)

from capstone_logic import (  # type: ignore  # noqa: E402
    PRIM_STRUCTURE_FILE,
    ROBOT_PRIM_PATHS,
    ROBOT_STRUCTURE_FILE,
    Pose3D,
    PalletSpec,
    RobotSpec,
    blocker_name_from_target,
    select_closest_robot,
)


TARGET_PALLET = "PalletBin_A_02"
TOP_LEVEL_PREFIX = "/Root/"
TOP_LEVEL_DEPTH = 2
PALLET_KEYWORD = "PalletBin"
# PackingStation 도 같은 파일에 기록한다. 플래너의 _compute_packing_station_pose 가
# 이 파일에서 좌표를 찾고, 없으면 pallet_rules.yaml 의 하드코딩 값으로 fallback 한다
# (둘이 어긋나면 조용히 엉뚱한 곳으로 배달하게 된다).
# 접두어로 매칭하므로 PackingStation / PackingStation_01 / _02 가 모두 잡힌다.
STATION_KEYWORD = "PackingStation"


def load_stage_top_level_prims(
    stage: Usd.Stage, keyword: str
) -> dict[str, PalletSpec]:
    """`/Root/<keyword>*` 최상위 prim 들의 월드 좌표를 읽는다."""
    prims: dict[str, PalletSpec] = {}
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if keyword not in path:
            continue
        if not path.startswith(TOP_LEVEL_PREFIX):
            continue
        if path.count("/") != TOP_LEVEL_DEPTH:
            continue

        transform = cache.GetLocalToWorldTransform(prim)
        translation = transform.ExtractTranslation()
        name = prim.GetName()
        prims[name] = PalletSpec(
            name=name,
            prim_path=path,
            pose=Pose3D(
                float(translation[0]),
                float(translation[1]),
                float(translation[2]),
            ),
        )
    return prims


def load_stage_top_level_pallets(stage: Usd.Stage) -> dict[str, PalletSpec]:
    return load_stage_top_level_prims(stage, PALLET_KEYWORD)


def load_stage_robot_specs(stage: Usd.Stage) -> dict[str, RobotSpec]:
    robots: dict[str, RobotSpec] = {}
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for prim_path in ROBOT_PRIM_PATHS:
        prim = stage.GetPrimAtPath(prim_path)
        if not prim.IsValid():
            print(f"[ROBOT] Missing prim: {prim_path}")
            continue
        transform = cache.GetLocalToWorldTransform(prim)
        translation = transform.ExtractTranslation()
        name = prim.GetName()
        robots[name] = RobotSpec(
            name=name,
            prim_path=prim_path,
            pose=Pose3D(
                float(translation[0]),
                float(translation[1]),
                float(translation[2]),
            ),
        )
        print(
            "[ROBOT] %s position=(%.6f, %.6f, %.6f)"
            % (
                prim_path,
                robots[name].pose.x,
                robots[name].pose.y,
                robots[name].pose.z,
            )
        )
    return robots


def save_prim_structure(prims: dict[str, PalletSpec], output_path: str) -> None:
    lines = []
    for spec in sorted(prims.values(), key=lambda item: item.name):
        lines.append(
            "%s | position=(%.6f, %.6f, %.6f)"
            % (
                spec.prim_path,
                spec.pose.x,
                spec.pose.y,
                spec.pose.z,
            )
        )
    with open(output_path, "w", encoding="utf-8") as output_file:
        output_file.write("\n".join(lines) + ("\n" if lines else ""))
    print(f"[SAVE] Wrote prim structure ({len(lines)} prim(s)) to {output_path}")


def save_robot_specs(robots: dict[str, RobotSpec], output_path: str) -> None:
    lines = []
    for robot in sorted(robots.values(), key=lambda item: item.name):
        lines.append(
            "%s | position=(%.6f, %.6f, %.6f)"
            % (
                robot.prim_path,
                robot.pose.x,
                robot.pose.y,
                robot.pose.z,
            )
        )
    with open(output_path, "w", encoding="utf-8") as output_file:
        output_file.write("\n".join(lines) + ("\n" if lines else ""))
    print(f"[SAVE] Wrote robot structure to {output_path}")


def plan_target_blocker_assignment(
    pallets: dict[str, PalletSpec], robots: dict[str, RobotSpec], target_pallet: str
) -> None:
    target = pallets.get(target_pallet)
    if target is None:
        print(f"[PLAN] Target pallet {target_pallet} not found")
        return

    blocker_name = blocker_name_from_target(target_pallet)
    if blocker_name is None:
        print(f"[PLAN] Target pallet {target_pallet} does not follow the *_02 rule")
        return

    blocker = pallets.get(blocker_name)
    if blocker is None:
        print(f"[PLAN] Blocker pallet {blocker_name} not found")
        return

    if not robots:
        print("[PLAN] No AMR prims were found in the stage")
        return

    assigned_robot, distance = select_closest_robot(robots, blocker.pose)
    print(f"[PLAN] target={target.name} target_prim={target.prim_path}")
    print(f"[PLAN] blocker={blocker.name} blocker_prim={blocker.prim_path}")
    print(
        "[PLAN] blocker_position=(%.3f, %.3f, %.3f)"
        % (blocker.pose.x, blocker.pose.y, blocker.pose.z)
    )
    print(
        "[PLAN] assigned_robot=%s distance=%.3f"
        % (assigned_robot.prim_path, distance)
    )


def main() -> None:
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No stage is currently open in Isaac Sim.")

    pallets = load_stage_top_level_pallets(stage)
    stations = load_stage_top_level_prims(stage, STATION_KEYWORD)
    robots = load_stage_robot_specs(stage)
    if stations:
        for station in sorted(stations.values(), key=lambda item: item.name):
            print(
                "[STATION] %s position=(%.6f, %.6f, %.6f)"
                % (station.prim_path, station.pose.x, station.pose.y, station.pose.z)
            )
    else:
        print(
            "[STATION][WARN] No /Root/%s* prim found — the planner will fall back to "
            "packing_station_x/y in pallet_rules.yaml." % STATION_KEYWORD
        )
    save_prim_structure({**pallets, **stations}, PRIM_STRUCTURE_FILE)
    save_robot_specs(robots, ROBOT_STRUCTURE_FILE)
    plan_target_blocker_assignment(pallets, robots, TARGET_PALLET)
    print("[DONE] Capstone main completed.")


main()
