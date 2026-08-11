import os

import omni
from pxr import Usd, UsdGeom


# Runs inside the Isaac Sim Script Editor (no ROS); resolve via $CAPSTONE_ROOT.
_CAPSTONE_ROOT = os.path.expanduser(
    os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capston_Workspace_One_AMR")
)
OUTPUT_PATH = os.path.join(
    _CAPSTONE_ROOT, "occupancy_map", "maps", "Map01_prim_structure.txt"
)
KEYWORD = "PalletBin"
# 접두어로 매칭한다 — PackingStation_01/_02 처럼 접미사가 붙은 배달지를 모두 담아야
# 한다. 예전에는 콤마가 빠져 튜플이 아니라 문자열이었고, `path not in "<str>"` 이
# 부분문자열 검사가 되어 "/Root/PackingStation_01" 이 통째로 스킵됐다. 그러면
# prim_structure.txt 에서 배달지 줄이 사라져 플래너가 단일 좌표 fallback 으로
# 떨어지고, 두 로봇이 같은 스테이션으로 몰린다.
EXTRA_TOP_LEVEL_PREFIXES = ("/Root/PackingStation",)
TOP_LEVEL_PREFIX = "/Root/"
TOP_LEVEL_DEPTH = 2


stage = omni.usd.get_context().get_stage()
cache = UsdGeom.XformCache(Usd.TimeCode.Default())

with open(OUTPUT_PATH, "w", encoding="utf-8") as output_file:
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if KEYWORD not in path and not any(
            path.startswith(prefix) for prefix in EXTRA_TOP_LEVEL_PREFIXES
        ):
            continue
        if not path.startswith(TOP_LEVEL_PREFIX):
            continue
        if path.count("/") != TOP_LEVEL_DEPTH:
            continue

        transform = cache.GetLocalToWorldTransform(prim)
        translation = transform.ExtractTranslation()
        x = float(translation[0])
        y = float(translation[1])
        z = float(translation[2])
        output_file.write(f"{path} | position=({x:.6f}, {y:.6f}, {z:.6f})\n")

print(f"Saved {KEYWORD} prim paths and extra top-level prims to: {OUTPUT_PATH}")
