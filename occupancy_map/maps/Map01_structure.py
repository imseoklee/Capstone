import os

import omni
from pxr import Usd, UsdGeom


# Runs inside the Isaac Sim Script Editor (no ROS); resolve via $CAPSTONE_ROOT.
CAPSTONE_ROOT = os.path.expanduser(
    os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
)
OUTPUT_PATH = os.path.join(
    CAPSTONE_ROOT, "occupancy_map", "maps", "Map01_prim_structure.txt"
)
# PalletBin 과 PackingStation 을 같은 파일에 기록한다. 예전에는
# EXTRA_TOP_LEVEL_PRIMS = ("/Root/PackingStation") 로 적혀 있었는데, 쉼표가 없어 튜플이
# 아니라 **문자열**이었다. 그래서 `path not in EXTRA_TOP_LEVEL_PRIMS` 가 부분문자열 검사가
# 되어 /Root/PackingStation_01 이 영영 매칭되지 않았고, PackingStation 줄이 빠진 채
# 파일이 생성됐다. 키워드 접두 매칭으로 바꿔 _01/_02 도 모두 잡는다.
KEYWORDS = ("PalletBin", "PackingStation")
TOP_LEVEL_PREFIX = "/Root/"
TOP_LEVEL_DEPTH = 2


stage = omni.usd.get_context().get_stage()
cache = UsdGeom.XformCache(Usd.TimeCode.Default())

written = 0
with open(OUTPUT_PATH, "w", encoding="utf-8") as output_file:
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not any(keyword in path for keyword in KEYWORDS):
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
        written += 1

print(f"Saved {written} prim(s) matching {KEYWORDS} to: {OUTPUT_PATH}")
