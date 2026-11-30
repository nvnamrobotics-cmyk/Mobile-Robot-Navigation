"""Generate the GUI map using the firmware's actual host-compatible C planner."""
import json
import os
from pathlib import Path
import subprocess
import tempfile

PC = Path(__file__).resolve().parent
ROOT = PC.parent
SOURCES = ["path_planner", "route_planner", "competition_arena",
           "v53a_map_profile", "v53c_fixed_course", "v53c1_route_executor"]


def export():
    with tempfile.TemporaryDirectory() as folder:
        exe = Path(folder) / ("map_export.exe" if os.name == "nt" else "map_export")
        subprocess.run([os.environ.get("CC", "gcc"), "-std=gnu11", "-O2", "-I", str(ROOT / "Inc"),
                        *(str(ROOT / "Src" / (s + ".c")) for s in SOURCES),
                        str(PC / "export_map.c"), "-lm", "-o", str(exe)], check=True)
        result = json.loads(subprocess.check_output([str(exe)], text=True))
    assert len(result["fixed"]) == 17
    assert len(result["grid"]) == result["grid_h"]
    assert len(result["waypoints"]) == len(result["legs"]) + 1
    (PC / "map.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"Exported {len(result['waypoints'])} waypoints, {len(result['fixed'])} obstacles")


if __name__ == "__main__":
    export()
