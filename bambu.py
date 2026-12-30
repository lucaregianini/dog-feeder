"""Build a Bambu Studio project (A2L, 0.4 nozzle, grey PETG Basic, lightweight
settings) with every part on one plate, using the Bambu Studio CLI.

  python bambu.py            -> out/feeder_A2L_PETG.3mf        (project, unsliced)
                                out/feeder_A2L_PETG.gcode.3mf  (sliced, for weight/time check)
"""
import glob
import json
import os
import shutil
import subprocess
import sys

APP = "/Applications/BambuStudio.app/Contents/MacOS/BambuStudio"
PROF = "/Applications/BambuStudio.app/Contents/Resources/profiles/BBL"
MACHINE = "Bambu Lab A2L 0.4 nozzle"
PROCESS = "0.24mm Standard @BBL A2L"   # v2b: faster (deadline)
FILAMENT = "Generic PETG HF @BBL A2L"   # base for Azurefilm PETG HS (high-speed PETG)
GREY = "#8E9089"

# lightweight: print time doesn't matter, grams do
PROCESS_OVERRIDES = {
    "wall_loops": "3",
    "sparse_infill_density": "10%",
    "sparse_infill_pattern": "gyroid",
    "top_shell_layers": "4",
    "bottom_shell_layers": "3",
    "enable_support": "0",
    "brim_type": "outer_only",
    "brim_width": "3",
    "seam_position": "aligned",
    "curr_bed_type": "Textured PEI Plate",
}
PARTS = ["funnel_body", "gate_arm"]   # v2: reuse the v1 stop pin + shims

_index = {}
for f in glob.glob(f"{PROF}/**/*.json", recursive=True):
    try:
        d = json.load(open(f))
    except Exception:
        continue
    if isinstance(d, dict) and "name" in d:
        _index.setdefault(d["name"], f)


def resolve(name):
    """Flatten a system preset: parent chain (inherits) + template files
    (include, e.g. the A2L start/end G-code), then the preset's own keys."""
    own = json.load(open(_index[name]))
    d = resolve(own["inherits"]) if own.get("inherits") else {}
    for inc in own.get("include", []):
        t = resolve(inc)
        for k in ("name", "instantiation", "type", "from", "setting_id", "inherits", "include"):
            t.pop(k, None)
        d.update(t)
    d.update(own)
    d.pop("include", None)
    return d


def flat(name, kind, overrides=None, rename=None):
    d = resolve(name)
    d.pop("inherits", None)
    d["from"] = "system" if not overrides else "User"
    d["type"] = kind
    if overrides:
        d.update(overrides)
    if rename:
        d["name"] = rename
    return d


def main(parts=None, process=None, extra_overrides=None, out_base="feeder_A2L_PETG"):
    global PARTS, PROCESS
    if parts:
        PARTS = parts
    if process:
        PROCESS = process
    overrides = dict(PROCESS_OVERRIDES, **(extra_overrides or {}))
    work = "out/_bambu"
    shutil.rmtree(work, ignore_errors=True)
    os.makedirs(work)
    m = flat(MACHINE, "machine")
    p = flat(PROCESS, "process", overrides, PROCESS + " - feeder light")
    # Azurefilm PETG HS grey: label says nozzle 220-240 C, bed 80 C
    f = flat(FILAMENT, "filament", {
        "filament_colour": [GREY], "filament_vendor": ["Azurefilm"],
        "nozzle_temperature": ["235"], "nozzle_temperature_initial_layer": ["240"],
        "nozzle_temperature_range_low": ["220"], "nozzle_temperature_range_high": ["240"],
        "textured_plate_temp": ["80"], "textured_plate_temp_initial_layer": ["80"],
        "hot_plate_temp": ["80"], "hot_plate_temp_initial_layer": ["80"],
        "filament_max_volumetric_speed": ["16"],
        "slow_down_layer_time": ["12"],  # generic HF default 25 s made it ~5 h
    }, "Azurefilm PETG HS Grey @BBL A2L")
    for obj, fn in ((m, "machine.json"), (p, "process.json"), (f, "filament.json")):
        json.dump(obj, open(f"{work}/{fn}", "w"), indent=1)
    stls = [f"out/{n}.stl" for n in PARTS]
    common = [APP, "--load-settings", f"{os.path.abspath(work)}/machine.json;{os.path.abspath(work)}/process.json",
              "--load-filaments", f"{os.path.abspath(work)}/filament.json", "--arrange", "1",
              "--orient", "0", "--outputdir", os.path.abspath("out")]
    runs = [(f"{out_base}.3mf", []), (f"{out_base}.gcode.3mf", ["--slice", "0"])]
    for out, extra in runs:
        cmd = common + extra + ["--export-3mf", out] + [os.path.abspath(s) for s in stls]
        r = subprocess.run(cmd, capture_output=True, text=True)
        tail = "\n".join((r.stdout + r.stderr).splitlines()[-8:])
        print(f"{out}: exit {r.returncode}\n{tail}\n")
        if r.returncode != 0:
            sys.exit(r.returncode)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "gate":
        # gate only, fine settings for an accurate servo socket
        main(parts=["gate_arm"], process="0.12mm High Quality @BBL A2L",
             extra_overrides={"wall_loops": "4", "sparse_infill_density": "15%",
                              "brim_type": "no_brim", "seam_position": "aligned"},
             out_base="gate_v3_A2L_PETG")
    else:
        main()
