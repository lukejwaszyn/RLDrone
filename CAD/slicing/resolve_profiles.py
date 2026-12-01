# Builds fully resolved Bambu Studio presets (P2S 0.4 nozzle, 0.24 mm, Generic PLA) for CLI slicing.
# The P2S machine preset pulls its start/end G-code in through an "include" list; it must be merged,
# or the CLI falls back to a generic start sequence.
# Resolve a Bambu Studio system preset by walking its "inherits" chain, then apply overrides.
import json, os, sys, glob
R = "/Applications/BambuStudio.app/Contents/Resources/profiles/BBL"
index = {}
for kind in ("machine", "process", "filament"):
    for p in glob.glob(f"{R}/{kind}/**/*.json", recursive=True):
        try: d = json.load(open(p))
        except Exception: continue
        if "name" in d: index[(kind, d["name"])] = d
def resolve(kind, name):
    d = index[(kind, name)]
    base = resolve(kind, d["inherits"]) if d.get("inherits") else {}
    out = dict(base)
    inc = d.get("include", [])
    if isinstance(inc, str): inc = [inc]
    for t in inc:                      # template presets (start/end gcode etc.)
        tpl = resolve(kind, t)
        out.update({k: v for k, v in tpl.items() if k not in ("name", "instantiation", "type", "from", "setting_id")})
    out.update(d); out.pop("inherits", None); out.pop("include", None)
    return out
def write(kind, name, overrides, fname):
    d = resolve(kind, name); d.update(overrides)
    d["from"] = "system" if not overrides else "User"
    json.dump(d, open(fname, "w"), indent=1)
    return d
m = write("machine", "Bambu Lab P2S 0.4 nozzle", {}, "machine.json")
p = write("process", "0.24mm Standard @BBL P2S", {
        "name": "RLDrone 0.24 PLA+ 5 walls", "inherits": "",
        "wall_loops": "5", "sparse_infill_density": "15%", "sparse_infill_pattern": "grid",
        "top_shell_layers": "4", "bottom_shell_layers": "3", "brim_type": "no_brim",
        "enable_support": "0", "enable_wrapping_detection": "0", "curr_bed_type": "Textured PEI Plate"}, "process.json")
f = write("filament", "Generic PLA @BBL P2S", {}, "filament.json")
for k in ("printable_area", "bed_exclude_area", "printable_height", "nozzle_diameter"):
    print("machine", k, m.get(k))
for k in ("layer_height", "wall_loops", "sparse_infill_density", "sparse_infill_pattern", "top_shell_layers", "bottom_shell_layers", "brim_type", "enable_support"):
    print("process", k, p.get(k))
for k in ("nozzle_temperature", "nozzle_temperature_initial_layer", "hot_plate_temp", "textured_plate_temp", "filament_max_volumetric_speed", "filament_density"):
    print("filament", k, f.get(k))
