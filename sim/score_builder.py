"""sim/score_builder.py — gate per docs/builder-cpu-acceptance-criteria.md.
[PASS]/[FAIL] report, exit 0 iff all 5 criteria pass. Anti-gaming self-tests
run FIRST and abort with SCORER ERROR.

Hermetic: generates a tiny SYNTHETIC corpus (original procedural meshes) in a
temp dir and scores against that — no local third-party corpus is read, and
nothing under the player's real runtime/ is touched.

Usage:
    python sim/score_builder.py
"""
import sys
import os
import json
import math
import time
import shutil
import tempfile
import subprocess
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))


def _load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(SIM_DIR, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


builder = _load("builder")
combo = _load("combo")
match_mod = _load("match")


# --------------------------------------------------------------------------
# Synthetic corpus — original procedural parts in the standard pool layout
# --------------------------------------------------------------------------
def _disk(r_out, r_in, z_lo, z_hi, lobes=0, lobe_amp=0.0, dx=0.0):
    """Original procedural annulus (same construction as the shipped STANDARD
    ratchet generator, parameterized)."""
    import numpy as np
    import trimesh
    n = 96
    theta = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    ro = r_out * (1.0 + lobe_amp * np.cos(lobes * theta)) if lobes else np.full(n, r_out)
    ri = np.full(n, r_in)

    def ring(radii, z):
        return np.column_stack([radii * np.cos(theta) + dx,
                                radii * np.sin(theta), np.full(n, z)])

    verts = np.concatenate([ring(ro, z_lo), ring(ro, z_hi),
                            ring(ri, z_lo), ring(ri, z_hi)])
    OB, OT, IB, IT = 0, n, 2 * n, 3 * n
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [[OB + i, OB + j, OT + j], [OB + i, OT + j, OT + i]]
        faces += [[IB + i, IT + j, IB + j], [IB + i, IT + i, IT + j]]
        faces += [[OT + i, OT + j, IT + j], [OT + i, IT + j, IT + i]]
        faces += [[OB + i, IB + j, OB + j], [OB + i, IB + i, IB + j]]
    mesh = trimesh.Trimesh(vertices=verts, faces=np.array(faces), process=True)
    assert mesh.is_watertight
    return mesh


def _bit(tip_kind):
    """Original driver: tip near z=0, flange, shaft running up to z=30."""
    import numpy as np
    import trimesh
    if tip_kind == "point":
        tip = trimesh.creation.cone(radius=4.0, height=6.0, sections=48)
        tip.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0]))
        tip.apply_translation([0, 0, 6.0])  # cone apex down at z=0
    else:  # flat
        tip = trimesh.creation.cylinder(radius=4.5, height=6.0, sections=48)
        tip.apply_translation([0, 0, 3.0])
    flange = trimesh.creation.cylinder(radius=9.0, height=4.0, sections=48)
    flange.apply_translation([0, 0, 8.0])
    shaft = trimesh.creation.cylinder(radius=3.0, height=20.0, sections=48)
    shaft.apply_translation([0, 0, 20.0])
    return trimesh.util.concatenate([tip, flange, shaft])


def make_synthetic_corpus(root):
    """Pool layout: Blade/<design>/*.stl, Ratchet/*.stl, Bit/*.stl.
    Blade designs (original names): 'Alpha Disc', 'Zeta Ring' (compatible,
    shared origin) and 'Rogue Offset' (deliberately 120mm off-origin — the
    print-layout-export failure the validator must catch)."""
    blades = {
        # deliberately non-alphabetical insertion order (sorting must be real)
        "Zeta Ring": _disk(23.0, 5.0, 3.0, 10.0, lobes=8, lobe_amp=0.05),
        "Alpha Disc": _disk(26.0, 5.0, 3.0, 11.0, lobes=4, lobe_amp=0.03),
        "Rogue Offset": _disk(24.0, 5.0, 3.0, 10.0, dx=120.0),
    }
    for name, mesh in blades.items():
        d = os.path.join(root, "Blade", name)
        os.makedirs(d)
        mesh.export(os.path.join(d, "main_metal.stl" if name == "Zeta Ring"
                                 else "main.stl"))
    os.makedirs(os.path.join(root, "Ratchet"))
    _disk(12.0, 4.5, -4.0, 4.0, lobes=6, lobe_amp=0.08).export(
        os.path.join(root, "Ratchet", "hexring.stl"))
    os.makedirs(os.path.join(root, "Bit"))
    _bit("point").export(os.path.join(root, "Bit", "point_spike.stl"))
    _bit("flat").export(os.path.join(root, "Bit", "flat_glider.stl"))


# --------------------------------------------------------------------------
# Detectors (self-tested below)
# --------------------------------------------------------------------------
def _is_alpha_sorted(names):
    folded = [n.casefold() for n in names]
    return folded == sorted(folded)


def _thumbs_ok(entries):
    return all(e.get("thumb") and os.path.isfile(e["thumb"])
               and os.path.getsize(e["thumb"]) > 1024 for e in entries)


def _launch_in_ranges(launch):
    r = builder.CPU_LAUNCH_RANGES
    ang = float(launch["angle_deg"])
    if not (r["angle_deg"][0] <= ang <= r["angle_deg"][1]):
        return False
    if not (r["power_mm_s"][0] <= float(launch["power_mm_s"]) <= r["power_mm_s"][1]):
        return False
    if not (r["spin_rpm"][0] <= float(launch["spin_rpm"]) <= r["spin_rpm"][1]):
        return False
    # aim must be inward +/- the documented offset window
    inward = ang + 180.0
    off = (float(launch["aim_deg"]) - inward + 180.0) % 360.0 - 180.0
    lo, hi = r["aim_off_deg"]
    return lo - 0.01 <= off <= hi + 0.01


def self_tests():
    if _is_alpha_sorted(["beta", "alpha"]):
        print("SCORER ERROR: sortedness detector passed an unsorted list", file=sys.stderr)
        sys.exit(2)
    if not _is_alpha_sorted(["Alpha", "beta"]):
        print("SCORER ERROR: sortedness detector rejects a sorted list", file=sys.stderr)
        sys.exit(2)
    bad = {"angle_deg": 0.0, "aim_deg": 90.0,  # 90 deg off inward > 60 window
           "power_mm_s": 150.0, "spin_rpm": 3000.0}
    if _launch_in_ranges(bad):
        print("SCORER ERROR: launch-range detector passed an out-of-window aim", file=sys.stderr)
        sys.exit(2)
    if _thumbs_ok([{"thumb": "/nonexistent/thumb.png"}]):
        print("SCORER ERROR: thumbnail detector passed a missing PNG", file=sys.stderr)
        sys.exit(2)
    # align_pool_stack must engage on a mis-framed stack and no-op on a compact one
    st = tempfile.mkdtemp(prefix="score_builder_st_")
    try:
        mis = os.path.join(st, "mis")
        os.makedirs(mis)
        _disk(20.0, 5.0, 1503.0, 1510.0).export(os.path.join(mis, "main.stl"))
        _bit("flat").export(os.path.join(mis, "bit_flat.stl"))
        if not combo.align_pool_stack(mis):
            print("SCORER ERROR: pool-align detector missed a 1500mm frame gap", file=sys.stderr)
            sys.exit(2)
        compact = os.path.join(st, "compact")
        os.makedirs(compact)
        _disk(20.0, 5.0, 3.0, 10.0).export(os.path.join(compact, "main.stl"))
        _bit("flat").export(os.path.join(compact, "bit_flat.stl"))
        if combo.align_pool_stack(compact):
            print("SCORER ERROR: pool-align detector fired on a shared-origin combo", file=sys.stderr)
            sys.exit(2)
    finally:
        shutil.rmtree(st, ignore_errors=True)


# --------------------------------------------------------------------------
# Criteria
# --------------------------------------------------------------------------
def crit1_catalog(work, corpus):
    cat = builder.build_catalog(
        corpus,
        out_path=os.path.join(work, "builder_catalog.json"),
        thumbs_dir=os.path.join(work, "thumbs"),
        scan_cache=os.path.join(work, "part_catalog.json"))
    layers_present = all(cat.get(k) for k in ("blades", "ratchets", "bits"))
    sorted_ok = all(_is_alpha_sorted([e["name"] for e in cat[k]])
                    for k in ("blades", "ratchets", "bits"))
    thumbs = all(_thumbs_ok(cat[k]) for k in ("blades", "ratchets", "bits"))
    std = [r for r in cat["ratchets"] if r["file"] is None]
    counts = {k: len(cat[k]) for k in ("blades", "ratchets", "bits")}
    expected = counts == {"blades": 3, "ratchets": 2, "bits": 2}  # +standard
    return {"pass": layers_present and sorted_ok and thumbs and len(std) == 1
                    and expected,
            "sorted": sorted_ok, "thumbs": thumbs, "std_entries": len(std),
            "counts": counts}, cat


def _run_pipeline(request, out_dir):
    req = os.path.join(out_dir, "req.json")
    with open(req, "w") as f:
        json.dump(request, f)
    r = subprocess.run([sys.executable, os.path.join(SIM_DIR, "arc_pipeline.py"),
                        req, out_dir], capture_output=True, text=True)
    status_path = os.path.join(out_dir, "status.json")
    status = json.load(open(status_path)) if os.path.exists(status_path) else {}
    return r.returncode, status


def crit2_build_roundtrip(work, cat):
    out = os.path.join(work, "p_build")
    os.makedirs(out)
    blade = next(b for b in cat["blades"] if b["name"] == "Alpha Disc")
    bit = next(b for b in cat["bits"] if b["name"] == "flat_glider")
    rc, status = _run_pipeline({"mode": "build", "player": "P1", "name": "GateCombo",
                                "blade": blade["folder"], "ratchet": None,
                                "bit": bit["file"]}, out)
    ok = rc == 0 and status.get("ok") is True
    arts = all(os.path.isfile(os.path.join(out, f)) for f in
               ("props_P1.json", "stats_P1.json", "top_P1.glb"))
    revalidates, has_stats = False, False
    if ok and arts:
        try:
            match_mod.load_top(status["combo_dir"])
            revalidates = True
        except match_mod.LoadError:
            revalidates = False
        stats = json.load(open(os.path.join(out, "stats_P1.json")))["stats"]
        has_stats = all(k in stats for k in ("stamina", "attack", "defense", "balance"))
    return {"pass": ok and arts and revalidates and has_stats,
            "rc0": rc == 0, "artifacts": arts, "revalidates": revalidates,
            "stats": has_stats}


def crit3_impossible_fails_loud(work, cat):
    out = os.path.join(work, "p_bad")
    os.makedirs(out)
    blade = next(b for b in cat["blades"] if b["name"] == "Rogue Offset")
    bit = next(b for b in cat["bits"] if b["name"] == "point_spike")
    rc, status = _run_pipeline({"mode": "build", "player": "P1", "name": "GateBad",
                                "blade": blade["folder"], "ratchet": None,
                                "bit": bit["file"]}, out)
    loud = rc != 0 and status.get("ok") is False and bool(status.get("error"))
    no_leftover = not os.path.exists(os.path.join(out, "combos", "GateBad"))
    return {"pass": loud and no_leftover, "loud": loud, "no_leftover": no_leftover}


def crit4_cpu_pick(work, cat):
    out_root = os.path.join(work, "cpu_combos")
    a = builder.cpu_build(cat, 7, out_root)
    b = builder.cpu_build(cat, 7, out_root)
    a2 = {k: v for k, v in a.items() if k != "combo_dir"}
    b2 = {k: v for k, v in b.items() if k != "combo_dir"}
    deterministic = json.dumps(a2, sort_keys=True) == json.dumps(b2, sort_keys=True)

    picks, in_range, valid = set(), True, True
    for seed in range(8):
        s = builder.cpu_build(cat, seed, out_root)
        picks.add(json.dumps(s["parts"], sort_keys=True))
        in_range = in_range and _launch_in_ranges(s["launch"])
        try:
            match_mod.load_top(s["combo_dir"])
        except match_mod.LoadError:
            valid = False
    variety = len(picks) >= 2
    return {"pass": deterministic and variety and in_range and valid,
            "deterministic": deterministic, "distinct": len(picks),
            "in_range": in_range, "valid": valid}


def crit5_preview_budget(work):
    out = os.path.join(work, "p_prev")
    os.makedirs(out)
    props = os.path.join(work, "p_build", "props_P1.json")
    req = {"mode": "preview", "tops": {"P1": props},
           "launches": [{"player": "P1", "t": 0.0, "x": -40, "y": 15,
                         "aim_deg": -12, "power_mm_s": 140, "spin_rpm": 3000,
                         "spin_dir": 1.0}],
           "t_max": 25.0}
    best = math.inf
    for _ in range(3):
        t0 = time.monotonic()
        rc, status = _run_pipeline(req, out)
        dt = time.monotonic() - t0
        if rc == 0 and status.get("ok"):
            best = min(best, dt)
    return {"pass": best < 1.0, "best_s": round(best, 3)}


def _make_zsep_corpus(root, dz=1500.0):
    """Isolated pool whose blade is exported dz mm off in Z from the ratchet/bit
    — the print-frame mismatch a real category-pool drop has. Without
    align_pool_stack the assembly fails validation; with it, the parts collapse
    onto the shared floor and simulate. Kept separate from make_synthetic_corpus
    so crit1's catalog counts stay untouched."""
    b = os.path.join(root, "Blade", "ZBlade")
    os.makedirs(b)
    _disk(24.0, 5.0, 3.0 + dz, 11.0 + dz, lobes=6, lobe_amp=0.04).export(
        os.path.join(b, "main.stl"))
    os.makedirs(os.path.join(root, "Ratchet"))
    _disk(12.0, 4.5, -4.0, 4.0, lobes=6, lobe_amp=0.08).export(
        os.path.join(root, "Ratchet", "hexring.stl"))
    os.makedirs(os.path.join(root, "Bit"))
    _bit("flat").export(os.path.join(root, "Bit", "flat_glider.stl"))


def _dir_zspread(combo_dir):
    """Per-role min-Z spread of a built combo folder (mm)."""
    import trimesh
    zmins = {}
    for f in os.listdir(combo_dir):
        if not f.lower().endswith(".stl"):
            continue
        role = combo._role_of(f)
        z = float(trimesh.load(os.path.join(combo_dir, f), force="mesh").vertices[:, 2].min())
        zmins[role] = min(zmins.get(role, z), z)
    return max(zmins.values()) - min(zmins.values()) if zmins else 0.0


def crit6_pool_zstack(work):
    """A mis-framed pool (blade 1500mm off in Z) must now assemble: build
    succeeds, the on-disk parts collapse onto a shared floor (< POOL_ZSPREAD_MM),
    and load_top returns finite, plausible, warning-free props."""
    root = os.path.join(work, "zsep_corpus")
    _make_zsep_corpus(root)
    blade = os.path.join(root, "Blade", "ZBlade")
    bit = os.path.join(root, "Bit", "flat_glider.stl")
    ratchet = os.path.join(root, "Ratchet", "hexring.stl")
    built = spread_ok = props_ok = no_warn = False
    try:
        d = combo.build_combo(blade, bit, "ZStack", os.path.join(work, "zcombos"),
                              ratchet_src=ratchet, verbose=False)
        built = True
        spread_ok = _dir_zspread(d) <= combo.POOL_ZSPREAD_MM
        p = match_mod.load_top(d)
        finite = math.isfinite(p["total_mass_g"]) and math.isfinite(p["I_spin"])
        plausible = p["total_mass_g"] > 0 and 0.0 < p["com_height_ratio"] < 1.0
        props_ok = finite and plausible
        no_warn = not p.get("warnings")
    except Exception:
        pass
    return {"pass": built and spread_ok and props_ok and no_warn,
            "built": built, "spread_ok": spread_ok, "props_ok": props_ok,
            "no_warnings": no_warn}


def score():
    self_tests()
    work = tempfile.mkdtemp(prefix="score_builder_")
    try:
        corpus = os.path.join(work, "corpus")
        os.makedirs(corpus)
        make_synthetic_corpus(corpus)

        r1, cat = crit1_catalog(work, corpus)
        r2 = crit2_build_roundtrip(work, cat)
        r3 = crit3_impossible_fails_loud(work, cat)
        r4 = crit4_cpu_pick(work, cat)
        r5 = crit5_preview_budget(work)
        r6 = crit6_pool_zstack(work)
    finally:
        shutil.rmtree(work, ignore_errors=True)

    results = [r1, r2, r3, r4, r5, r6]
    n_pass = sum(1 for r in results if r["pass"])
    w = 64
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print("\nBUILDER + CPU SCORE REPORT (hermetic synthetic corpus)")
    print("━" * w)
    print(f"{tag(r1)} 1. Alphabetical visual catalog   sorted={r1['sorted']} "
          f"thumbs={r1['thumbs']} std={r1['std_entries']} counts={r1['counts']}")
    print(f"{tag(r2)} 2. Build round-trip              rc0={r2['rc0']} "
          f"artifacts={r2['artifacts']} revalidates={r2['revalidates']} stats={r2['stats']}")
    print(f"{tag(r3)} 3. Impossible pairing loud       loud={r3['loud']} "
          f"no_leftover={r3['no_leftover']}")
    print(f"{tag(r4)} 4. CPU deterministic + bounded   deterministic={r4['deterministic']} "
          f"distinct={r4['distinct']}/8 in_range={r4['in_range']} valid={r4['valid']}")
    print(f"{tag(r5)} 5. Live-preview budget           best={r5['best_s']}s (< 1.0s)")
    print(f"{tag(r6)} 6. Pooled parts Z-stack assemble built={r6['built']} "
          f"collapsed={r6['spread_ok']} props={r6['props_ok']} clean={r6['no_warnings']}")
    print("━" * w)
    verdict = "PASS" if n_pass == 6 else f"{n_pass}/6 PASS"
    print(f"RESULT: {verdict}")
    return n_pass == 6


if __name__ == "__main__":
    sys.exit(0 if score() else 1)
