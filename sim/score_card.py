"""sim/score_card.py — gate per docs/card-acceptance-criteria.md.
[PASS]/[FAIL] report, exit 0 iff all criteria pass. Anti-gaming self-tests
run FIRST and abort with SCORER ERROR.

Hermetic: mandatory criteria run on generated SYNTHETIC archetypes (original
procedural meshes) in a temp dir — no third-party design is read or written.
When the local reference corpus happens to be present, criterion 1b also
checks the two Tier-0 references (skipped, not failed, when absent).

Usage:
    python sim/score_card.py
"""
import sys
import os
import math
import json
import shutil
import socket
import tempfile
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SIM_DIR)


def _load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(SIM_DIR, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


render_card_mod = _load("render_card")

REF_A = os.path.join(REPO, "Community Designs", "X-series-drop", "X-series",
                     "Original", "Architecture", "PagodaCalm")
REF_B = os.path.join(REPO, "Community Designs", "Leftburst", "THE FIST")
# Tier-0 masses (CLAUDE.md reference table; Reference B = 3-part derivation)
REF_A_MASS, REF_B_MASS = 44.6, 99.6


# --------------------------------------------------------------------------
# Synthetic archetypes — original procedural meshes, mirroring the measured
# character of the two references without touching either
# --------------------------------------------------------------------------
def _annulus(r_out, r_in, z_lo, z_hi, lobes=0, lobe_amp=0.0, n=96):
    import numpy as np
    import trimesh
    theta = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    ro = r_out * (1.0 + lobe_amp * np.cos(lobes * theta)) if lobes else np.full(n, r_out)
    ri = np.full(n, r_in)

    def ring(radii, z):
        return np.column_stack([radii * np.cos(theta), radii * np.sin(theta),
                                np.full(n, z)])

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
    import numpy as _np
    mesh = trimesh.Trimesh(vertices=verts, faces=_np.array(faces), process=True)
    assert mesh.is_watertight
    return mesh


def _bit_rod():
    """Driver-shaped prolate part: tip, flange, long shaft."""
    import trimesh
    tip = trimesh.creation.cylinder(radius=3.5, height=5.0, sections=48)
    tip.apply_translation([0, 0, 2.5])
    flange = trimesh.creation.cylinder(radius=8.0, height=4.0, sections=48)
    flange.apply_translation([0, 0, 7.0])
    shaft = trimesh.creation.cylinder(radius=3.0, height=22.0, sections=48)
    shaft.apply_translation([0, 0, 20.0])
    return trimesh.util.concatenate([tip, flange, shaft])


def make_archetypes(root):
    """Two synthetic archetype combo folders + single-part folders.

    defender: low flat ring, heavy STEEL rim, plastic hub — grounded + smooth
              (mirrors Reference A's measured character)
    attacker: taller, strongly 4-lobed plastic body — spiky + high COM
              (mirrors Reference B's contour character)
    """
    import trimesh
    d = os.path.join(root, "GateDefender")
    os.makedirs(d)
    _annulus(25.0, 15.0, 0.0, 6.0).export(os.path.join(d, "rim_steel.stl"))
    _annulus(15.2, 2.5, 0.0, 7.0).export(os.path.join(d, "hub.stl"))

    a = os.path.join(root, "GateAttacker")
    os.makedirs(a)
    _annulus(24.0, 2.5, 0.0, 9.0, lobes=4, lobe_amp=0.22).export(
        os.path.join(a, "striker.stl"))
    _annulus(6.0, 2.0, 9.0, 26.0).export(os.path.join(a, "tower.stl"))

    # single parts: oblate (the defender rim alone) + prolate driver exported
    # deliberately LYING ON ITS SIDE (the pose the canonical rotation must fix)
    s1 = os.path.join(root, "GateSinglePart")
    os.makedirs(s1)
    _annulus(25.0, 15.0, 0.0, 6.0).export(os.path.join(s1, "rim_steel.stl"))

    s2 = os.path.join(root, "GateSidewaysBit")
    os.makedirs(s2)
    rod = _bit_rod()
    rod.apply_transform(trimesh.transformations.rotation_matrix(
        math.pi / 2.0, [0, 1, 0]))
    rod.export(os.path.join(s2, "bit_rod.stl"))

    z = os.path.join(root, "GateSphere")
    os.makedirs(z)
    trimesh.creation.icosphere(subdivisions=3, radius=25.0).export(
        os.path.join(z, "uniform_sphere.stl"))
    return d, a, s1, s2, z


# --------------------------------------------------------------------------
# Detectors (self-tested below)
# --------------------------------------------------------------------------
def _png_ok(path, min_bytes=20000):
    if not (path and os.path.isfile(path) and os.path.getsize(path) >= min_bytes):
        return False
    with open(path, "rb") as f:
        return f.read(8) == b"\x89PNG\r\n\x1a\n"


def _outer_third(profile):
    """Mass fraction in the outer third of the radial profile."""
    n = len(profile)
    return float(sum(profile[(2 * n) // 3:]))


def _profiles_differ(p1, p2, min_delta=0.10):
    return max(abs(a - b) for a, b in zip(p1, p2)) >= min_delta


def self_tests():
    same = [0.1, 0.2, 0.3, 0.4]
    if _profiles_differ(same, list(same)):
        print("SCORER ERROR: profile-differ detector passed identical profiles",
              file=sys.stderr)
        sys.exit(2)
    if not _profiles_differ([0.0, 0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0]):
        print("SCORER ERROR: profile-differ detector rejected opposite profiles",
              file=sys.stderr)
        sys.exit(2)
    if _png_ok("/nonexistent/card.png"):
        print("SCORER ERROR: PNG detector passed a missing file", file=sys.stderr)
        sys.exit(2)
    trunc = tempfile.NamedTemporaryFile(suffix=".png", delete=False)
    trunc.write(b"\x89PNG\r\n\x1a\n" + b"x" * 100)
    trunc.close()
    try:
        if _png_ok(trunc.name):
            print("SCORER ERROR: PNG detector passed a truncated file", file=sys.stderr)
            sys.exit(2)
    finally:
        os.unlink(trunc.name)
    # classifier spread rule: an all-equal profile must read BALANCE
    flat = {"roundness": 0.082, "I_spin": 412.5, "total_mass": 1.0,
            "com_height_ratio": 0.259}
    t, scores = render_card_mod.classify_type(flat)
    if t != "balance":
        print(f"SCORER ERROR: classifier returned {t!r} for an all-mid input "
              f"(scores {scores}) — spread rule not applied", file=sys.stderr)
        sys.exit(2)


# --------------------------------------------------------------------------
# Criteria
# --------------------------------------------------------------------------
def crit1_archetypes(work, def_dir, atk_dir):
    p1, c1 = render_card_mod.render_card(def_dir, os.path.join(work, "def.png"))
    p2, c2 = render_card_mod.render_card(atk_dir, os.path.join(work, "atk.png"))
    pngs = _png_ok(p1) and _png_ok(p2)
    with open(p1, "rb") as f1, open(p2, "rb") as f2:
        distinct_png = f1.read() != f2.read()
    types_ok = c1["type"] == "defense" and c2["type"] == "attack"
    rim1 = _outer_third(c1["heat"]["radial_profile"])
    rim2 = _outer_third(c2["heat"]["radial_profile"])
    concentration = (rim1 - rim2) >= 0.15
    return {"pass": pngs and distinct_png and types_ok and concentration,
            "pngs": pngs, "distinct_png": distinct_png,
            "types": f"{c1['type']}/{c2['type']}",
            "outer_third": f"{rim1:.2f} vs {rim2:.2f}"}, c1, c2


def crit1b_references(work):
    if not (os.path.isdir(REF_A) and os.path.isdir(REF_B)):
        return {"pass": True, "skipped": True}
    p1, c1 = render_card_mod.render_card(REF_A, os.path.join(work, "ref_a.png"))
    p2, c2 = render_card_mod.render_card(REF_B, os.path.join(work, "ref_b.png"))
    pngs = _png_ok(p1) and _png_ok(p2)
    with open(p1, "rb") as f1, open(p2, "rb") as f2:
        distinct = f1.read() != f2.read()
    types_ok = c1["type"] == "defense" and c2["type"] == "attack"
    mass_ok = (abs(c1["raw"]["total_mass_g"] - REF_A_MASS) / REF_A_MASS < 0.02 and
               abs(c2["raw"]["total_mass_g"] - REF_B_MASS) / REF_B_MASS < 0.02)
    return {"pass": pngs and distinct and types_ok and mass_ok, "skipped": False,
            "types": f"{c1['type']}/{c2['type']}", "mass_ok": mass_ok,
            "pngs": pngs and distinct}


def crit2_single_part(work, oblate_dir, sideways_bit_dir):
    import trimesh
    p1, c1 = render_card_mod.render_card(oblate_dir, os.path.join(work, "single.png"))
    p2, c2 = render_card_mod.render_card(sideways_bit_dir, os.path.join(work, "bit.png"))
    pngs = _png_ok(p1) and _png_ok(p2)

    def mesh_mass(d):
        f = next(f for f in os.listdir(d) if f.endswith(".stl"))
        m = trimesh.load(os.path.join(d, f), force="mesh")
        analyze = _load("analyze")
        _, dens = analyze.infer_material(f)
        return m.volume * dens

    m1_ok = abs(c1["heat"]["total_mass_g"] - mesh_mass(oblate_dir)) / mesh_mass(oblate_dir) < 0.02
    m2_ok = abs(c2["heat"]["total_mass_g"] - mesh_mass(sideways_bit_dir)) / mesh_mass(sideways_bit_dir) < 0.02
    # the sideways rod must be stood upright: side projection taller than wide
    sx, sz = c2["heat"]["side_shape"]
    upright = sz > sx
    return {"pass": pngs and m1_ok and m2_ok and upright, "pngs": pngs,
            "mass_ok": m1_ok and m2_ok, "upright": upright,
            "side_shape": f"{sx}x{sz}"}


def crit3_zombie(work, sphere_dir, c_def):
    p, c = render_card_mod.render_card(sphere_dir, os.path.join(work, "sphere.png"))
    png = _png_ok(p)
    spherical = c["raw"]["com_height_ratio"] > 0.8
    grounded_refs = c_def["raw"]["com_height_ratio"] < 0.5
    own_mass = abs(c["heat"]["total_mass_g"] - c_def["heat"]["total_mass_g"]) > 1.0
    prof_diff = _profiles_differ(c["heat"]["radial_profile"],
                                 c_def["heat"]["radial_profile"])
    return {"pass": png and spherical and grounded_refs and own_mass and prof_diff,
            "png": png, "sphere_com": c["raw"]["com_height_ratio"],
            "profiles_differ": prof_diff}


def crit4_no_new_deps():
    ok = "scipy" not in sys.modules
    return {"pass": ok, "scipy_loaded": not ok}


def crit5_offline_deterministic(work, def_dir, c_def):
    real_socket = socket.socket

    def deny(*a, **k):
        raise AssertionError("network attempted during card render")

    socket.socket = deny
    try:
        p, c = render_card_mod.render_card(def_dir, os.path.join(work, "offline.png"))
        offline_ok = _png_ok(p)
    except AssertionError:
        offline_ok, c = False, None
    finally:
        socket.socket = real_socket

    deterministic = False
    if c is not None:
        a = {k: v for k, v in c.items() if k != "out_png"}
        b = {k: v for k, v in c_def.items() if k != "out_png"}
        deterministic = json.dumps(a, sort_keys=True) == json.dumps(b, sort_keys=True)
    return {"pass": offline_ok and deterministic,
            "offline": offline_ok, "deterministic": deterministic}


def score():
    self_tests()
    work = tempfile.mkdtemp(prefix="score_card_")
    try:
        corpus = os.path.join(work, "synthetic")
        os.makedirs(corpus)
        def_dir, atk_dir, s1, s2, z = make_archetypes(corpus)

        r1, c_def, c_atk = crit1_archetypes(work, def_dir, atk_dir)
        r1b = crit1b_references(work)
        r2 = crit2_single_part(work, s1, s2)
        r3 = crit3_zombie(work, z, c_def)
        r4 = crit4_no_new_deps()
        r5 = crit5_offline_deterministic(work, def_dir, c_def)
    finally:
        shutil.rmtree(work, ignore_errors=True)

    results = [r1, r1b, r2, r3, r4, r5]
    n_pass = sum(1 for r in results if r["pass"])
    w = 64
    tag = lambda r: "[PASS]" if r["pass"] else "[FAIL]"
    print("\nANALYSIS CARD SCORE REPORT (hermetic synthetic archetypes)")
    print("━" * w)
    print(f"{tag(r1)} 1. Archetypes distinct + typed   types={r1['types']} "
          f"distinct_png={r1['distinct_png']} outer_third={r1['outer_third']}")
    if r1b.get("skipped"):
        print(f"{tag(r1b)} 1b. Tier-0 references            SKIPPED (local corpus absent)")
    else:
        print(f"{tag(r1b)} 1b. Tier-0 references            types={r1b['types']} "
              f"mass_ok={r1b['mass_ok']} pngs={r1b['pngs']}")
    print(f"{tag(r2)} 2. Single part + canonical pose  mass_ok={r2['mass_ok']} "
          f"upright={r2['upright']} ({r2['side_shape']}) pngs={r2['pngs']}")
    print(f"{tag(r3)} 3. Zombie sphere geometry-derived com={r3['sphere_com']:.3f} "
          f"profiles_differ={r3['profiles_differ']}")
    print(f"{tag(r4)} 4. No new dependencies           scipy_loaded={r4['scipy_loaded']}")
    print(f"{tag(r5)} 5. Offline + deterministic       offline={r5['offline']} "
          f"deterministic={r5['deterministic']}")
    print("━" * w)
    n_crit = len(results)
    verdict = "PASS" if n_pass == n_crit else f"{n_pass}/{n_crit} PASS"
    print(f"RESULT: {verdict}")
    return n_pass == n_crit


if __name__ == "__main__":
    sys.exit(0 if score() else 1)
