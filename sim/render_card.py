"""sim/render_card.py — shareable analysis card for a part or combo folder.

Give it any combo folder (1..N STL parts — a lone blade, a lone bit, or a
full stack) or a single .stl file, get back one 5:7 portrait PNG: a
physics-grounded "baseball card" with the real geometry, a voxel
mass-distribution heatmap, the Unit-4 stat panel as bars, and an
(approximate) type badge. Headless: matplotlib Agg only, local files only,
no network, no new dependencies beyond requirements.txt.

Everything numeric comes from the existing pipeline — never authored here:
  - sim/analyze.py `analyze_folder` is the single source for mass, I_spin,
    COM height ratio, r(theta) contact envelope, lobes/roundness, bit tip.
  - sim/stats.py `compute_stats` (Unit 4) turns those into the displayed
    stat bars; this card is the visual extension of that panel, not a
    parallel pipeline.
  - Canonical pose reuses precompute.spin_axis_align_transform — the same
    odd-one-out principal-axis-of-inertia rule the GLB render stack uses —
    applied ONCE to the whole assembly's density-weighted inertia. Parts are
    rendered exactly where their files put them (shared CAD origin
    invariant); there is deliberately no per-part registration/alignment.

The heatmap is real mass, not surface shading: each part is voxelized
(trimesh, native), interior-filled with a small numpy flood fill (scipy is
not a dependency), and every voxel carries pitch^3 * that part's inferred
material density. Steel parts glow hot against plastic — the mass story the
sim actually integrates.

Type badge (ATTACK / DEFENSE / STAMINA / BALANCE) is calibrated ONLY against
the two Tier-0 references (PagodaCalm = grounded smooth defender, THE FIST =
heavy spiky attacker) and is labeled approximate on the card itself — the
physics-fidelity calibration gap is still open, and the card must not imply
more precision than the sim has (see TYPE_CALIBRATION).

Usage:
    python sim/render_card.py <combo_folder_or_part.stl> [--out card.png]

Default output: runtime/cards/<name>_card.png (gitignored runtime artifact —
cards are derived from locally-loaded designs and are never bundled/shipped,
per the zero-bundled-designs invariant).
"""
import sys
import os
import json
import shutil
import argparse
import tempfile
import importlib.util

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import FancyBboxPatch

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SIM_DIR)
sys.path.insert(0, SIM_DIR)

from analyze import (analyze_folder, scan_folder, load_mesh, NBINS)
from analyze import combined_inertia as _combined_inertia

CARDS_DIR = os.path.join(REPO, "runtime", "cards")

# ---------------------------------------------------------------------------
# Palette — the Arena "data card" aesthetic as reference only: dark panel,
# bold type, stat bars, brand-neutral geometric accents. No external assets.
# ---------------------------------------------------------------------------
BG = "#101218"
PANEL = "#191b21"
PANEL_EDGE = "#2a2e3a"
INK = "#e9ebf2"
MUTED = "#8b91a3"
FAINT = "#3a3f4e"
HEAT_CMAP = "magma"

TYPE_COLORS = {
    "attack": "#ff5d47",
    "defense": "#4f8dff",
    "stamina": "#3ecf8e",
    "balance": "#b48cff",
}

# ---------------------------------------------------------------------------
# Type classification — anchored to the two Tier-0 references and nothing
# else (no population/percentile data by scope). Each axis is a linear ramp
# between the two references' measured values, clipped to [0,1]:
#   attack  — contour spikiness (roundness): smooth ref -> spiky ref
#   stamina — spin persistence (I_spin/mass): drag topple time scales with it
#   defense — groundedness (low COM height ratio): grounded ref -> tippy ref
# The badge is the dominant axis; when no axis stands out (spread below
# BALANCE_SPREAD) it reads BALANCE. Ties break attack > stamina > defense
# (contact aggression is the trait you see first in the dish). APPROXIMATE
# and hand-tunable by design — the sim's physical calibration gap is open,
# and the card says so on its face.
# ---------------------------------------------------------------------------
TYPE_CALIBRATION = {
    # axis: (metric key, value at score 0, value at score 1)
    "attack": ("roundness", 0.057, 0.107),          # PagodaCalm -> THE FIST
    "stamina": ("I_per_mass", 351.6, 473.5),        # I_spin/mass, same anchors
    "defense": ("com_height_ratio", 0.279, 0.239),  # THE FIST -> PagodaCalm
}
BALANCE_SPREAD = 0.25
TYPE_NEAR_TIE = 0.05
TYPE_PRIORITY = ["attack", "stamina", "defense"]


def classify_type(analysis):
    """analysis (analyze_folder dict) -> (type, {axis: score 0..1})."""
    metrics = {
        "roundness": float(analysis["roundness"]),
        "I_per_mass": float(analysis["I_spin"]) / max(float(analysis["total_mass"]), 1e-9),
        "com_height_ratio": float(analysis["com_height_ratio"]),
    }
    scores = {}
    for axis, (key, lo, hi) in TYPE_CALIBRATION.items():
        scores[axis] = float(np.clip((metrics[key] - lo) / (hi - lo), 0.0, 1.0))
    if max(scores.values()) - min(scores.values()) < BALANCE_SPREAD:
        return "balance", scores
    top = max(scores.values())
    best = next(a for a in TYPE_PRIORITY if scores[a] >= top - TYPE_NEAR_TIE)
    return best, scores


# ---------------------------------------------------------------------------
# Geometry: load, canonically pose, voxelize
# ---------------------------------------------------------------------------
def _load_module(name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(SIM_DIR, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _part_role(fname, is_bit):
    if is_bit:
        return "bit"
    if "ratchet" in fname.lower():
        return "ratchet"
    return "blade"


def load_parts(folder):
    """Load every STL part with its inferred material — the same scan and
    loader analyze.py uses, so the card renders exactly what physics sees.
    Returns list of dicts (mesh mutated later by the canonical pose)."""
    parts = []
    for path, fname, mat, density, is_bit in scan_folder(folder):
        mesh = load_mesh(path)
        if mesh is None:
            continue
        parts.append(dict(
            fname=fname, material=mat, density=density,
            role=_part_role(fname, is_bit), mesh=mesh,
            mass_g=float(mesh.volume * density),
        ))
    return parts


def canonical_pose(parts):
    """Rotate the WHOLE assembly (one shared rotation, never per-part) so its
    spin axis — from the density-weighted combined inertia, the exact same
    odd-one-out rule precompute's GLB stack uses — points +Z. Returns the
    rotated COM (mm). No-op for an already-upright assembly."""
    precompute = _load_module("precompute")
    pairs = [(p["mesh"], p["density"]) for p in parts]
    total_mass, com, I = _combined_inertia(pairs)
    T = precompute.spin_axis_align_transform(I)
    if T is not None:
        for p in parts:
            p["mesh"].apply_transform(T)
        com = T[:3, :3] @ com
    return com


def _fill_interior(occ):
    """Interior of a voxel surface via numpy flood fill of the exterior —
    no scipy. occ: 3D bool occupancy (surface voxels True). Returns bool
    array of occ | interior."""
    occ = np.pad(occ, 1, constant_values=False)
    free = ~occ
    ext = np.zeros_like(occ)
    # seed all six faces of the padded box
    for axis in range(3):
        sl0 = [slice(None)] * 3
        sl1 = [slice(None)] * 3
        sl0[axis] = 0
        sl1[axis] = -1
        ext[tuple(sl0)] = free[tuple(sl0)]
        ext[tuple(sl1)] = free[tuple(sl1)]
    while True:
        grown = ext.copy()
        grown[1:, :, :] |= ext[:-1, :, :]
        grown[:-1, :, :] |= ext[1:, :, :]
        grown[:, 1:, :] |= ext[:, :-1, :]
        grown[:, :-1, :] |= ext[:, 1:, :]
        grown[:, :, 1:] |= ext[:, :, :-1]
        grown[:, :, :-1] |= ext[:, :, 1:]
        grown &= free
        if (grown == ext).all():
            break
        ext = grown
    filled = ~ext
    return filled[1:-1, 1:-1, 1:-1]


def mass_grid(parts, grid_n=88):
    """Voxelize every part into ONE shared world grid of mass (grams).

    pitch is sized so the assembly spans ~grid_n cells; each part's surface
    voxels come straight from trimesh's native voxelizer, the interior from
    the numpy flood fill above, and every filled voxel weighs
    pitch^3 * the part's inferred density — so a steel insert carries ~6.5x
    the mass of the same plastic volume, which is the whole point of the
    heatmap. Returns (grid[x,y,z] mass in g, origin mm, pitch mm)."""
    all_v = np.concatenate([p["mesh"].vertices for p in parts])
    lo = all_v.min(axis=0)
    hi = all_v.max(axis=0)
    span = float((hi - lo).max())
    pitch = float(np.clip(span / grid_n, 0.25, 3.0))
    pad = 2.0 * pitch
    lo = lo - pad
    hi = hi + pad
    shape = np.maximum(np.ceil((hi - lo) / pitch).astype(int) + 1, 1)
    grid = np.zeros(shape, dtype=np.float64)

    for p in parts:
        try:
            vox = p["mesh"].voxelized(pitch)
        except Exception:
            continue
        # dense occupancy from sparse indices (VoxelGrid.matrix needs scipy,
        # which is deliberately not a dependency)
        si = np.asarray(vox.sparse_indices)
        if si.size == 0:
            continue
        occ = np.zeros(np.asarray(vox.shape, dtype=int), dtype=bool)
        occ[si[:, 0], si[:, 1], si[:, 2]] = True
        filled = _fill_interior(occ)
        idx = np.argwhere(filled)
        # voxel-local indices -> world mm via the grid's own transform
        pts = vox.indices_to_points(idx)
        if len(pts) == 0:
            continue
        # voxels dilate thin walls, over-counting volume — normalize so each
        # part's voxel mass sums to its true mesh mass (volume * density, the
        # same number analyze.py integrates); the map shows WHERE the real
        # mass sits, never inventing extra grams
        m_vox = p["mass_g"] / len(pts)
        # trilinear (cloud-in-cell) splat: each part's voxel grid has its own
        # origin, so nearest-cell assignment into the shared grid beats
        # against the offset and stripes the map — spreading each voxel's
        # mass over its 8 neighbours by overlap kills the aliasing
        rel = (pts - lo) / pitch - 0.5
        base = np.floor(rel).astype(int)
        frac = rel - base
        for corner in range(8):
            off = np.array([(corner >> 2) & 1, (corner >> 1) & 1, corner & 1])
            cells = base + off
            w = np.prod(np.where(off, frac, 1.0 - frac), axis=1)
            ok = ((cells >= 0) & (cells < shape)).all(axis=1) & (w > 0)
            if not ok.any():
                continue
            c = cells[ok]
            np.add.at(grid, (c[:, 0], c[:, 1], c[:, 2]), m_vox * w[ok])
    return grid, lo, pitch


# ---------------------------------------------------------------------------
# Drawing helpers
# ---------------------------------------------------------------------------
def _radial_profile(grid, origin, pitch, com, nbins=8):
    """Mass fraction per radial ring about the spin axis (through the COM),
    normalized to the outermost occupied radius. This is the heatmap's
    machine-readable summary — the gate asserts mass-concentration
    differences on it instead of eyeballing pixels."""
    nx, ny, nz = grid.shape
    xs = origin[0] + (np.arange(nx) + 0.5) * pitch - com[0]
    ys = origin[1] + (np.arange(ny) + 0.5) * pitch - com[1]
    rr = np.sqrt(xs[:, None] ** 2 + ys[None, :] ** 2)
    mass_xy = grid.sum(axis=2)
    total = mass_xy.sum()
    if total <= 0:
        return [0.0] * nbins
    r_max = float(rr[mass_xy > 0].max()) or 1.0
    idx = np.minimum((rr / r_max * nbins).astype(int), nbins - 1)
    prof = np.zeros(nbins)
    np.add.at(prof, idx.ravel(), mass_xy.ravel())
    return [round(float(v / total), 4) for v in prof]


def _part_color(fname):
    builder = _load_module("builder")
    return builder._part_color(fname)


def _panel_ax(fig, rect, title=None):
    ax = fig.add_axes(rect)
    ax.set_facecolor(PANEL)
    for s in ax.spines.values():
        s.set_color(PANEL_EDGE)
        s.set_linewidth(0.8)
    ax.tick_params(colors=MUTED, labelsize=6)
    if title:
        ax.set_title(title, color=MUTED, fontsize=7.5,
                     loc="left", pad=4, fontweight="bold")
    return ax


def draw_shaded(ax, parts, toward, up=(0.0, 0.0, 1.0), max_faces=60000):
    """Orthographic painter's-algorithm render of the whole assembly — the
    same headless approach as builder._render_thumb, generalized to an
    arbitrary view direction and to depth-sorting across ALL parts at once
    (per-part draw order would occlude wrongly on interleaved combos)."""
    toward = np.asarray(toward, dtype=float)
    toward /= np.linalg.norm(toward)
    up = np.asarray(up, dtype=float)
    e1 = np.cross(up, toward)
    if np.linalg.norm(e1) < 1e-9:
        e1 = np.cross([1.0, 0.0, 0.0], toward)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(toward, e1)
    key_light = np.array([0.45, 0.35, 0.82])
    key_light /= np.linalg.norm(key_light)

    tris2d, depth, cols = [], [], []
    for p in parts:
        mesh = p["mesh"]
        v, f = mesh.vertices, mesh.faces
        if len(f) == 0:
            continue
        d = (v @ toward)[f].mean(axis=1)
        n = mesh.face_normals
        lam = np.clip(n @ toward, 0.0, 1.0)
        key = np.clip(n @ key_light, 0.0, 1.0)
        shade = (0.28 + 0.52 * lam + 0.20 * key)[:, None]
        base = np.array(_part_color(p["fname"]))[None, :]
        c = np.clip(base * shade, 0.0, 1.0)
        xy = np.stack([(v @ e1)[f], (v @ e2)[f]], axis=-1)
        tris2d.append(xy)
        depth.append(d)
        cols.append(c)
    if not tris2d:
        raise ValueError("no renderable geometry")
    tris2d = np.concatenate(tris2d)
    depth = np.concatenate(depth)
    cols = np.concatenate(cols)
    if len(depth) > max_faces:
        # drop the smallest faces first — invisible at card resolution
        areas = 0.5 * np.abs(np.cross(tris2d[:, 1] - tris2d[:, 0],
                                      tris2d[:, 2] - tris2d[:, 0]))
        keep = np.argsort(areas)[-max_faces:]
        tris2d, depth, cols = tris2d[keep], depth[keep], cols[keep]
    order = np.argsort(depth)
    ax.add_collection(PolyCollection(
        tris2d[order], facecolors=cols[order], edgecolors="none",
        antialiaseds=False))
    flat = tris2d.reshape(-1, 2)
    lo, hi = flat.min(axis=0), flat.max(axis=0)
    mid, span = (lo + hi) / 2.0, float((hi - lo).max()) or 1.0
    pad = 0.55 * span * 1.10
    ax.set_xlim(mid[0] - pad, mid[0] + pad)
    ax.set_ylim(mid[1] - pad, mid[1] + pad)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])


def _imshow_heat(ax, img2d, extent, vmax=None):
    masked = np.ma.masked_where(img2d <= 0, img2d)
    cmap = plt.get_cmap(HEAT_CMAP).copy()
    cmap.set_bad(PANEL)
    ax.imshow(masked.T, origin="lower", extent=extent, cmap=cmap,
              vmax=vmax, interpolation="bilinear", aspect="equal")
    ax.set_xticks([])
    ax.set_yticks([])


# ---------------------------------------------------------------------------
# The card
# ---------------------------------------------------------------------------
def render_card(path, out_png=None, dpi=200, grid_n=88):
    """Render the analysis card for a combo folder or a single .stl.

    Returns (out_png, card) where card is the JSON-able data behind the
    render: the analyze/stats numbers, type + axis scores, per-part rows and
    heatmap checksums (the gate asserts against these)."""
    tmp = None
    try:
        if os.path.isfile(path) and path.lower().endswith(".stl"):
            # single-part convenience: a lone .stl is just the N=1 case of
            # the combo-folder convention — stage it as a one-part folder.
            # A bit identified by its ORIGINAL location (e.g. a pool corpus's
            # Bit/ dir) keeps that identity via the same 'bit_' filename
            # prefix build_combo uses, so tip/role inference still works.
            tmp = tempfile.mkdtemp(prefix="card_part_")
            name = os.path.splitext(os.path.basename(path))[0]
            folder = os.path.join(tmp, name)
            os.makedirs(folder)
            fname = os.path.basename(path)
            src_dir = os.path.basename(os.path.dirname(os.path.abspath(path)))
            if "bit" in src_dir.lower() and "bit" not in fname.lower():
                fname = "bit_" + fname
            shutil.copy2(path, os.path.join(folder, fname))
        elif os.path.isdir(path):
            folder = path
            name = os.path.basename(os.path.normpath(path))
        else:
            raise ValueError(f"not a combo folder or .stl file: {path}")

        analysis = analyze_folder(folder)
        if analysis is None:
            raise ValueError(f"no loadable STL parts in {folder}")
        parts = load_parts(folder)
        if not parts:
            raise ValueError(f"no loadable STL parts in {folder}")
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)

    # Unit-4 stat panel (extended visually here, never recomputed elsewhere)
    stats_mod = _load_module("stats")
    props = {
        "name": name,
        "total_mass_g": analysis["total_mass"],
        "I_spin": analysis["I_spin"],
        "com_height_ratio": analysis["com_height_ratio"],
        "r_env": [float(v) for v in analysis["r_env"]],
        "bit_tip": analysis["bit_tip"],
        "n_parts": analysis["n_parts"],
    }
    block = stats_mod.compute_stats(props)
    top_type, type_scores = classify_type(analysis)

    com = canonical_pose(parts)          # one shared rotation, render-only
    grid, origin, pitch = mass_grid(parts, grid_n=grid_n)
    heat_side = grid.sum(axis=1)         # x-z projection (through y)
    heat_top = grid.sum(axis=2)          # x-y projection (through z)

    if out_png is None:
        os.makedirs(CARDS_DIR, exist_ok=True)
        out_png = os.path.join(CARDS_DIR, f"{name}_card.png")
    else:
        d = os.path.dirname(os.path.abspath(out_png))
        os.makedirs(d, exist_ok=True)

    # ---------------- figure: 5:7 portrait ----------------
    fig = plt.figure(figsize=(7.5, 10.5), dpi=dpi)
    fig.patch.set_facecolor(BG)
    tcolor = TYPE_COLORS[top_type]

    # geometric accent: corner ticks + top rule (brand-neutral)
    acc = fig.add_axes([0, 0, 1, 1])
    acc.set_axis_off()
    acc.set_xlim(0, 1)
    acc.set_ylim(0, 1)
    acc.plot([0.045, 0.955], [0.9075, 0.9075], color=FAINT, lw=1.0)
    for x0, y0, dx, dy in ((0.02, 0.02, 0.05, 0.0), (0.02, 0.02, 0.0, 0.036),
                           (0.98, 0.02, -0.05, 0.0), (0.98, 0.02, 0.0, 0.036),
                           (0.02, 0.98, 0.05, 0.0), (0.02, 0.98, 0.0, -0.036),
                           (0.98, 0.98, -0.05, 0.0), (0.98, 0.98, 0.0, -0.036)):
        acc.plot([x0, x0 + dx], [y0, y0 + dy], color=tcolor, lw=1.6)

    # ---------------- header ----------------
    disp = name if len(name) <= 26 else name[:24] + "…"
    fig.text(0.045, 0.955, disp, color=INK, fontsize=21, fontweight="bold",
             va="center", ha="left")
    n_files = len(parts)
    sub = (f"{analysis['n_parts']} part{'s' if n_files != 1 else ''} · "
           f"{analysis['total_mass']:.1f} g · "
           f"bit tip: {analysis['bit_tip']}")
    fig.text(0.045, 0.921, sub, color=MUTED, fontsize=9, va="center")

    # type badge (top-right) + the honesty note right under it
    acc.add_patch(FancyBboxPatch(
        (0.72, 0.936), 0.235, 0.037,
        boxstyle="round,pad=0.006,rounding_size=0.012",
        linewidth=1.4, edgecolor=tcolor, facecolor=BG))
    fig.text(0.8375, 0.9545, top_type.upper(), color=tcolor, fontsize=14,
             fontweight="bold", ha="center", va="center")
    fig.text(0.8375, 0.9235, "approx. type — sim calibration open",
             color=MUTED, fontsize=6.2, ha="center", va="center")

    # ---------------- hero render + side heatmap (same pose) ----------------
    ax_hero = _panel_ax(fig, [0.045, 0.615, 0.520, 0.280], "GEOMETRY")
    draw_shaded(ax_hero, parts, toward=(-0.42, -0.86, 0.28))

    ext_side = (origin[0], origin[0] + heat_side.shape[0] * pitch,
                origin[2], origin[2] + heat_side.shape[1] * pitch)
    ax_hside = _panel_ax(fig, [0.585, 0.615, 0.370, 0.280],
                         "MASS · SIDE (g/column)")
    _imshow_heat(ax_hside, heat_side, ext_side)
    # COM marker — the height the topple criterion cares about
    ax_hside.axhline(com[2], color=INK, lw=0.7, ls=(0, (4, 3)), alpha=0.75)
    ax_hside.plot([com[0]], [com[2]], marker="+", color=INK, ms=9, mew=1.2)
    ax_hside.text(0.03, 0.965, f"COM h ratio {analysis['com_height_ratio']:.3f}",
                  transform=ax_hside.transAxes, color=INK, fontsize=6.5,
                  va="top")

    # ---------------- top heatmap + contact contour ----------------
    ext_top = (origin[0], origin[0] + heat_top.shape[0] * pitch,
               origin[1], origin[1] + heat_top.shape[1] * pitch)
    ax_htop = _panel_ax(fig, [0.045, 0.400, 0.325, 0.195],
                        "MASS · TOP (g/column)")
    _imshow_heat(ax_htop, heat_top, ext_top)

    ax_pol = fig.add_axes([0.385, 0.393, 0.210, 0.205], projection="polar")
    ax_pol.set_facecolor(PANEL)
    ang = np.linspace(0, 2 * np.pi, NBINS, endpoint=False)
    r = np.asarray(analysis["r_env"], dtype=float)
    ax_pol.plot(np.append(ang, ang[0]), np.append(r, r[0]),
                color=tcolor, lw=1.3)
    ax_pol.fill(np.append(ang, ang[0]), np.append(r, r[0]),
                color=tcolor, alpha=0.22)
    # radial axis from 0 so a near-circular contour READS circular — an
    # auto-scaled r-axis would turn a defender's 2mm teeth into a throwing star
    ax_pol.set_rlim(0, float(r.max()) * 1.06)
    ax_pol.set_xticks([])
    ax_pol.set_yticks([])
    ax_pol.spines["polar"].set_color(PANEL_EDGE)
    fig.text(0.49, 0.400, f"CONTACT r(θ) · {analysis['lobes']} lobes · "
             f"roundness {analysis['roundness']:.3f}",
             color=MUTED, fontsize=6.6, ha="center", va="top")

    # raw numbers block
    ax_raw = _panel_ax(fig, [0.625, 0.400, 0.330, 0.195], "MEASURED")
    ax_raw.set_xticks([])
    ax_raw.set_yticks([])
    rows = [
        ("mass", f"{analysis['total_mass']:.1f} g"),
        ("I_spin", f"{analysis['I_spin']:.2e} g·mm²"),
        ("I_tilt", f"{analysis['I_tilt']:.2e} g·mm²"),
        ("max radius", f"{analysis['max_r']:.1f} mm"),
        ("height", f"{analysis['height']:.1f} mm"),
        ("COM height", f"{analysis['com_height_ratio']:.3f}"),
    ]
    for i, (k, v) in enumerate(rows):
        y = 0.90 - i * 0.155
        ax_raw.text(0.06, y, k, transform=ax_raw.transAxes, color=MUTED,
                    fontsize=7.6, va="center")
        ax_raw.text(0.94, y, v, transform=ax_raw.transAxes, color=INK,
                    fontsize=7.6, va="center", ha="right", fontweight="bold")

    # ---------------- stat bars (Unit 4, visual) ----------------
    ax_bars = _panel_ax(fig, [0.045, 0.215, 0.910, 0.160],
                        "DERIVED STATS · 50 = reference A")
    s = block["stats"]
    bar_keys = ["attack", "defense", "stamina", "balance"]
    ax_bars.set_xlim(0, 100)
    ax_bars.set_ylim(-0.6, len(bar_keys) - 0.4)
    ax_bars.set_yticks([])
    ax_bars.set_xticks([])
    ax_bars.invert_yaxis()
    for i, k in enumerate(bar_keys):
        val = float(s[k])
        shown = float(np.clip(val, 0.0, 100.0))
        ax_bars.barh(i, 100.0, height=0.52, color=BG, edgecolor=PANEL_EDGE,
                     linewidth=0.6, zorder=2)
        ax_bars.barh(i, shown, height=0.52, color=TYPE_COLORS.get(k, tcolor),
                     zorder=3)
        ax_bars.text(-1.5, i, k.upper(), color=INK, fontsize=8.2,
                     ha="right", va="center", fontweight="bold")
        ax_bars.text(101.5, i, f"{val:.0f}", color=INK, fontsize=8.2,
                     ha="left", va="center")
    ax_bars.margins(x=0.14)
    ax_bars.set_xlim(-16, 112)

    # ---------------- per-part breakdown ----------------
    ax_parts = _panel_ax(fig, [0.045, 0.058, 0.910, 0.130],
                         "PARTS" if n_files > 1 else "PART")
    ax_parts.set_xticks([])
    ax_parts.set_yticks([])
    total = sum(p["mass_g"] for p in parts) or 1.0
    max_rows = 6
    shown_parts = parts[:max_rows]
    for i, p in enumerate(shown_parts):
        y = 0.88 - i * (0.84 / max(len(shown_parts), 1))
        c = _part_color(p["fname"])
        stem = os.path.splitext(p["fname"])[0]
        if len(stem) > 34:
            stem = stem[:32] + "…"
        ax_parts.plot([0.035], [y], marker="s", color=c, ms=5,
                      transform=ax_parts.transAxes)
        ax_parts.text(0.06, y, stem, transform=ax_parts.transAxes,
                      color=INK, fontsize=7.4, va="center")
        ax_parts.text(0.50, y, p["role"], transform=ax_parts.transAxes,
                      color=MUTED, fontsize=7.0, va="center")
        ax_parts.text(0.60, y, p["material"], transform=ax_parts.transAxes,
                      color=MUTED, fontsize=7.0, va="center")
        frac = p["mass_g"] / total
        ax_parts.add_patch(plt.Rectangle(
            (0.70, y - 0.045), 0.21 * frac, 0.09, transform=ax_parts.transAxes,
            color=c, alpha=0.9))
        ax_parts.text(0.985, y, f"{p['mass_g']:.1f} g",
                      transform=ax_parts.transAxes, color=INK, fontsize=7.2,
                      va="center", ha="right")
    if len(parts) > max_rows:
        extra = len(parts) - max_rows
        ax_parts.text(0.06, 0.04, f"+ {extra} more part{'s' if extra != 1 else ''}",
                      transform=ax_parts.transAxes, color=MUTED, fontsize=6.8)
    # a multi-piece ratchet (side + core) is ONE logical layer in the game's
    # catalog — say so instead of leaving two bare 'ratchet' rows
    n_ratchet = sum(1 for p in parts if p["role"] == "ratchet")
    if n_ratchet > 1:
        ax_parts.text(0.985, 0.04,
                      f"{n_ratchet} ratchet pieces = one ratchet layer",
                      transform=ax_parts.transAxes, color=MUTED, fontsize=6.8,
                      ha="right")

    # ---------------- footer ----------------
    fig.text(0.045, 0.028, "COLLIDER · analysis card",
             color=INK, fontsize=7.6, fontweight="bold", va="center")
    fig.text(0.955, 0.028,
             "all numbers derived from geometry (sim/analyze.py) · "
             "type & scores approximate, calibration ongoing",
             color=MUTED, fontsize=6.4, ha="right", va="center")

    fig.savefig(out_png, facecolor=BG, dpi=dpi)
    plt.close(fig)

    card = {
        "name": name,
        "out_png": os.path.abspath(out_png),
        "type": top_type,
        "type_scores": {k: round(v, 4) for k, v in type_scores.items()},
        "stats": block["stats"],
        "raw": block["raw"],
        "parts": [{"file": p["fname"], "role": p["role"],
                   "material": p["material"], "mass_g": round(p["mass_g"], 2)}
                  for p in parts],
        "heat": {
            "pitch_mm": round(pitch, 4),
            "total_mass_g": round(float(grid.sum()), 2),
            "side_sum": round(float(heat_side.sum()), 4),
            "top_sum": round(float(heat_top.sum()), 4),
            "side_shape": list(heat_side.shape),
            "occupied_frac": round(float((grid > 0).mean()), 4),
            "radial_profile": _radial_profile(grid, origin, pitch, com),
        },
        "warnings": analysis.get("warnings", []),
    }
    return out_png, card


def main():
    ap = argparse.ArgumentParser(
        description="Analysis card: combo folder or single .stl -> PNG")
    ap.add_argument("path", help="combo folder (1..N STL parts) or one .stl file")
    ap.add_argument("--out", default=None,
                    help="output PNG (default runtime/cards/<name>_card.png)")
    ap.add_argument("--json", default=None,
                    help="also write the card's data block as JSON")
    ap.add_argument("--dpi", type=int, default=200)
    args = ap.parse_args()

    try:
        out, card = render_card(args.path, out_png=args.out, dpi=args.dpi)
    except Exception as e:
        print(f"ERROR: {e}", file=sys.stderr)
        sys.exit(1)
    for w in card["warnings"]:
        print(f"  WARNING: {w}", file=sys.stderr)
    print(f"card: {card['name']} -> {out}")
    print(f"  type    : {card['type']} (scores {card['type_scores']})")
    st = card["stats"]
    print(f"  stats   : atk {st['attack']} / def {st['defense']} / "
          f"sta {st['stamina']} / bal {st['balance']}")
    print(f"  heatmap : {card['heat']['total_mass_g']} g voxelized @ "
          f"{card['heat']['pitch_mm']} mm")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(card, f, indent=2, sort_keys=True)
        print(f"  json    : {args.json}")


if __name__ == "__main__":
    main()
