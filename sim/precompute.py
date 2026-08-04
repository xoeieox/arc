"""sim/precompute.py — STL combo folder -> props.json (+ optional render GLB)

Usage:
    python sim/precompute.py <combo_folder> [--out props.json] [--glb top.glb]

The GLB is a render-only artifact for the Godot shell (real geometry, per-part
PBR materials inferred the same way physics materials are). It is derived from
whatever folder was loaded at runtime and belongs in gitignored runtime output,
never in the repo or a shipped build (zero-bundled-designs invariant).
"""
import sys
import os
import json
import argparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze import analyze_folder, scan_folder, load_mesh


def _ledge_top_z(mesh, nbins=16, frac=0.7):
    """Top of a part's ledge/flange along the spin axis (model +z).

    A driver bit is modeled as tip (narrow, bottom) -> ledge/flange (widest
    band, where it seats against the part above) -> insertion shaft (narrow,
    runs up into the part above). A ratchet is the same shape one layer up. The
    ledge is the highest z-band whose max radius is still >= frac * the part's
    overall max radius; everything above it is the shaft that belongs *inside*
    the part above. Returns that ledge-top z.
    """
    import numpy as np
    v = mesh.vertices
    z = v[:, 2]
    r = np.linalg.norm(v[:, :2], axis=1)
    if z.max() <= z.min():
        return float(z.max())
    edges = np.linspace(z.min(), z.max(), nbins + 1)
    prof = np.zeros(nbins)
    for i in range(nbins):
        sel = (z >= edges[i]) & (z <= edges[i + 1])
        if sel.any():
            prof[i] = r[sel].max()
    rmax = prof.max()
    if rmax <= 0:
        return float(z.max())
    wide = np.where(prof >= frac * rmax)[0]
    if len(wide) == 0:
        return float(z.max())
    return float(edges[wide.max() + 1])


def spin_axis_align_transform(I):
    """4x4 rotation taking the spin axis implied by inertia tensor I to +Z,
    or None when no rotation is needed/possible.

    A symmetric body's inertia has two near-equal principal moments and one
    distinct one; its spin (symmetry) axis is the eigenvector of the *distinct*
    moment — the max for a disk/ratchet (oblate), the min for a driver shaft
    (prolate). Picking max unconditionally would tip a tall bit onto its side,
    so we choose whichever moment is the odd-one-out. An axis already within
    30° of +Z yields None (no-op for the upright corpus).

    This is THE orientation-from-mass-distribution rule (single source of
    truth): per-part for the GLB stack via _align_spin_axis_to_z, and
    assembly-wide for render_card's canonical card pose (same routine, whole
    combo's density-weighted inertia, one rotation for all parts — never
    per-part alignment between files).
    """
    import numpy as np
    try:
        w, V = np.linalg.eigh(I)     # ascending eigenvalues w0<=w1<=w2
    except Exception:
        return None
    # odd-one-out: is the max (oblate/disk) or the min (prolate/rod) distinct?
    axis = V[:, 2] if (w[2] - w[1]) >= (w[1] - w[0]) else V[:, 0]
    n = np.linalg.norm(axis)
    if n < 1e-9:
        return None
    axis = axis / n
    if axis[2] < 0:
        axis = -axis
    if abs(axis[2]) > 0.866:      # within ~30° of +Z already
        return None
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(axis, z)
    s = np.linalg.norm(v)
    c = float(np.dot(axis, z))
    if s < 1e-9:
        return None
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    R = np.eye(3) + vx + vx @ vx * ((1 - c) / (s * s))
    T = np.eye(4)
    T[:3, :3] = R
    return T


def _align_spin_axis_to_z(mesh):
    """Rotate a part upright so its spin axis is +Z (the corpus convention).
    A part exported lying on its edge (e.g. a ratchet whose disk face is in
    X-Z, axis along Y) is rotated flat so it stacks as a thin disk not a tall
    tower; upright parts are untouched. Render-only. The axis rule lives in
    spin_axis_align_transform."""
    try:
        T = spin_axis_align_transform(mesh.moment_inertia)
    except Exception:
        return mesh
    if T is not None:
        mesh.apply_transform(T)
    return mesh


def _seat_ledge_below(mesh, anchor_bottom, global_top, anchor_xy):
    """Seat a tip-shaped driver (bit) beneath an anchor along the spin axis.

    Two constraints, take whichever inserts deeper so nothing protrudes:
      (a) the bit's ledge/flange seats at the anchor's bottom face, and
      (b) the bit's shaft top tucks at/under the *assembly* top (`global_top`,
          the blade cluster top) — the shaft may rise through a ratchet into the
          blade above, so the anti-protrusion limit is the blade top, not the
          immediate anchor's top.
    Also XY-centers the part onto the anchor's spin axis.
    """
    import numpy as np
    ledge_top = _ledge_top_z(mesh)
    part_top = float(mesh.vertices[:, 2].max())
    part_xy = mesh.vertices[:, :2].mean(axis=0)
    dz = min(anchor_bottom - ledge_top, global_top - part_top)
    return np.array([anchor_xy[0] - part_xy[0], anchor_xy[1] - part_xy[1], dz])


def _seat_top_below(mesh, anchor_bottom, anchor_xy, overlap=1.0):
    """Seat a disk-shaped middle layer (ratchet) beneath an anchor: its top face
    meets the anchor's bottom face (minus a small insertion `overlap` so they
    interlock rather than float), XY-centered on the anchor's spin axis."""
    import numpy as np
    part_top = float(mesh.vertices[:, 2].max())
    part_xy = mesh.vertices[:, :2].mean(axis=0)
    dz = anchor_bottom - part_top + overlap
    return np.array([anchor_xy[0] - part_xy[0], anchor_xy[1] - part_xy[1], dz])


def _assemble_render_offsets(loaded):
    """Render-only vertical assembly for the GLB (physics is NOT touched — this
    only affects the render mesh Godot draws; analyze.py/precompute stats are
    derived independently under the shared-origin invariant).

    Corpus parts are each modeled tip-near-z=0 with the shaft running up above
    their neighbours, so a raw union drops every part on the same floor. We
    reseat the injected middle/bottom layers into the physical stack
    (bit -> ratchet -> blade): the blade cluster is the anchor in its native
    frame; the ratchet seats beneath it; the bit seats beneath the ratchet (or
    directly beneath the blade when no ratchet is present). The blade parts
    themselves stay in their shared frame untouched.

    `loaded` is a list of (mesh, fname, role) with role in {bit,ratchet,blade}.
    Returns a parallel list of (dx, dy, dz) translations.
    """
    import numpy as np

    offsets = [np.zeros(3) for _ in loaded]
    role_of = [role for _, _, role in loaded]
    blade_idx = [i for i, r in enumerate(role_of) if r == "blade"]
    ratchet_idx = [i for i, r in enumerate(role_of) if r == "ratchet"]
    bit_idx = [i for i, r in enumerate(role_of) if r == "bit"]

    # geometric fallback: if nothing is flagged a bit, a driver-like part is one
    # that towers well above the rest and is narrow (a protruding shaft)
    if not bit_idx and len(blade_idx) >= 2:
        zmax = {i: loaded[i][0].vertices[:, 2].max() for i in blade_idx}
        rmax = {i: np.linalg.norm(loaded[i][0].vertices[:, :2], axis=1).max() for i in blade_idx}
        gmax_r = max(rmax.values())
        for i in blade_idx:
            others = [zmax[j] for j in blade_idx if j != i]
            if others and zmax[i] > max(others) + 5.0 and rmax[i] < 0.5 * gmax_r:
                bit_idx = [i]
                blade_idx = [j for j in blade_idx if j != i]
                break

    if not blade_idx:
        return offsets  # no blade cluster to anchor the stack

    blade_v = np.concatenate([loaded[i][0].vertices for i in blade_idx])
    global_top = float(blade_v[:, 2].max())
    anchor_bottom = float(blade_v[:, 2].min())
    anchor_xy = blade_v[:, :2].mean(axis=0)

    # seat the ratchet (disk) top-to-bottom under the blade; it then anchors the bit
    for i in ratchet_idx:
        offsets[i] = _seat_top_below(loaded[i][0], anchor_bottom, anchor_xy)
    if ratchet_idx:
        rv = np.concatenate([loaded[i][0].vertices + offsets[i] for i in ratchet_idx])
        anchor_bottom = float(rv[:, 2].min())
        anchor_xy = rv[:, :2].mean(axis=0)

    # seat the bit (driver) by its ledge under the current anchor (ratchet if present, else blade)
    for i in bit_idx:
        offsets[i] = _seat_ledge_below(loaded[i][0], anchor_bottom, global_top, anchor_xy)
    return offsets


def export_glb(folder, out_path):
    """Load the combo's STL parts and export one GLB with per-part materials
    (steel = bright metallic, plastic = deterministic per-name color).
    Parts are reseated into a physical stack for the render (see
    _assemble_render_offsets) — this GLB is render-only and never feeds physics."""
    import trimesh
    import hashlib
    import colorsys
    import numpy as np

    parts = scan_folder(folder)
    loaded = []  # (mesh, fname, role) with material already applied
    for path, fname, mat, density, is_bit in parts:
        mesh = load_mesh(path)
        if mesh is None:
            continue
        if mat == "steel":
            base = [0.83, 0.85, 0.88, 1.0]
            metallic, rough = 0.95, 0.30
        elif mat == "aluminum":
            # visibly less mirror-like than steel, lighter and warmer
            base = [0.87, 0.86, 0.82, 1.0]
            metallic, rough = 0.85, 0.45
        else:
            hue = int(hashlib.sha256(fname.lower().encode()).hexdigest(), 16) % 360 / 360.0
            r, g, b = colorsys.hsv_to_rgb(hue, 0.55, 0.85)
            base = [r, g, b, 1.0]
            metallic, rough = 0.05, 0.55
        stem = os.path.splitext(fname)[0].lower()
        sticker = os.path.join(folder, f"{stem}_sticker.png")
        if os.path.exists(sticker):
            # artwork ride-along (Arc Designer chip sticker): planar-project
            # the PNG onto the part from above. Render-only, physics untouched.
            from PIL import Image
            v = mesh.vertices
            lo, hi = v[:, :2].min(axis=0), v[:, :2].max(axis=0)
            span = np.maximum(hi - lo, 1e-6)
            uv = (v[:, :2] - lo) / span
            mesh.visual = trimesh.visual.TextureVisuals(
                uv=uv, image=Image.open(sticker),
                material=trimesh.visual.material.PBRMaterial(
                    baseColorTexture=Image.open(sticker),
                    metallicFactor=0.05, roughnessFactor=0.55))
        else:
            mesh.visual = trimesh.visual.TextureVisuals(
                material=trimesh.visual.material.PBRMaterial(
                    baseColorFactor=base, metallicFactor=metallic, roughnessFactor=rough))
        # right any part exported lying on its edge so its spin axis is +Z
        _align_spin_axis_to_z(mesh)
        # stacking role: bit (bottom driver) / ratchet (middle) / blade (rest)
        if is_bit:
            role = "bit"
        elif "ratchet" in fname.lower():
            role = "ratchet"
        else:
            role = "blade"
        loaded.append((mesh, fname, role))
    if not loaded:
        raise ValueError(f"no loadable STL parts in {folder}")

    offsets = _assemble_render_offsets(loaded)
    meshes = []
    for (mesh, _, _), off in zip(loaded, offsets):
        if float(off[0]) or float(off[1]) or float(off[2]):
            mesh.apply_translation(off)
        meshes.append(mesh)
    trimesh.Scene(meshes).export(out_path)
    return out_path


def precompute(folder, out_path="props.json"):
    result = analyze_folder(folder)
    if result is None:
        print(f"ERROR: no STL files found in {folder}", file=sys.stderr)
        sys.exit(1)

    props = {
        "name": result["name"],
        "total_mass_g": round(result["total_mass"], 4),
        "I_spin": round(result["I_spin"], 2),
        "I_mid": round(result["I_mid"], 2),
        "I_tilt": round(result["I_tilt"], 2),
        "principal_axes": [[round(float(v), 8) for v in row]
                            for row in result["principal_axes"]],
        "com_height_ratio": round(result["com_height_ratio"], 6),
        "r_env": [round(float(v), 4) for v in result["r_env"]],
        "bit_tip": result["bit_tip"],
        "n_parts": result["n_parts"],
    }
    # tip contact geometry (optional: absent when no measurable bit mesh; the
    # sim falls back to TIP_*_DEFAULT constants in params.py)
    if result.get("tip_r_flat_mm") is not None:
        props["tip_r_flat_mm"] = round(result["tip_r_flat_mm"], 4)
        props["tip_r_curv_mm"] = round(result["tip_r_curv_mm"], 4)
    if result.get("mu_tip") is not None:
        props["mu_tip"] = result["mu_tip"]
    if result.get("tip_sharpness") is not None:
        props["tip_sharpness"] = round(result["tip_sharpness"], 4)
    if result.get("warnings"):
        props["warnings"] = result["warnings"]
        for w in result["warnings"]:
            print(f"  WARNING: {w}", file=sys.stderr)

    with open(out_path, "w") as f:
        json.dump(props, f, indent=2)

    print(f"precompute: wrote {out_path}")
    print(f"  name          : {props['name']}")
    print(f"  total_mass_g  : {props['total_mass_g']:.1f} g")
    print(f"  I_spin        : {props['I_spin']:.3e} g*mm^2")
    print(f"  I_mid         : {props['I_mid']:.3e} g*mm^2")
    print(f"  I_tilt        : {props['I_tilt']:.3e} g*mm^2")
    print(f"  com_height_ratio: {props['com_height_ratio']:.3f}")
    print(f"  bit_tip       : {props['bit_tip']}")
    print(f"  n_parts       : {props['n_parts']}")

    return props


def main():
    parser = argparse.ArgumentParser(description="STL combo folder -> props.json")
    parser.add_argument("folder", help="Path to combo folder containing STL parts")
    parser.add_argument("--out", default="props.json", help="Output path (default: props.json)")
    parser.add_argument("--glb", default=None, help="Also export a render GLB here")
    args = parser.parse_args()

    if not os.path.isdir(args.folder):
        print(f"ERROR: not a directory: {args.folder}", file=sys.stderr)
        sys.exit(1)

    precompute(args.folder, args.out)
    if args.glb:
        export_glb(args.folder, args.glb)
        print(f"  render glb    : {args.glb}")


if __name__ == "__main__":
    main()
