"""
Combo-aware geometry analysis for battling-top designs. This is the properties
analyzer: point it at one or more STL combo folders and it derives the physical
stats (mass, spin inertia, contact profile) that feed sim/precompute.py.

Usage:
  python sim/analyze.py <folder1> [<folder2> ...] [--out-plot path.png]

Scans each folder for STL parts, infers material from filename keywords,
combines into a single physics model using per-part density, and derives:
mass, I_spin, COM height ratio, r(theta) contact envelope, bit tip type.

Material inference: 'metal'/'steel'/etc in filename -> steel (7.85 g/mm^3),
else plastic (1.20 g/mm^3). Override per part with a combo.yaml sidecar later.
"""
import sys
import os
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DENSITIES = {"steel": 7.85e-3, "aluminum": 2.70e-3,
             "plastic": 1.20e-3}  # g/mm^3

NBINS = 360

# Contact-envelope band-limit (2026-07-06). The raw per-degree envelope takes
# the max vertex radius at ANY height with zero smoothing, so internal
# ribbing/spoke detail from the source CAD manufactures high-frequency "teeth"
# that the real silhouette doesn't have (measured: THE FIST reported 18 lobes
# for 4 scroll wings, Dran Buster 41+ for ~12 real features; PagodaCalm's
# genuine 8-tooth gear crown was already clean). Keeping circular harmonics
# 0..R_ENV_HARMONICS_MAX strips that noise while leaving a true up-to-24-lobe
# contour intact, and — because battle.py consumes this exact array for
# contact — bounds the contour's angular frequency content, which is what
# makes the collision integrator's required substep rotation a known quantity
# at any RPM instead of scaling with mesh noise. Chosen over moving-average /
# Gaussian smoothing (both erode the clean reference's roundness and give
# non-monotonic lobe counts vs window size) and over Z-band restriction
# (measured worse: fewer vertices per bin = a *more* jagged max).
R_ENV_HARMONICS_MAX = 24

METAL_KEYWORDS = {
    "metal", "steel", "iron", "brass", "copper",
}
# Aluminum is its own density class (2.70 g/cm³), NOT steel: an aluminum
# underlayer weighs 2.9x less than the same part in steel — the corpus'
# GlacierFrost measurement pass (2026-08-03) showed the aluminum choice alone
# is worth 4.9g vs plastic, i.e. it is a real tuning decision, and mapping
# alum tokens to steel (the pre-2026-08-04 behavior) overstated such parts'
# mass by ~2.9x. Density-true aluminum is required by Arc Designer's per-part
# material assignment (Phase-2 U3).
ALUMINUM_KEYWORDS = {"aluminum", "aluminium", "alum"}

BIT_TIP_MAP = {
    "mf": "flat", "metalflat": "flat", "flat": "flat", "xf": "flat",
    "mb": "ball", "metalball": "ball", "ball": "ball", "orb": "ball",
    "lowball": "ball", "boundball": "ball", "metalball_plastic": "ball",
    "point": "point", "needle": "point", "sharp": "point", "spike": "point",
    "lowneedle": "point", "freespike": "point",
    "rf": "rubber", "rubberflat": "rubber", "rubber": "rubber",
    # Quake keyword guesses (added 2026-07-13, Phase 3 of the tip-contact-
    # realism/vertical-DOF/quake-bit initiative) — pending verification
    # against real Beyblade-X community naming, not urgent (see MU_TIP_MAP
    # below for why).
    "quake": "quake", "vibrate": "quake", "wobble": "quake", "hop": "quake",
}

# Tip friction by class — derived from the local calibration corpus' 4-tier
# bit-Mu legend (n=36 cataloged bits), a checked-in derived number, not the
# data itself. "unknown" gets the mid tier via the geometric fallback below.
# quake defaults to flat's friction — the quake EFFECT (erratic hopping) is
# driven entirely by battle.py's tip_type=="quake" gated mechanism, not by
# an unusual raw mu_tip; not yet verified against real Beyblade-X community
# naming conventions (a pending verification, not a blocker — the mechanism
# is fully testable via synthetic bit_tip="quake" overrides with zero
# dependency on any real STL matching this keyword list).
MU_TIP_MAP = {"point": 0.11, "ball": 0.11, "flat": 0.135, "rubber": 0.20,
              "quake": 0.135}

# Tip-geometry measurement bands (mm above the bit's lowest point).
TIP_BAND_FLAT_MM = 0.35   # contact-patch band: flat cap radius
TIP_BAND_CURV_MM = 2.0    # sagitta band: local curvature radius
TIP_R_FLAT_CLAMP = (0.2, 4.5)
TIP_R_CURV_CLAMP = (0.2, 60.0)


def infer_material(filename):
    stem = os.path.splitext(filename)[0].lower()
    words = set(stem.replace("_", " ").replace("-", " ").split())
    if words & METAL_KEYWORDS:
        return "steel", DENSITIES["steel"]
    if words & ALUMINUM_KEYWORDS:
        return "aluminum", DENSITIES["aluminum"]
    return "plastic", DENSITIES["plastic"]


def infer_bit_tip(filename):
    stem = os.path.splitext(filename)[0].lower()
    for word in stem.replace("_", " ").replace("-", " ").split():
        if word in BIT_TIP_MAP:
            return BIT_TIP_MAP[word]
    return "unknown"


def load_mesh(path):
    try:
        m = trimesh.load(path, force="mesh")
        if not m.is_watertight:
            m.fill_holes()
        return m
    except Exception as e:
        print(f"  warn: could not load {os.path.basename(path)}: {e}")
        return None


def scan_folder(folder):
    """Return list of (path, fname, material, density, is_bit)."""
    parts = []
    for root, dirs, files in os.walk(folder):
        dirs[:] = sorted(d for d in dirs if not d.startswith("."))
        for fname in sorted(files):
            if fname.startswith("."):
                continue
            ext = os.path.splitext(fname)[1].lower()
            if ext != ".stl":
                continue  # STL only; skip .stp to avoid double-counting
            path = os.path.join(root, fname)
            mat, density = infer_material(fname)
            rel = os.path.relpath(root, folder).lower()
            is_bit = "bit" in rel or "bit" in fname.lower()
            parts.append((path, fname, mat, density, is_bit))
    return parts


def combined_inertia(mesh_density_pairs):
    """
    Combine inertia tensors across parts with different densities.
    Uses parallel axis theorem to shift each part's inertia to the combined COM.
    Returns: (total_mass g, combined_COM mm[3], I_combined g*mm^2 [3x3])
    """
    total_mass = 0.0
    weighted_com = np.zeros(3)
    for mesh, density in mesh_density_pairs:
        m = mesh.volume * density
        total_mass += m
        weighted_com += m * mesh.center_mass
    if total_mass == 0:
        return 0.0, np.zeros(3), np.zeros((3, 3))

    com = weighted_com / total_mass
    I = np.zeros((3, 3))
    for mesh, density in mesh_density_pairs:
        m = mesh.volume * density
        # trimesh moment_inertia = geometric second moment (density=1); scale by density
        I_part = mesh.moment_inertia * density  # g*mm^2 about part's own COM
        d = mesh.center_mass - com
        I_shift = m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))  # parallel axis
        I += I_part + I_shift
    return total_mass, com, I


def spin_axis_from_inertia(I):
    """For a disk-like top: spin axis = eigenvector of max principal moment.

    Returns (axis, w, V): axis = V[:,2] (max-moment eigenvector, unchanged
    convention), w = all three eigenvalues ascending, V = the full 3x3
    eigenvector matrix (columns = principal axes in CAD/assembly frame,
    ascending order) — the true principal-inertia frame, needed by the
    rigid-body integrator's Euler's-equations torque terms.

    eigh's per-column sign is arbitrary, so V is a proper rotation (det=+1)
    only by chance (~50/50 per input) — confirmed to flip on real designs
    (THE FIST comes back det=-1). A reflection silently mirrors body-frame
    cross products (torque, angular momentum) for whichever design draws the
    wrong sign. Flip the MIN-moment column (V[:,0], not otherwise consumed
    anywhere — axis stays V[:,2] unchanged, so r_env/existing derived stats
    are untouched) to force det(V)=+1 whenever eigh hands back a reflection."""
    w, V = np.linalg.eigh(I)  # ascending eigenvalues
    if np.linalg.det(V) < 0:
        V = V.copy()
        V[:, 0] *= -1.0
    return V[:, 2], w, V        # max moment axis, all moments, full frame


def band_limit_envelope(r_env, h_max=None):
    """Keep circular harmonics 0..h_max of a closed 360-bin contour (see
    R_ENV_HARMONICS_MAX above). Applied before the roundness/lobes stats AND
    before r_env is saved to props.json — battle.py's contact must consume
    the same de-noised contour, not just the printed numbers."""
    if h_max is None:
        h_max = R_ENV_HARMONICS_MAX
    F = np.fft.rfft(r_env)
    F[h_max + 1:] = 0.0
    return np.fft.irfft(F, n=len(r_env))


def r_theta_envelope(meshes, com, axis):
    """Band-limited max radius per angle bin, perpendicular to the spin axis."""
    ref = np.array([1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.array([0.0, 1, 0])
    e1 = np.cross(axis, ref); e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)

    r_env = np.zeros(NBINS)
    for mesh in meshes:
        v = mesh.vertices - com
        rad = np.sqrt((v @ e1) ** 2 + (v @ e2) ** 2)
        th = np.arctan2(v @ e2, v @ e1)
        bins = ((th + np.pi) / (2 * np.pi) * NBINS).astype(int) % NBINS
        np.maximum.at(r_env, bins, rad)

    if (r_env == 0).any():
        good = r_env > 0
        x = np.arange(NBINS)
        r_env = np.interp(x, x[good], r_env[good])
    return band_limit_envelope(r_env)


def tip_metrics(bit_meshes):
    """Measure the bit tip's contact geometry from the bit mesh itself.

    Convention (same as precompute's render stack): a bit is modeled tip-down —
    tip (narrow, min z) -> ledge/flange -> insertion shaft. Measurements are
    local to the bit mesh (bands above its own lowest point, radii about the
    tip band's own XY center), so they hold in both shared-origin and
    print-bed-native part frames — this is a per-part *measurement*, not
    per-part alignment (which stays forbidden).

    Returns (tip_r_flat_mm, tip_r_curv_mm, sharpness) or (None, None, None)
    when no trustworthy measurement exists (no bit / sideways export).

      tip_r_flat_mm — max radial extent of vertices within TIP_BAND_FLAT_MM of
                      the lowest point: the contact-patch radius a flat rides on.
      tip_r_curv_mm — curvature radius by sagitta fit over TIP_BAND_CURV_MM:
                      r_curv = (r_h^2 + h^2) / (2h). Ball tips ~ ball radius,
                      needles ~0.5-1.5, flat/flared tips large.
      sharpness     — tip_r_flat / r(curv band); <0.3 reads as a sharp tip.
    """
    if not bit_meshes:
        return None, None, None
    # multiple bit parts: measure the tip-most one (lowest z attained)
    mesh = min(bit_meshes, key=lambda m: float(m.vertices[:, 2].min()))

    # sideways-export guard: the bit's own symmetry axis (odd-one-out principal
    # moment) must be near +Z, else the z-band measurement would read garbage.
    try:
        w, V = np.linalg.eigh(mesh.moment_inertia)
        axis = V[:, 2] if (w[2] - w[1]) >= (w[1] - w[0]) else V[:, 0]
        axis = axis / max(np.linalg.norm(axis), 1e-12)
        if abs(axis[2]) < 0.866:  # >30 degrees off +Z
            return None, None, None
    except Exception:
        return None, None, None

    v = mesh.vertices
    z = v[:, 2] - v[:, 2].min()
    low = v[z < max(3.0, TIP_BAND_CURV_MM)]
    cx, cy = np.median(low[:, 0]), np.median(low[:, 1])
    r = np.hypot(v[:, 0] - cx, v[:, 1] - cy)

    def rmax_below(h):
        sel = z <= h
        return float(r[sel].max()) if sel.any() else 0.0

    r_flat = rmax_below(TIP_BAND_FLAT_MM)
    r_h = rmax_below(TIP_BAND_CURV_MM)
    h = TIP_BAND_CURV_MM
    r_curv = (r_h * r_h + h * h) / (2.0 * h)
    sharpness = r_flat / max(r_h, 1e-9)

    r_flat = float(np.clip(r_flat, *TIP_R_FLAT_CLAMP))
    r_curv = float(np.clip(r_curv, *TIP_R_CURV_CLAMP))
    if not (np.isfinite(r_flat) and np.isfinite(r_curv)):
        return None, None, None
    return r_flat, r_curv, float(sharpness)


def analyze_folder(folder):
    part_specs = scan_folder(folder)
    if not part_specs:
        print(f"  no STL files found in {folder}")
        return None

    loaded = []
    bit_tip = "unknown"

    for path, fname, mat, density, is_bit in part_specs:
        mesh = load_mesh(path)
        if mesh is None:
            continue
        loaded.append((fname, mat, density, mesh, is_bit))
        if is_bit:
            t = infer_bit_tip(fname)
            if t != "unknown":
                bit_tip = t

    if not loaded:
        return None

    mesh_density_pairs = [(m, d) for _, _, d, m, _ in loaded]
    total_mass, com, I = combined_inertia(mesh_density_pairs)
    axis, moments, principal_axes = spin_axis_from_inertia(I)
    I_spin, I_mid, I_tilt = moments[2], moments[1], moments[0]

    meshes = [m for _, _, _, m, _ in loaded]
    r_env = r_theta_envelope(meshes, com, axis)
    r_mean, r_std = r_env.mean(), r_env.std()
    roundness = r_std / r_mean if r_mean > 0 else 0
    above = r_env > (r_mean + 0.5 * r_std)
    lobes = int(np.sum(above & ~np.roll(above, 1)))

    all_v = np.concatenate([m.vertices for m in meshes])
    z = (all_v - com) @ axis
    height = z.max() - z.min()
    max_r = r_env.max()
    com_ht = -z.min() / max_r if max_r > 0 else 0

    # sanity: report each part's COM offset along spin axis
    # distinct Z values = shared CAD origin (correct); all ~0 = individually centered (bad)
    part_com_z = [(f, float((m.center_mass - com) @ axis)) for f, _, _, m, _ in loaded]

    # validation: a part whose XY-COM sits far off the spin axis (relative to
    # its own size) is almost certainly print-layout exported (parts laid out
    # side by side, not assembled at a shared origin). We deliberately do NOT
    # auto-align (CLAUDE.md invariant: no per-part alignment logic) — flag it
    # so loaders can reject/warn instead of simulating a garbage contour.
    warnings = []
    for f, _, _, m, _ in loaded:
        d = m.center_mass - com
        radial = d - (d @ axis) * axis
        off = float(np.linalg.norm(radial))
        ext = m.vertices - m.center_mass
        part_r = float(np.sqrt(((ext - (ext @ axis)[:, None] * axis) ** 2).sum(axis=1)).max())
        if part_r > 0 and off > 0.75 * part_r:
            warnings.append(
                f"part '{f}' XY-COM is {off:.1f}mm off the spin axis "
                f"(part radius {part_r:.1f}mm) — likely print-layout export, "
                f"combo does not share a CAD origin")

    # tip contact geometry (drives the bit-tip Coulomb drive in battle.py) —
    # measured from the bit mesh, never authored. Missing/sideways bit -> None
    # fields; the sim applies documented defaults so an unknown bit still moves.
    bit_meshes = [m for _, _, _, m, is_b in loaded if is_b]
    tip_r_flat, tip_r_curv, tip_sharpness = tip_metrics(bit_meshes)
    mu_tip = None
    if bit_tip in MU_TIP_MAP:
        mu_tip = MU_TIP_MAP[bit_tip]
    elif tip_sharpness is not None:
        # keyword-less bit: classify by measured sharpness
        mu_tip = MU_TIP_MAP["point"] if tip_sharpness < 0.3 else MU_TIP_MAP["flat"]
    if bit_meshes and tip_r_flat is None:
        warnings.append(
            "bit mesh present but tip geometry unmeasurable (sideways export "
            "or degenerate mesh) — sim will use default tip constants")

    # validation: derived numbers must be finite — garbage geometry must fail
    # loudly, never silently feed the sim
    for label, val in (("total_mass", total_mass), ("I_spin", I_spin),
                       ("I_mid", I_mid), ("I_tilt", I_tilt),
                       ("com_height_ratio", com_ht)):
        if not np.isfinite(val):
            raise ValueError(f"{os.path.basename(folder)}: non-finite {label} "
                             f"derived from geometry")
    if not np.all(np.isfinite(r_env)):
        raise ValueError(f"{os.path.basename(folder)}: non-finite r_env contour")
    if not np.all(np.isfinite(principal_axes)):
        raise ValueError(f"{os.path.basename(folder)}: non-finite principal_axes "
                         f"derived from geometry")

    return dict(
        name=os.path.basename(folder.rstrip("/")),
        parts=[(f, mat) for f, mat, _, _, _ in loaded],
        part_com_z=part_com_z,
        total_mass=total_mass,
        I_spin=I_spin,
        I_mid=I_mid,
        I_tilt=I_tilt,
        principal_axes=principal_axes.tolist(),
        max_r=max_r,
        height=height,
        com_height_ratio=com_ht,
        r_env=r_env,
        r_mean=r_mean,
        r_std=r_std,
        roundness=roundness,
        lobes=lobes,
        bit_tip=bit_tip,
        tip_r_flat_mm=tip_r_flat,
        tip_r_curv_mm=tip_r_curv,
        tip_sharpness=tip_sharpness,
        mu_tip=mu_tip,
        n_parts=len(loaded),
        warnings=warnings,
    )


def fmt(d):
    parts_str = "\n".join(f"    {f} [{mat}]" for f, mat in d["parts"])
    if d.get("tip_r_flat_mm") is not None:
        tip_geom = (f"  (r_flat={d['tip_r_flat_mm']:.2f}mm "
                    f"r_curv={d['tip_r_curv_mm']:.1f}mm mu={d['mu_tip']:.3f})")
    else:
        tip_geom = "  (tip geometry: defaults)"
    coms_str = "\n".join(
        f"    {f}: z_offset={z:+.1f}mm" for f, z in d["part_com_z"]
    )
    coord_note = (
        f"\n  [part COM offsets along spin axis - distinct values = shared origin (good);\n"
        f"   all near 0 = individually centered (assembly likely wrong)]\n"
        f"{coms_str}"
    )
    return (
        f"\n=== {d['name']} ({d['n_parts']} parts) ===\n"
        f"  parts:\n{parts_str}\n"
        f"  bit tip ................ {d['bit_tip']}{tip_geom}\n"
        f"  total mass ............. {d['total_mass']:.1f} g\n"
        f"  I_spin (stamina) ....... {d['I_spin']:.3e} g*mm^2   <- higher = spins longer / harder to push out\n"
        f"  I_mid .................. {d['I_mid']:.3e} g*mm^2\n"
        f"  I_tilt (anti-topple) ... {d['I_tilt']:.3e} g*mm^2\n"
        f"  max radius ............. {d['max_r']:.1f} mm\n"
        f"  height ................. {d['height']:.1f} mm\n"
        f"  COM height ratio ....... {d['com_height_ratio']:.3f}        <- low=stable/grounded, high=tippy\n"
        f"  r(theta) roundness ..... {d['roundness']:.3f}       <- 0=circle (defender), high=spiky (attacker)\n"
        f"  contact lobes .......... {d['lobes']}\n"
        f"{coord_note}"
    )


def main(folders, out_plot="contact_profiles.png"):
    results = [analyze_folder(f) for f in folders]
    results = [r for r in results if r is not None]
    if not results:
        print("no results")
        return

    for r in results:
        print(fmt(r))

    fig, axs = plt.subplots(1, len(results), subplot_kw={"projection": "polar"},
                            figsize=(6 * len(results), 6))
    if len(results) == 1:
        axs = [axs]
    for ax, d in zip(axs, results):
        ang = np.linspace(0, 2 * np.pi, NBINS, endpoint=False)
        r = d["r_env"]
        ax.plot(np.append(ang, ang[0]), np.append(r, r[0]), lw=1.5)
        ax.fill(np.append(ang, ang[0]), np.append(r, r[0]), alpha=0.25)
        ax.set_title(
            f"{d['name']}\n{d['total_mass']:.1f}g  roundness={d['roundness']:.3f}  lobes={d['lobes']}\n"
            f"I_spin={d['I_spin']:.2e}  bit={d['bit_tip']}",
            fontsize=9
        )
    plt.tight_layout()
    plt.savefig(out_plot, dpi=110)
    print(f"\nsaved contact-profile plot -> {out_plot}")


if __name__ == "__main__":
    argv = [a for a in sys.argv[1:] if a != "--out-plot"]
    out_plot = "contact_profiles.png"
    if "--out-plot" in sys.argv:
        i = sys.argv.index("--out-plot")
        out_plot = sys.argv[i + 1]
        argv = [a for a in argv if a != out_plot]
    if not argv:
        print("usage: python sim/analyze.py <folder1> [<folder2> ...] [--out-plot path.png]")
        sys.exit(1)
    main(argv, out_plot)
