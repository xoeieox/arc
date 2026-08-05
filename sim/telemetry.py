"""sim/telemetry.py — headless behavior telemetry for battle/match trajectories.

Turns a trajectory JSON (from battle.py or match.py) into plottable *tells*
about what each top actually did in the bowl — so headless physics iteration
can see movement patterns and events numerically, without screenshots or
eyeballing a render.

It answers the questions a playtester asks out loud:
  - Did the top travel and keep circling, or drift once and park?
  - How much of its life was spent near-motionless ("parked")?
  - Did it ever really interact with the stadium wall, or ignore it?
  - Where (radially) did it spend its time — riding the rim, or piled at center?
  - When did collisions / wall strikes happen (event timeline)?

None of this is authored behavior — it's read straight off the emitted steps
(t, x, y, vx, vy, spin, lean) plus the collision / wall_strike event lists.

Usage:
    python sim/telemetry.py <trajectory-or-match.json>
        [--out summary.json] [--png plot.png] [--park-speed 30] [--quiet]

Consumes both schemas: a raw battle.py trajectory (top-level `steps`) or a
match.py match.json (nested under `trajectory`).
"""
import sys
import os
import json
import math
import types
import argparse

PARK_SPEED_DEFAULT = 8.0    # mm/s: below this a top is "not really going
                            # anywhere". Re-anchored 30 -> 8 (Phase B,
                            # 2026-07-19): 30 was calibrated to the retired
                            # drive channel's pumped speeds; under the
                            # unified contact model healthy mid-life wander
                            # runs 12-30 mm/s, and a top holding 15 mm/s is
                            # visibly moving, not parked.


def _trajectory(doc):
    """Accept either a battle trajectory or a match.json wrapper."""
    if "steps" in doc:
        return doc
    if "trajectory" in doc and "steps" in doc["trajectory"]:
        return doc["trajectory"]
    raise ValueError("no 'steps' found — not a battle/match trajectory JSON")


def _series_by_body(traj):
    """Split interleaved steps into per-body time-ordered lists."""
    out = {}
    for s in traj["steps"]:
        out.setdefault(s["body_id"], []).append(s)
    return out


def _sparkline(vals):
    """Compact unicode sparkline over a numeric series (auto-scaled)."""
    if not vals:
        return ""
    blocks = "▁▂▃▄▅▆▇█"
    lo, hi = min(vals), max(vals)
    span = hi - lo
    if span < 1e-12:
        return blocks[0] * len(vals)
    return "".join(blocks[min(len(blocks) - 1,
                              int((v - lo) / span * len(blocks)))] for v in vals)


def _downsample(vals, width):
    """Bucket-average a series down to `width` points for a fixed-width plot."""
    if len(vals) <= width:
        return vals
    out, n = [], len(vals)
    for i in range(width):
        a = i * n // width
        b = max(a + 1, (i + 1) * n // width)
        chunk = vals[a:b]
        out.append(sum(chunk) / len(chunk))
    return out


def _effective_geometry(arena):
    """Radial-equivalent (R_bowl, R_out) for occupancy banding/plotting.
    Box stadium has no radial geometry — approximate with the min half-extent
    as the nominal wall-zone radius (exact for a square box, an honest
    approximation for a rectangular one: occupancy bands and wall-zone-time
    read as rough tells here, not exact geometry)."""
    if arena.get("shape") == "box":
        hx = arena.get("box_half_x_mm", 260.0)
        hy = arena.get("box_half_y_mm", 170.0)
        margin = arena.get("box_out_margin_mm", 20.0)
        r_bowl = min(hx, hy)
        return r_bowl, r_bowl + margin
    return arena.get("R_bowl_mm", 80.0), arena.get("R_out_mm", 110.0)


def mech_energy(step, body_meta, arena, params_g=9806.65):
    """Total mechanical energy (rotational + translational + gravitational
    PE on the dish surface) for one trajectory step — the shared ground
    truth used by every energy-honesty gate (score_stadium.py, score_solo.py,
    and any future score_*.py that needs one), so there's exactly one place
    that knows the rigid-body engine's KE formula instead of each gate
    re-deriving it independently (the old scalar-spin formula was
    reimplemented 2-3 times across gates before this consolidation).

    Rotational KE uses the full principal-moment triple (body_meta["I_diag"])
    and both angular-velocity components the trajectory carries — "spin"
    (the body-frame Z/nominal-spin-axis component) plus "wx"/"wy" (the
    transverse/nutation components) — instead of the old 0.5*I_spin*spin^2,
    which silently dropped all nutation kinetic energy. Falls back to the
    old scalar approximation for older trajectories that only carry "spin"
    (e.g. hermetic gate fixtures built by hand) so this stays a drop-in
    replacement rather than a hard schema requirement.

    Vertical (airtime) terms added atomically with Phase 2's substep-loop
    change (2026-07-13): world height = dish_height(r) + step["z"] (z is
    LOCAL-RELATIVE height above the dish surface at the body's x,y — see
    battle.py's Body.z docstring), and vertical KE is 0.5*m*vz^2. Falls back
    to z=0/vz=0 for older trajectories predating these fields, so a grounded
    body (z always exactly 0) is numerically unaffected."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import battle
    r = math.hypot(step["x"], step["y"])
    fake = types.SimpleNamespace(
        R_BOWL_MM=arena.get("R_bowl_mm", 80.0),
        BOWL_WALL_SLOPE=arena.get("bowl_wall_slope", 0.9),
        BOWL_PROFILE_EXP=arena.get("bowl_profile_exp", 3.0),
        WALL_LEDGE_SLOPE=arena.get("wall_ledge_slope", 0.15),
        STADIUM_SHAPE=arena.get("shape", "bowl"))
    z_rel = step.get("z", 0.0)
    z = battle.dish_height(r, fake) + z_rel
    m = body_meta["total_mass_g"]

    I_diag = body_meta.get("I_diag")
    wx, wy = step.get("wx", 0.0), step.get("wy", 0.0)
    if I_diag is not None:
        I1, I2, I3 = I_diag
        rot_ke = 0.5 * (I1 * wx * wx + I2 * wy * wy + I3 * step["spin"] ** 2)
    else:
        rot_ke = 0.5 * body_meta["I_spin"] * step["spin"] ** 2

    vz = step.get("vz", 0.0)
    trans_ke = 0.5 * m * (step["vx"] ** 2 + step["vy"] ** 2 + vz * vz)

    # Lean-dependent COM height (Phase B, 2026-07-19): under the unified
    # tip-contact model lean swings widely (a flat tip rides its rim at
    # ~0.35 rad), and the COM's height above the tip contact varies with
    # lean — tipcontact.py's piecewise facet/cap h(theta). Without this
    # term, righting (lean dropping) reads as a 10%+ per-step energy RISE
    # (PE silently converting to KE). Falls back to 0 for trajectories
    # predating the com_h_mm metadata (old fixtures), matching their old
    # constant-height accounting.
    com_h = body_meta.get("com_h_mm")
    if com_h is not None:
        lean = step.get("lean", 0.0)
        r_flat = body_meta.get("tip_r_flat_mm", 0.0)
        r_curv = max(body_meta.get("tip_r_curv_mm", 1e-9), 1e-9)
        alpha_f = math.asin(min(max(r_flat / r_curv, 0.0), 1.0))
        if lean < alpha_f:
            h_lean = com_h * math.cos(lean) + r_flat * math.sin(lean)
        else:
            cz = r_curv * math.cos(alpha_f) - com_h
            h_lean = r_curv - cz * math.cos(lean)
        z += h_lean - com_h   # relative to the upright resting height

    return rot_ke + trans_ke + m * params_g * z


def rosette(alive, r_floor=5.0, min_gap=5):
    """The "flower" tell: does the path trace petals, or just a circle?

    Owner acceptance measure (2026-08-05 playtest): an attack-type bit like a
    flat "will rise up from the bowl and descend again in a sort of
    triquetra/trinity-knot-like shape". That is a ROSETTE — the radius
    oscillates between apoapsis and periapsis while the azimuth advances, so
    consecutive apoapses are separated by less than a full turn and the path
    closes into petals. It is a strong tell precisely because three different
    wrong behaviours all fail it in different ways:

      * a top pinned against the arena wall traces a CIRCLE — apoapses exist
        but `excursion` ~ 1.0 (measured 1.01 with the slope-relative contact
        frame on: the tip's wheel drive pumps until the wall stops it)
      * a top parked in the pocket has no apoapses at all
      * a top spiralling straight in has apoapses with `excursion` ~ 1.0 and
        a monotonically shrinking radius

    Returns petals (360/advance), the median azimuth advance between
    apoapses in degrees, the median apoapsis/periapsis ratio, and the apoapsis
    count. `petals` is only meaningful when `excursion` is genuinely > 1 —
    read them together.
    """
    if len(alive) < 8:
        return {"petals": 0.0, "apo_advance_deg": 0.0, "excursion": 1.0,
                "n_apoapses": 0}
    rs = [math.hypot(s["x"], s["y"]) for s in alive]
    # unwrapped azimuth, so an advance can exceed a full turn
    un, acc, prev = [0.0], 0.0, math.atan2(alive[0]["y"], alive[0]["x"])
    for s in alive[1:]:
        th = math.atan2(s["y"], s["x"])
        d = (th - prev + math.pi) % (2 * math.pi) - math.pi
        acc += d
        prev = th
        un.append(acc)

    apo = []
    for i in range(2, len(rs) - 2):
        if (rs[i] >= rs[i - 1] and rs[i] >= rs[i - 2]
                and rs[i] > rs[i + 1] and rs[i] > rs[i + 2]
                and rs[i] >= r_floor and (not apo or i - apo[-1] > min_gap)):
            apo.append(i)
    if len(apo) < 2:
        return {"petals": 0.0, "apo_advance_deg": 0.0, "excursion": 1.0,
                "n_apoapses": len(apo)}

    advs, excs = [], []
    for k in range(1, len(apo)):
        i0, i1 = apo[k - 1], apo[k]
        advs.append(abs(math.degrees(un[i1] - un[i0])))
        excs.append(rs[i1] / max(min(rs[i0:i1 + 1]), 1e-6))
    advs.sort()
    excs.sort()
    adv = advs[len(advs) // 2]
    exc = excs[len(excs) // 2]
    return {"petals": round(360.0 / adv, 2) if adv > 1e-6 else 0.0,
            "apo_advance_deg": round(adv, 1),
            "excursion": round(exc, 3),
            "n_apoapses": len(apo)}


def analyze_body(body_id, steps, arena, dt, park_speed):
    """Derive the behavior tells for one body over its alive lifetime."""
    R_bowl, R_out = _effective_geometry(arena)

    # restrict to the alive span (parking after death is meaningless)
    alive = [s for s in steps if s.get("alive", True)]
    if not alive:
        alive = steps[:1]
    t0, t1 = alive[0]["t"], alive[-1]["t"]
    life = max(t1 - t0, 1e-9)

    ts = [s["t"] for s in alive]
    rs = [math.hypot(s["x"], s["y"]) for s in alive]
    speeds = [math.hypot(s["vx"], s["vy"]) for s in alive]
    drv = [math.hypot(s.get("vdx", 0.0), s.get("vdy", 0.0)) for s in alive]
    spins = [abs(s["spin"]) for s in alive]

    # parked fraction: share of alive time under the "going nowhere" speed
    parked = sum(1 for v in speeds if v < park_speed) / len(speeds)

    # settle time: first t after which it never again exceeds park_speed
    settle_t = None
    for i in range(len(speeds)):
        if all(v < park_speed for v in speeds[i:]):
            settle_t = ts[i]
            break

    # angular sweep about the bowl center -> revolutions (circling tell)
    revs = 0.0
    prev = None
    for s in alive:
        if math.hypot(s["x"], s["y"]) < 3.0:   # too near center: angle is noise
            prev = None
            continue
        th = math.atan2(s["y"], s["x"])
        if prev is not None:
            d = (th - prev + math.pi) % (2 * math.pi) - math.pi
            revs += abs(d)
        prev = th
    revs /= 2 * math.pi

    # radial occupancy: time-share in each band (parking piles up near 0)
    bands = [(0, 20), (20, 40), (40, 60), (60, R_bowl), (R_bowl, R_out)]
    occ = []
    for lo, hi in bands:
        frac = sum(1 for r in rs if lo <= r < hi) / len(rs)
        occ.append((lo, hi, frac))
    # time in the wall zone (stadium actually being ridden)
    wall_frac = sum(1 for r in rs if r >= R_bowl) / len(rs)

    # path length actually travelled vs. a straight drift (mobility)
    path_mm = sum(math.hypot(alive[i]["x"] - alive[i-1]["x"],
                             alive[i]["y"] - alive[i-1]["y"])
                  for i in range(1, len(alive)))

    return {
        "body_id": body_id,
        "name": None,  # filled by caller from bodies map
        "t_birth": round(t0, 3),
        "t_death": round(t1, 3),
        "lifetime_s": round(life, 3),
        "parked_fraction": round(parked, 3),
        "settle_time_s": round(settle_t, 3) if settle_t is not None else None,
        "revolutions_about_center": round(revs, 2),
        "path_length_mm": round(path_mm, 1),
        "mean_radius_mm": round(sum(rs) / len(rs), 1),
        "max_radius_mm": round(max(rs), 1),
        "wall_zone_time_fraction": round(wall_frac, 3),
        "radial_occupancy": [
            {"band_mm": [lo, round(hi, 1)], "time_fraction": round(f, 3)}
            for lo, hi, f in occ
        ],
        "final_speed_mm_s": round(speeds[-1], 1),
        "peak_speed_mm_s": round(max(speeds), 1),
        "rosette": rosette(alive),
        "_series": {"t": ts, "r": rs, "speed": speeds, "drive": drv, "spin": spins},
    }


def classify(tell):
    """One-line verdict on the movement pattern."""
    if tell["parked_fraction"] >= 0.6:
        return ("PARKED", f"{int(tell['parked_fraction']*100)}% of life under park "
                f"speed; {tell['revolutions_about_center']:.1f} rev about center")
    if tell["revolutions_about_center"] >= 3 and tell["wall_zone_time_fraction"] >= 0.1:
        return ("ORBITING", f"{tell['revolutions_about_center']:.1f} rev, "
                f"{int(tell['wall_zone_time_fraction']*100)}% on the rim")
    if tell["revolutions_about_center"] >= 3:
        return ("CIRCLING (inner)", f"{tell['revolutions_about_center']:.1f} rev but "
                f"only {int(tell['wall_zone_time_fraction']*100)}% near the wall")
    return ("DRIFTING", f"{tell['revolutions_about_center']:.1f} rev, "
            f"settles at r={tell['mean_radius_mm']:.0f}mm")


def event_timeline(traj):
    """Merge collisions + wall strikes into one time-sorted list."""
    evs = []
    for c in traj.get("collisions", []):
        evs.append((c["t"], "collision",
                    f"bodies {'+'.join(c['bodies'])} J={c.get('impulse','?')}"))
    for w in traj.get("wall_strikes", []):
        evs.append((w["t"], "wall_strike",
                    f"{w['body_id']} v_in={w.get('v_r_in','?')} "
                    f"scrub={w.get('spin_scrub','?')}"))
    return sorted(evs, key=lambda e: e[0])


def render_report(traj, park_speed):
    tells = []
    series = _series_by_body(traj)
    bodies = traj.get("bodies", {})
    arena = traj.get("arena", {})
    dt = traj.get("dt", 0.004)
    for bid, steps in series.items():
        t = analyze_body(bid, steps, arena, dt, park_speed)
        t["name"] = bodies.get(bid, {}).get("name", bid)
        tells.append(t)

    lines = []
    R_bowl, R_out = _effective_geometry(arena)
    shape_note = " (box stadium: radii below are a nominal approximation)" \
        if arena.get("shape") == "box" else ""
    lines.append(f"arena: R_bowl={R_bowl}mm  R_out={R_out}mm  "
                 f"park_speed<{park_speed}mm/s{shape_note}")
    lines.append("")
    for t in tells:
        verdict, why = classify(t)
        lines.append(f"── {t['body_id']} ({t['name']}) ──  [{verdict}]  {why}")
        lines.append(f"   life {t['lifetime_s']}s | parked {int(t['parked_fraction']*100)}%"
                     f" | settled@ {t['settle_time_s']}s | revs {t['revolutions_about_center']}"
                     f" | path {t['path_length_mm']}mm")
        lines.append(f"   radius: mean {t['mean_radius_mm']}mm max {t['max_radius_mm']}mm"
                     f" | wall-zone {int(t['wall_zone_time_fraction']*100)}% of life")
        ro = t["rosette"]
        lines.append(f"   rosette: {ro['petals']} petals, advance "
                     f"{ro['apo_advance_deg']}deg, excursion {ro['excursion']}x"
                     f" over {ro['n_apoapses']} apoapses"
                     f"  ({'FLOWER' if ro['excursion'] >= 1.25 and ro['petals'] >= 2 else 'no flower'})")
        sr = _downsample(t["_series"]["r"], 60)
        sv = _downsample(t["_series"]["speed"], 60)
        lines.append(f"   r(t)     {_sparkline(sr)}  0→{t['lifetime_s']}s")
        lines.append(f"   speed(t) {_sparkline(sv)}  peak {t['peak_speed_mm_s']} → "
                     f"final {t['final_speed_mm_s']} mm/s")
        occ = "  ".join(f"{lo}-{int(hi)}:{int(f*100)}%"
                        for lo, hi, f in
                        [(b["band_mm"][0], b["band_mm"][1], b["time_fraction"])
                         for b in t["radial_occupancy"]])
        lines.append(f"   radial occupancy: {occ}")
        lines.append("")

    evs = event_timeline(traj)
    lines.append(f"events: {len(evs)} total "
                 f"({sum(1 for e in evs if e[1]=='collision')} collisions, "
                 f"{sum(1 for e in evs if e[1]=='wall_strike')} wall strikes)")
    for t_ev, kind, desc in evs[:12]:
        lines.append(f"   {t_ev:7.3f}s  {kind:12s} {desc}")
    if len(evs) > 12:
        lines.append(f"   … {len(evs) - 12} more")

    summary = {
        "arena": arena,
        "park_speed_mm_s": park_speed,
        "bodies": [{k: v for k, v in t.items() if k != "_series"} for t in tells],
        "verdicts": {t["body_id"]: classify(t)[0] for t in tells},
        "events": [{"t": e[0], "kind": e[1], "desc": e[2]} for e in evs],
    }
    return "\n".join(lines), summary, tells


def write_png(tells, arena, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as e:
        print(f"(png skipped: matplotlib unavailable — {e})", file=sys.stderr)
        return False
    R_bowl, R_out = _effective_geometry(arena)
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.6))
    for t in tells:
        s = t["_series"]
        lbl = f"{t['body_id']} ({t['name']})"
        ax[0].plot(s["t"], s["r"], label=lbl, lw=1)
        ax[1].plot(s["t"], s["speed"], label=lbl, lw=1)
    ax[0].axhline(R_bowl, ls="--", c="gray", lw=0.8)
    ax[0].axhline(R_out, ls=":", c="red", lw=0.8)
    ax[0].set_title("radius from center vs time"); ax[0].set_xlabel("s"); ax[0].set_ylabel("mm")
    ax[0].legend(fontsize=8)
    ax[1].axhline(PARK_SPEED_DEFAULT, ls="--", c="gray", lw=0.8)
    ax[1].set_title("speed vs time"); ax[1].set_xlabel("s"); ax[1].set_ylabel("mm/s")
    ax[1].legend(fontsize=8)
    # third panel: radial occupancy bars
    for i, t in enumerate(tells):
        bands = [b["band_mm"] for b in t["radial_occupancy"]]
        fracs = [b["time_fraction"] for b in t["radial_occupancy"]]
        centers = [(lo + hi) / 2 for lo, hi in bands]
        ax[2].bar([c + i * 4 for c in centers], fracs, width=8, alpha=0.6,
                  label=f"{t['body_id']}")
    ax[2].axvline(R_bowl, ls="--", c="gray", lw=0.8)
    ax[2].set_title("radial occupancy (time share)"); ax[2].set_xlabel("radius mm")
    ax[2].set_ylabel("fraction of life"); ax[2].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"telemetry: wrote plot {path}")
    return True


def main():
    ap = argparse.ArgumentParser(description="Behavior telemetry for a battle/match trajectory")
    ap.add_argument("trajectory", help="battle.json or match.json")
    ap.add_argument("--out", default=None, help="write machine summary JSON here")
    ap.add_argument("--png", default=None, help="write a matplotlib plot here")
    ap.add_argument("--park-speed", type=float, default=PARK_SPEED_DEFAULT,
                    help=f"mm/s under which a top counts as parked (default {PARK_SPEED_DEFAULT})")
    ap.add_argument("--quiet", action="store_true", help="suppress the text report")
    args = ap.parse_args()

    with open(args.trajectory) as f:
        doc = json.load(f)
    traj = _trajectory(doc)
    report, summary, tells = render_report(traj, args.park_speed)
    if not args.quiet:
        print(report)
    if args.out:
        with open(args.out, "w") as f:
            json.dump(summary, f, indent=2)
        print(f"\ntelemetry: wrote summary {args.out}")
    if args.png:
        write_png(tells, traj.get("arena", {}), args.png)


if __name__ == "__main__":
    main()
