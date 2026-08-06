"""sim/tuning.py — the physics tuning surface (settings-panel backend).

Every battle-relevant constant in sim/params.py that is safe to hand-tune is
listed in PARAM_SPECS with a group, an advisory slider range, and a plain-
language description. A tuning config is a flat JSON dict {PARAM_NAME: value}
applied on top of the loaded params module — params.py itself is never edited,
so the gate-fit defaults stay authoritative and a config is a shareable,
reproducible file (send the JSON, get the same physics).

Deliberately NOT exposed: solver/stability knobs (DT, DT_SUB, contact-gate
substep constants, BETA_DEPEN, LAMBDA_REG_MM_S), gravity, and the frozen
Unit-1 orbit model (K_PREC*, K_DRAG, K_ORBIT_DAMP — simulate.py's gate is
fit to those and the game runs on battle.py). Ranges are advisory UI bounds,
not clamps — apply_tuning validates names and finiteness, not taste.

Usage:
    python sim/tuning.py --spec [out.json]     # dump the full param catalog
    python sim/tuning.py --check config.json   # validate a config headless
Pipeline: any preview/match request may carry {"tuning": {...}} or
{"tuning_file": path}. Headless: battle.py/match.py take --tuning <json>.
"""
import os
import sys
import json
import math
import argparse
import importlib.util

SIM_DIR = os.path.dirname(os.path.abspath(__file__))

SPEC_FORMAT = "arc-tuning-v1"

# group order is presentation order in the settings panel
GROUPS = ["Collision & Recoil", "Tip Drive & Movement", "Wall Strike",
          "Airtime", "Quake Bit", "Stadium", "Spin & Stamina"]

def _p(name, group, lo, hi, desc, step=None):
    return {"name": name, "group": group, "min": float(lo), "max": float(hi),
            "step": step, "desc": desc}

PARAM_SPECS = [
    # ---- Collision & Recoil (knockback when two tops meet) ----
    _p("E_RESTITUTION", "Collision & Recoil", 0.0, 1.0,
       "Normal restitution of top-vs-top contact. Higher = bouncier, harder "
       "knockback from every hit."),
    _p("K_LOBE_REST", "Collision & Recoil", 0.0, 10.0,
       "Extra restitution from contour slope at the contact point — makes "
       "lobed/toothed blades hit springier than smooth circles."),
    _p("K_LOBE_SPIN", "Collision & Recoil", 0.0, 0.05,
       "Gear-tooth strike gain: how much spin speed at a lobed rim adds to "
       "the collision impulse. The main 'attackers hit HARD' dial."),
    _p("K_LOBE_SPIN_DRAIN", "Collision & Recoil", 0.0, 2.0,
       "Spin the faster top pays for landing a gear-tooth strike (stamina "
       "cost of hitting hard)."),
    _p("LOBE_SPIN_DRAIN_CAP", "Collision & Recoil", 0.0, 0.3,
       "Max fraction of spin the striker can pay per contact event."),
    _p("MU_CONTACT", "Collision & Recoil", 0.0, 1.0,
       "Tangential friction between blades in contact — feeds grinding and "
       "spin interaction during a hit."),
    _p("K_STEAL_LEVER_MM", "Collision & Recoil", 0.0, 2.0,
       "Gear-mesh spin-steal lever arm (mm): angular momentum handed from "
       "the faster to the slower top per unit of normal impulse."),
    _p("K_STEAL_EFF", "Collision & Recoil", 0.0, 1.0,
       "Receiver efficiency of stolen spin (1 = lossless transfer)."),
    _p("K_IMP_DAMP", "Collision & Recoil", 0.0, 5.0,
       "Floor-friction decay on knockback velocity (1/s). LOWER = recoil "
       "carries farther before the dish recaptures the top."),
    _p("K_COLLISION_LEVER_FRAC", "Collision & Recoil", 0.0, 3.0,
       "How much a hit knocks a top's spin axis off-kilter, not just its "
       "position/spin speed — scales the vertical lever arm (above COM) "
       "the impulse is assumed to act at. 0 = hits never destabilize lean "
       "(pre-rigid-body-port behavior); higher = wobblier, more dramatic "
       "hits, and taller-COM tops feel it more."),

    # ---- Tip Drive & Movement (unified contact model, Phase B 2026-07-19:
    #      travel comes from the same Coulomb friction that drains spin —
    #      the old K_TIP_DRIVE/TIP_SAT_*/bite dials are retired) ----
    _p("A_PATCH_MAX_MM", "Tip Drive & Movement", 0.3, 3.0,
       "Elastic load-patch cap (mm) on the spinning-patch friction terms: "
       "smaller = less drilling drain AND less spin-lubrication (grippier, "
       "stronger braking); bigger = flat tips glide freer but grind spin "
       "faster when upright. The real Phase-C calibration surface."),
    _p("MU_TIP_SCALE", "Tip Drive & Movement", 0.2, 3.0,
       "Global floor-friction multiplier on every body's measured mu_tip: "
       "friction is a tip-material x floor-material pair, and this dial is "
       "the stadium surface. Lower = slick floor (launches carry, tops "
       "glide, gentler spin drain); higher = grippy floor."),
    _p("C_ROLL", "Tip Drive & Movement", 0.0, 0.3,
       "Traverse (rolling) resistance — the hysteresis loss as the contact "
       "sweeps around the tip AND across the floor. Unlike every other term "
       "in the contact model it does NOT work through slip, so it is the "
       "only drain that survives once a tip settles into rolling. Higher = "
       "shorter, more linear spin-down and slower travel; 0 = off (a "
       "rim-riding tip then coasts). Uncalibrated: 0.085 measured on "
       "PagodaCalm lands both the ~77s spin life and the ~800mm/s travel "
       "speed, but the default ships at 0 until the slope-relative contact "
       "frame it was measured against ships too.", step=0.001),
    _p("D_RIM_MM", "Tip Drive & Movement", 0.0, 0.5,
       "Compliant-rim indentation depth (mm). 0 = rigid facet: past ~1.7deg "
       "of lean the load-bearing patch is exactly zero, which switches off "
       "both the drilling drain and the Contensou spin/slide lubrication at "
       "every lean a settled top actually holds. Above 0 the patch thins "
       "like d_rim/sin(lean) but never vanishes, so high-rpm burnout can "
       "happen. Uncalibrated.", step=0.005),
    _p("MU_TIP_DEFAULT", "Tip Drive & Movement", 0.01, 0.8,
       "Default tip-floor friction when the bit mesh is unmeasurable. "
       "Feeds BOTH spin drain and drive force."),
    _p("TIP_R_FLAT_DEFAULT_MM", "Tip Drive & Movement", 0.1, 8.0,
       "Default contact-patch radius (mm) when the bit mesh is "
       "unmeasurable. Bigger patch = more drive, more drain."),
    _p("TIP_R_CURV_DEFAULT_MM", "Tip Drive & Movement", 1.0, 80.0,
       "Default tip curvature radius (mm) when unmeasurable (large = "
       "flat-ish, small = point)."),

    # ---- Wall Strike (rim hits) ----
    _p("WALL_RESTITUTION", "Wall Strike", 0.0, 1.0,
       "Radial restitution of a rim strike. Higher = harder bounce back "
       "off the wall."),
    _p("WALL_STRIKE_MIN_MM_S", "Wall Strike", 0.0, 200.0,
       "Minimum outward speed (mm/s) for wall contact to count as a strike "
       "instead of a rolling rest."),
    _p("WALL_CLIMB_MM_S", "Wall Strike", 50.0, 1500.0,
       "Above this outward speed the top climbs the rim instead of "
       "reflecting — the ring-out gate."),
    _p("WALL_SPIN_SCRUB", "Wall Strike", 0.0, 1.0,
       "Spin scrubbed by the blade catching the wall, per unit of wall "
       "impulse."),
    _p("WALL_SCRUB_CAP", "Wall Strike", 0.0, 0.3,
       "Max fraction of spin one wall strike can scrub."),
    _p("K_WALL", "Wall Strike", 0.0, 300.0,
       "Restoring spring in the wall zone (mm/s^2 per mm past the rim) for "
       "slow, non-strike contact."),

    # ---- Airtime (vertical DOF: does a hard hit launch a body?) ----
    _p("K_VKICK", "Airtime", 0.0, 5.0,
       "How much a collision's contour-slope 'gear-tooth' signal launches "
       "both tops vertically. 0 = no airtime from collisions ever."),
    _p("K_VKICK_WALL", "Airtime", 0.0, 15.0,
       "Same as K_VKICK but for wall strikes. 0 = no airtime from wall hits. "
       "Needs a higher range than K_VKICK — a wall strike's own contour-"
       "slope signal reads smaller than a collision's two-body-averaged one "
       "on a comparably hard hit, so it takes a bigger gain for the same "
       "visible airtime."),
    _p("K_LAND_REST", "Airtime", 0.0, 1.0,
       "Vertical restitution on landing. Higher = a bouncier dish surface; "
       "0 = a hop lands dead."),
    _p("V_LAND_STOP_MM_S", "Airtime", 0.0, 50.0,
       "Residual landing speed below which a body snaps to fully grounded "
       "instead of leaving a tiny micro-bounce tail."),

    # ---- Quake Bit (only affects tops with a quake-classified bit) ----
    _p("K_QUAKE_RATE", "Quake Bit", 0.0, 0.2,
       "Roughly how often (per frame) a quake-tip top spontaneously hops. "
       "0 = a quake bit behaves like any other tip (no hopping)."),
    _p("K_QUAKE_HOP", "Quake Bit", 0.0, 600.0,
       "Hop strength (mm/s) at full spin — scales down as the top loses "
       "spin, so a nearly-stopped quake top barely hops."),
    _p("K_QUAKE_DRAIN", "Quake Bit", 0.0, 10.0,
       "Spin cost of a hop. Higher = quake tops burn stamina faster for "
       "the same hop strength."),

    # ---- Stadium (the dish itself; the arena render follows these) ----
    _p("R_BOWL_MM", "Stadium", 60.0, 300.0,
       "Bowl radius (mm) — where the dish meets the wall zone."),
    _p("R_OUT_MM", "Stadium", 70.0, 350.0,
       "Arena boundary radius (mm): center crossing = ring-out. Must stay "
       "larger than the bowl radius."),
    _p("BOWL_WALL_SLOPE", "Stadium", 0.05, 1.5,
       "Dish slope at the rim (dz/dr). Higher = steeper walls, stronger "
       "centering pull."),
    _p("BOWL_PROFILE_EXP", "Stadium", 1.0, 6.0,
       "Dish profile exponent: low = evenly curved, high = flat pocket "
       "with slope concentrated at the wall."),
    _p("WALL_LEDGE_SLOPE", "Stadium", 0.0, 0.5,
       "Slope of the strip past the rim (0 = flat catch strip)."),
    _p("WALL_RIM_SLOPE", "Stadium", 0.0, 15.0,
       "Steepness of the BOUNDARY WALL at the arena edge (dz/dr, so 1.0 = "
       "45deg, 5.0 = 79deg, 10.0 = 84deg). The band from R_WALL_MM out to "
       "R_OUT_MM ramps from the apron slope up to this. Equal to "
       "WALL_LEDGE_SLOPE (the default) = no wall band at all, just the flat "
       "strip and the K_WALL spring. Raise it to make the boundary a real "
       "surface a top climbs and gets turned around by. Needs the exact "
       "surface constraint to hold anything."),
    _p("WALL_PROFILE_EXP", "Stadium", 0.5, 6.0,
       "Shape of the wall band's ramp. 1 = a straight cone from apron slope "
       "to rim slope; higher keeps the apron gentle further out and turns "
       "the wall up sharply right at the boundary."),
    _p("K_GRV_DAMP", "Stadium", 0.0, 0.5,
       "Rolling resistance on dish-driven motion (1/s). Lower = orbits and "
       "radial surges persist longer."),
    _p("K_SURF_TILT", "Stadium", 0.0, 1.0,
       "How much of the local surface tilt shows up as body lean "
       "(1 = fully tracks the dish, 0 = gyro holds it upright)."),
    _p("BOX_HALF_X_MM", "Stadium", 50.0, 500.0,
       "Box stadium only: interior half-width (mm). Ignored unless the "
       "request selects the box arena shape."),
    _p("BOX_HALF_Y_MM", "Stadium", 50.0, 500.0,
       "Box stadium only: interior half-depth (mm). Ignored unless the "
       "request selects the box arena shape."),
    _p("BOX_OUT_MARGIN_MM", "Stadium", 0.0, 100.0,
       "Box stadium only: flat catch strip past the wall before ring-out."),
    _p("R_WALL_MM", "Stadium", 40.0, 400.0,
       "Radius where the boundary WALL begins. Between the centre dish "
       "(R_BOWL_MM) and this, the stadium is a gentle outer apron a fast "
       "attacker runs out onto — plain surface, no wall spring, no strike, "
       "no spin scrub. Set equal to R_BOWL_MM for the old two-zone stadium "
       "where the dish rim WAS the wall."),

    # ---- Spin & Stamina (decay, wobble, death) ----
    _p("K_DRAG_RESID", "Spin & Stamina", 0.0, 2.0e-3,
       "Aerodynamic drag torque coefficient (rigid-body engine). This is "
       "now the PRIMARY spin drain, not a residual remainder: tip Coulomb "
       "friction's lever arm for spin-axis decay is just the tip's own "
       "contact-patch radius (a few mm), far smaller than the COM-to-tip "
       "height that dominates gravity/precession torque, so tip friction "
       "alone barely drains spin. Range widened 2026-07-11 (Phase 1a of "
       "the rigid-body port) for the recalibrated default (6e-4, was "
       "1.5e-5 under the old heuristic model).", step=1e-6),
    _p("SPIN_TOPPLE_RPM", "Spin & Stamina", 10.0, 800.0,
       "Spin floor (RPM): below this the top sleeps out."),
    _p("LEAN_TOPPLE_RAD", "Spin & Stamina", 0.2, 1.4,
       "Lean angle (rad) that counts as a topple."),
    _p("K_WOBBLE", "Spin & Stamina", 0.0, 2.5,
       "Wobble amplitude growth as spin decays (rad) — the dying stagger."),
    _p("WOBBLE_FREQ_BASE_HZ", "Spin & Stamina", 0.0, 2.0,
       "Wobble frequency floor near topple (Hz)."),
    _p("K_WOBBLE_FREQ_SPIN", "Spin & Stamina", 0.0, 0.02,
       "Wobble frequency added per rad/s of spin (Hz)."),
    _p("LEAN_0_RAD", "Spin & Stamina", 0.0, 0.3,
       "Baseline lean at launch (rad). Unit-1/simulate.py only since "
       "Phase B — battle.py's exact contact solve needs no lean floor "
       "(the facet rim provides the near-upright lever)."),
]

TUNABLE = {s["name"] for s in PARAM_SPECS}

# Constants that must NEVER appear in PARAM_SPECS: solver stability, the
# frozen Unit-1 model, and physical constants. score_tuning.py enforces this.
BLOCKLIST = {
    "DT", "DT_SUB", "T_MAX", "N_SUB_CONTACT_MAX", "CONTACT_ROT_MAX_DEG",
    "CONTACT_GATE_MARGIN_MM", "BETA_DEPEN", "LAMBDA_REG_MM_S", "G_MM_S2",
    "K_DRAG", "K_PREC", "K_PREC_ANG", "K_ORBIT_DAMP", "SPIN_0_RPM",
    "X0_MM", "WOBBLE_FREQ_HZ",
    "SPIN_ROT_MAX_DEG_SINGLE", "N_SUB_SPIN_MAX",
    "SURF_CURV_MAX_PER_SUB", "N_SUB_SURF_MAX",
}


def load_params(params_path=None):
    path = params_path or os.path.join(SIM_DIR, "params.py")
    spec = importlib.util.spec_from_file_location("params", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def spec_payload(params_mod=None):
    """The full catalog with live defaults — what the settings panel renders."""
    params_mod = params_mod or load_params()
    out = []
    for s in PARAM_SPECS:
        row = dict(s)
        row["default"] = float(getattr(params_mod, s["name"]))
        if row["step"] is None:
            row["step"] = (row["max"] - row["min"]) / 200.0
        out.append(row)
    return {"format": SPEC_FORMAT, "groups": GROUPS, "params": out}


def write_spec(path, params_mod=None):
    with open(path, "w") as f:
        json.dump(spec_payload(params_mod), f, indent=2)
    return path


def validate_tuning(overrides, params_mod=None, drop_unknown=False):
    """Loud validation: unknown names, non-numeric/non-finite values, and
    geometry contradictions all raise ValueError. Returns {name: float}.

    drop_unknown=True instead SKIPS unknown/retired dial names (with a warning
    to stderr) rather than raising. This is for PERSISTED overlays — a saved
    tuning config or the panel's autosaved _active.json — which legitimately
    drift when a dial is retired (e.g. Phase B deleted the drive dials): a stale
    config must not brick the game on launch. Bad *values* still raise either
    way; only unrecognized *names* are tolerated. Direct/programmatic callers
    keep the strict default so typos are still caught (score_tuning guards it)."""
    if not isinstance(overrides, dict):
        raise ValueError(f"tuning must be a dict of PARAM: value, got "
                         f"{type(overrides).__name__}")
    clean = {}
    dropped = []
    for name, val in overrides.items():
        if name not in TUNABLE:
            if drop_unknown:
                dropped.append(name)
                continue
            raise ValueError(f"unknown tuning parameter {name!r} — run "
                             f"'python sim/tuning.py --spec' for the catalog")
        try:
            fval = float(val)
        except (TypeError, ValueError):
            raise ValueError(f"tuning {name} = {val!r} is not a number")
        if not math.isfinite(fval):
            raise ValueError(f"tuning {name} = {val!r} is not finite")
        clean[name] = fval

    if dropped:
        print(f"[tuning] ignored {len(dropped)} unknown/retired dial(s): "
              f"{', '.join(sorted(dropped))} (config predates the current "
              f"catalog — re-save it to clear this)", file=sys.stderr)

    params_mod = params_mod or load_params()
    r_bowl = clean.get("R_BOWL_MM", float(getattr(params_mod, "R_BOWL_MM")))
    r_out = clean.get("R_OUT_MM", float(getattr(params_mod, "R_OUT_MM")))
    if r_out <= r_bowl:
        raise ValueError(f"R_OUT_MM ({r_out}) must exceed R_BOWL_MM ({r_bowl}) "
                         f"— the ring-out boundary sits outside the bowl")
    hx = clean.get("BOX_HALF_X_MM", float(getattr(params_mod, "BOX_HALF_X_MM", 260.0)))
    hy = clean.get("BOX_HALF_Y_MM", float(getattr(params_mod, "BOX_HALF_Y_MM", 170.0)))
    margin = clean.get("BOX_OUT_MARGIN_MM",
                       float(getattr(params_mod, "BOX_OUT_MARGIN_MM", 20.0)))
    if hx <= 0.0 or hy <= 0.0:
        raise ValueError(f"BOX_HALF_X_MM ({hx}) and BOX_HALF_Y_MM ({hy}) must "
                         f"be positive")
    if margin < 0.0:
        raise ValueError(f"BOX_OUT_MARGIN_MM ({margin}) must be non-negative")
    return clean


def apply_tuning(params_mod, overrides, drop_unknown=False):
    """Validate and set overrides on a loaded params module. Returns the
    applied dict (empty dict = untouched defaults). drop_unknown=True tolerates
    unknown/retired dial names (see validate_tuning) — used by the pipeline for
    persisted overlays that may predate a dial retirement."""
    if not overrides:
        return {}
    clean = validate_tuning(overrides, params_mod, drop_unknown=drop_unknown)
    for name, val in clean.items():
        setattr(params_mod, name, val)
    return clean


def load_tuning_file(path):
    """Read a config file: either a bare {PARAM: value} dict or the panel's
    {"format": ..., "tuning": {...}} envelope."""
    with open(path) as f:
        data = json.load(f)
    if isinstance(data, dict) and "tuning" in data:
        data = data["tuning"]
    return data


def main():
    ap = argparse.ArgumentParser(description="Arc physics tuning catalog")
    ap.add_argument("--spec", nargs="?", const="-", default=None,
                    metavar="OUT_JSON", help="dump the param catalog")
    ap.add_argument("--check", default=None, metavar="CONFIG_JSON",
                    help="validate a tuning config file")
    args = ap.parse_args()

    if args.spec is not None:
        payload = spec_payload()
        if args.spec == "-":
            json.dump(payload, sys.stdout, indent=2)
            print()
        else:
            write_spec(args.spec)
            print(f"tuning: wrote {args.spec} ({len(payload['params'])} params)")
        return
    if args.check:
        overrides = load_tuning_file(args.check)
        clean = validate_tuning(overrides)
        defaults = {s["name"]: s["default"] for s in spec_payload()["params"]}
        changed = {k: v for k, v in clean.items() if v != defaults[k]}
        print(f"OK: {args.check} — {len(clean)} params, "
              f"{len(changed)} differ from current defaults")
        for k in sorted(changed):
            print(f"  {k}: {defaults[k]:g} -> {changed[k]:g}")
        return
    ap.print_help()


if __name__ == "__main__":
    main()
