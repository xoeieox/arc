## Playback.gd — deterministic trajectory playback with interpolation,
## time-scale (slow-mo), pause, and scrubbing. The trajectory file is the
## entire contract: this node only samples it, never simulates.
extends Node
class_name Playback

signal time_changed(t: float)
signal finished_playing

var t: float = 0.0
var speed: float = 1.0
var paused: bool = false
var t_end: float = 0.0
var _by_body: Dictionary = {}   # body_id -> {times: PackedFloat32Array, steps: Array}
var collisions: Array = []
var loaded: bool = false
## true while a match/solo run is still streaming in from Python: advance()
## follows the latest available sample instead of integrating at normal
## speed, and Main.gd blocks seek/pause/speed input until the final
## authoritative load_trajectory() call flips this back off.
var live: bool = false

func load_trajectory(traj: Dictionary) -> void:
	_by_body.clear()
	collisions = traj.get("collisions", [])
	var steps: Array = traj.get("steps", [])
	for s in steps:
		var bid: String = str(s.get("body_id", "solo"))
		if not _by_body.has(bid):
			_by_body[bid] = {"times": PackedFloat32Array(), "steps": []}
		_by_body[bid]["times"].push_back(float(s["t"]))
		_by_body[bid]["steps"].push_back(s)
	t_end = 0.0
	for bid in _by_body:
		var times: PackedFloat32Array = _by_body[bid]["times"]
		if times.size() > 0:
			t_end = max(t_end, times[times.size() - 1])
	t = 0.0
	loaded = true

## Full reset for a brand-new run — everything load_trajectory() would clear,
## without needing a trajectory dict in hand yet. Call this whenever
## returning to setup/title: a second match/solo run's live-streamed steps
## start again at t=0, and appending them after a prior run's t_end still
## sitting in _by_body would break the sorted-time invariant sample() relies
## on (bsearch assumes each body's times are monotonically increasing).
func reset() -> void:
	_by_body.clear()
	collisions = []
	t = 0.0
	t_end = 0.0
	loaded = false
	live = false

func body_ids() -> Array:
	var ids := _by_body.keys()
	ids.sort()
	return ids

## Full per-body step list (for drawing a body's whole trajectory trail).
func body_steps(bid: String) -> Array:
	return _by_body.get(bid, {}).get("steps", [])

## Incrementally extends a still-streaming trajectory. Unlike load_trajectory,
## this never resets t/_by_body — it only appends, so it's cheap to call on
## every PipelineClient.progress tick (O(new data), not O(total-so-far)) and
## never yanks playback time backward. Relies on steps arriving in monotonic
## time order per body (true by construction from battle.py's stream writer).
func append_steps(new_steps: Array, new_events: Array = []) -> void:
	for s in new_steps:
		var bid: String = str(s.get("body_id", "solo"))
		if not _by_body.has(bid):
			_by_body[bid] = {"times": PackedFloat32Array(), "steps": []}
		_by_body[bid]["times"].push_back(float(s["t"]))
		_by_body[bid]["steps"].push_back(s)
		t_end = max(t_end, float(s["t"]))
	for ev in new_events:
		collisions.push_back(ev)
	loaded = true

func advance(delta: float) -> void:
	if not loaded or paused:
		return
	if live:
		# follow the growing edge: hold steady on a stall near a collision
		# (bursty contact-gated substeps can slow real flush cadence) rather
		# than guessing ahead of data that hasn't arrived yet.
		t = t_end
		emit_signal("time_changed", t)
		return
	var was_before_end := t < t_end
	t = min(t + delta * speed, t_end)
	emit_signal("time_changed", t)
	if was_before_end and t >= t_end:
		emit_signal("finished_playing")

func seek(new_t: float) -> void:
	t = clamp(new_t, 0.0, t_end)
	emit_signal("time_changed", t)

## Interpolated sample for a body at current time.
## Returns {} if the body has no steps yet (mid-segment injection).
func sample(bid: String) -> Dictionary:
	if not _by_body.has(bid):
		return {}
	var times: PackedFloat32Array = _by_body[bid]["times"]
	var steps: Array = _by_body[bid]["steps"]
	if times.size() == 0 or t < times[0]:
		return {}
	var idx := times.bsearch(t)
	if idx >= times.size():
		idx = times.size() - 1
	if times[idx] > t and idx > 0:
		idx -= 1
	var s0: Dictionary = steps[idx]
	if idx + 1 >= steps.size():
		return s0.duplicate()
	var s1: Dictionary = steps[idx + 1]
	var t0 := float(s0["t"])
	var t1 := float(s1["t"])
	var f: float = 0.0 if t1 <= t0 else clampf((t - t0) / (t1 - t0), 0.0, 1.0)
	# don't interpolate across death: snap to the earlier step's alive flag
	var out := {}
	out["x"] = lerp(float(s0["x"]), float(s1["x"]), f)
	out["y"] = lerp(float(s0["y"]), float(s1["y"]), f)
	out["spin"] = lerp(float(s0["spin"]), float(s1["spin"]), f)
	out["lean"] = lerp(float(s0["lean"]), float(s1["lean"]), f)
	out["lean_az"] = lerp_angle(float(s0.get("lean_az", 0.0)), float(s1.get("lean_az", 0.0)), f)
	# rot is stored wrapped to 2*pi — unwrap for smooth interpolation
	var r0 := float(s0.get("rot", 0.0))
	var r1 := float(s1.get("rot", 0.0))
	out["rot"] = r0 + angle_difference(r0, r1) * f
	out["alive"] = bool(s0["alive"])
	# airtime height, local-relative to the dish surface (Phase 2, 2026-07-13);
	# older trajectories predating this field fall back to grounded (0.0)
	out["z"] = lerp(float(s0.get("z", 0.0)), float(s1.get("z", 0.0)), f)
	return out

func next_collision_after(time: float) -> Dictionary:
	for ev in collisions:
		if float(ev["t"]) > time + 0.001:
			return ev
	return {}

func prev_collision_before(time: float) -> Dictionary:
	var found := {}
	for ev in collisions:
		if float(ev["t"]) < time - 0.001:
			found = ev
		else:
			break
	return found
