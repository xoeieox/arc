## Main.gd — Arc match shell: title -> P1 setup -> P2 setup -> battle -> result.
##
## Architecture invariant: this app renders and collects input ONLY. All
## physics — precompute, previews, the match itself — happens in Python via
## sim/arc_pipeline.py (see PipelineClient). Designs are loaded from explicit
## local paths at runtime; nothing is bundled (zero-bundled-designs invariant).
##
## Hidden-setup rule: during setup each player may preview their OWN
## trajectory line; the opponent's is never shown. ONE deliberate exception:
## in CPU mode the CPU locks its launch first and its path IS shown while the
## human aims — playing against a known trajectory is the point of the mode.
## Battle playback supports slow-mo, pause, scrubbing, free camera, and
## jump-to-collision framing.
extends Node3D

enum State { TITLE, SETUP, SIMULATING, BATTLE, RESULT }

const PLAYER_COLORS := {"P1": Color(0.35, 0.65, 1.0), "P2": Color(1.0, 0.45, 0.35)}
const SPAWN_R := 90.0

var state: int = State.TITLE
var setup_player: String = "P1"
var pipeline: PipelineClient
var arena: Arena
var cam_rig: CameraRig
var playback: Playback
var bodies: Dictionary = {}          # body_id -> TopBody
var preview_line: TrajectoryLine
var cpu_line: TrajectoryLine         # CPU's locked-in path, shown on purpose
var _trail_lines: Dictionary = {}    # body_id -> TrajectoryLine (battle comet trail)
var match_data: Dictionary = {}

# Live streaming: Python may report the trajectory incrementally (see
# PipelineClient.progress) while a match/solo run is still computing. Once
# enough simulated time has buffered, the busy overlay swaps for an early,
# best-effort battle view; playback.live gates scrub/pause/speed input back
# off until the run finishes and _enter_battle() does its normal full,
# authoritative reload (which always supersedes whatever the live view showed).
var _live_battle_active := false
const LIVE_START_MIN_T := 1.0

# CPU mode (dumb scripted opponent; it locks in first, path shown)
var vs_cpu: bool = false
var cpu_ready: bool = false

# Solo mode: launch one top alone, no opponent, no win condition — pairs with
# the physics tuning panel as a lightweight way to see what a tuning change
# did. Orthogonal to vs_cpu (title screen sets both explicitly per mode).
var solo_mode: bool = false
var solo_arena_shape: String = "bowl"   # "bowl" | "box" — solo setup toggle only
var _deferred_solo: bool = false

# setup-phase ghosts: the loaded top standing at its launch spot, moved live
var _ghosts: Dictionary = {}         # player -> TopBody
var _ghost_rot: float = 0.0

# live preview: any tweak marks dirty; a short debounce + latest-wins refire
const PREVIEW_DEBOUNCE := 0.25
var _preview_dirty: bool = false
var _preview_wait: float = 0.0
var _deferred_match: bool = false    # lock-in pressed while a preview ran

# per-player setup state (launch params live here until the match request)
# pos_x/pos_y: an explicit drag-placed launch spot that overrides angle_deg when
# set (NAN = unset, fall back to the angle-around-the-rim slider).
var setup: Dictionary = {
	"P1": {"path": "", "loaded": false, "angle_deg": 180.0, "aim_deg": 0.0,
			"power": 140.0, "spin_rpm": 8000.0, "spin_dir": 1.0,
			"tilt_deg": 0.0, "pos_x": NAN, "pos_y": NAN},
	"P2": {"path": "", "loaded": false, "angle_deg": 0.0, "aim_deg": 180.0,
			"power": 140.0, "spin_rpm": 8000.0, "spin_dir": 1.0,
			"tilt_deg": 0.0, "pos_x": NAN, "pos_y": NAN},
}

# drag-to-place state
var _dragging_top: bool = false
const DRAG_PICK_PIXELS := 44.0

# ---- UI nodes (built in code) ----
var ui: CanvasLayer
var title_panel: Control
var setup_panel: Control
var busy_panel: Control
var busy_label: Label
var battle_hud: Control
var result_panel: Control
const BuilderPanelScript := preload("res://scripts/BuilderPanel.gd")
const SettingsPanelScript := preload("res://scripts/SettingsPanel.gd")

var file_dialog: FileDialog
var builder: Control  # BuilderPanel (preloaded; avoids global class cache)
var settings: Control  # SettingsPanel (physics tuning overlay)

# Physics tuning overlay: {} = pure params.py defaults; otherwise a full
# {PARAM: value} snapshot that rides on every preview/match request (the sim
# applies it — Godot never computes physics). The panel autosaves it to
# tuning/_active.json and it is restored on launch; named configs live
# beside it and are shared by just sending the JSON file.
var tuning: Dictionary = {}
var _geom_applied: Dictionary = {}   # last stadium geometry pushed to Arena
var _setup_widgets: Dictionary = {}

# UI scaling: a big window (auto-fit to the screen) makes the canvas_items
# stretch scale the whole 2D UI up naturally, and a manual multiplier
# (content_scale_factor, edited in the Settings panel) fine-tunes it. This is a
# per-machine DISPLAY preference — persisted in user://ui.cfg, deliberately NOT
# in tuning/ (which is physics only). The 3D view always renders at full window
# resolution, so it stays crisp.
const UI_SCALE_MIN := 0.75
const UI_SCALE_MAX := 1.5
var _ui_scale_user: float = 1.0
var _hud_widgets: Dictionary = {}
var _pending_action: String = ""     # what the current pipeline call is for
var _dialog_purpose: String = "design"  # design folder vs builder corpus pick

# autopilot: self-driving smoke run (--autopilot P1=<path> P2=<path>), used
# for headless/movie verification — exercises setup, preview, match, battle.
# P2=cpu exercises the CPU-opponent flow instead (fixed seed, needs a
# builder catalog from a prior catalog run on this machine).
var autopilot: bool = false
var _auto_stage: int = 0
var _auto_paths: Dictionary = {}
var _auto_cpu: bool = false
var _auto_solo: bool = false
var _auto_result_frames: int = 0

# play-in: interactive preload (--play P1=<path> [P2=<path>]). Unlike autopilot
# (which self-drives the whole match), this seeds the normal interactive setup
# screen with the design(s) already loaded + analyzed, then hands control to the
# human to aim and launch. Solo when only P1 is given; hot-seat 1v1 when P2 is
# too. This is the Designer's "Play in Arc" hop — Arc's side is just the seed.
var play: bool = false
var _play_paths: Dictionary = {}
var _play_mode: String = "solo"   # "solo" | "vs" (derived from whether P2 given)

func _ready() -> void:
	pipeline = PipelineClient.new()
	add_child(pipeline)
	pipeline.finished.connect(_on_pipeline_finished)
	pipeline.progress.connect(_on_pipeline_progress)

	arena = Arena.new()
	add_child(arena)
	cam_rig = CameraRig.new()
	add_child(cam_rig)
	playback = Playback.new()
	add_child(playback)
	preview_line = TrajectoryLine.new()
	add_child(preview_line)
	cpu_line = TrajectoryLine.new()
	add_child(cpu_line)

	ui = CanvasLayer.new()
	add_child(ui)
	_build_title()
	_build_setup_panel()
	_build_battle_hud()
	_build_result_panel()
	_build_file_dialog()
	builder = BuilderPanelScript.new()
	builder.assemble_requested.connect(_on_builder_assemble)
	builder.corpus_requested.connect(_pick_corpus)
	ui.add_child(builder)
	settings = SettingsPanelScript.new()
	settings.tuning_changed.connect(_on_tuning_changed)
	ui.add_child(settings)
	_build_busy_panel()  # busy overlay stays on top of the builder
	_enter_title()
	_load_ui_scale()
	_init_window_scale()
	settings.ui_scale_changed.connect(_on_ui_scale_changed)
	_parse_autopilot_args()
	if not autopilot:
		_load_active_tuning()  # autopilot always smokes the shipped defaults
	if autopilot:
		_start_setup()
		_auto_stage = 1
		busy_label.text = "autopilot: analyzing both designs…"
		busy_panel.visible = true
		pipeline.request({"mode": "setup", "tops": _auto_paths})
	else:
		_parse_play_args()
		if play:
			_start_play()

func _parse_autopilot_args() -> void:
	var args := OS.get_cmdline_user_args()
	for i in range(args.size()):
		if args[i] == "--autopilot":
			autopilot = true
		elif args[i].begins_with("MODE="):
			var kv := args[i].split("=", true, 1)
			if kv[1] == "solo":
				_auto_solo = true
				solo_mode = true
		elif args[i].begins_with("P1=") or args[i].begins_with("P2="):
			var kv := args[i].split("=", true, 1)
			if kv[0] == "P2" and kv[1] == "cpu":
				_auto_cpu = true
				vs_cpu = true
			else:
				_auto_paths[kv[0]] = kv[1]
	if autopilot and not _auto_paths.has("P1"):
		push_error("autopilot needs P1=<path>")
		autopilot = false
		return
	if autopilot and not _auto_solo and not _auto_cpu and not _auto_paths.has("P2"):
		push_error("autopilot needs P2=<path or 'cpu'> (or MODE=solo)")
		autopilot = false

## --play P1=<combo folder> [P2=<combo folder>]: interactive preload. Mirrors the
## autopilot arg shape but only seeds paths — no self-drive. P2 present => 1v1
## hot-seat; P1 alone => solo. (CPU-opponent preload is intentionally omitted:
## it needs a local builder catalog and would race _start_setup's cpu pick —
## use --watch on the Designer side for a self-driving CPU battle instead.)
func _parse_play_args() -> void:
	var args := OS.get_cmdline_user_args()
	for a in args:
		if a == "--play":
			play = true
		elif a.begins_with("P1=") or a.begins_with("P2="):
			var kv := a.split("=", true, 1)
			_play_paths[kv[0]] = kv[1]
	if not play:
		return
	if not _play_paths.has("P1"):
		push_error("--play needs P1=<path>")
		play = false
		return
	_play_mode = "vs" if _play_paths.has("P2") else "solo"

## Seed the interactive setup screen with the preloaded design(s), analyze them
## once (the same setup pipeline a manual folder-pick fires), then leave the
## human in normal setup. No race with any auto-fired call: _start_setup only
## kicks off a pipeline request in vs_cpu mode, which play never enters.
func _start_play() -> void:
	solo_mode = (_play_mode == "solo")
	vs_cpu = false
	_start_setup()
	var tops := {}
	for p in _play_paths:
		setup[p]["path"] = _play_paths[p]
		setup[p]["loaded"] = false
		setup[p]["pos_x"] = NAN
		setup[p]["pos_y"] = NAN
		tops[p] = _play_paths[p]
	_pending_action = "play_setup"
	busy_label.text = "analyzing your design…"
	busy_panel.visible = true
	pipeline.request({"mode": "setup", "tops": tops})

func _autopilot_next(ok: bool, error: String) -> void:
	if not ok:
		printerr("AUTOPILOT FAIL at stage %d: %s" % [_auto_stage, error])
		get_tree().quit(1)
		return
	match _auto_stage:
		1:  # setup done -> CPU pick, solo smoke, or straight to preview P1
			setup["P1"]["loaded"] = true
			if _auto_cpu:
				_auto_stage = 10
				pipeline.request({"mode": "cpu_pick", "player": "P2", "seed": 7})
				return
			if _auto_solo:
				_auto_stage = 30
				pipeline.request({
					"mode": "preview",
					"tops": {"P1": pipeline.artifact_path("props_P1.json")},
					"launches": [_launch_dict("P1")],
					"t_max": 10.0,
				})
				return
			_auto_stage = 2
			setup["P2"]["loaded"] = true
			pipeline.request({
				"mode": "preview",
				"tops": {"P1": pipeline.artifact_path("props_P1.json")},
				"launches": [_launch_dict("P1")],
				"t_max": 10.0,
			})
		10:  # CPU locked in -> its spec drives P2; then its visible path
			var spec: Variant = pipeline.read_json("cpu_P2.json")
			if spec == null or not _apply_cpu_spec(spec):
				printerr("AUTOPILOT FAIL: cpu_P2.json unusable")
				get_tree().quit(1)
				return
			print("AUTOPILOT CPU: %s" % JSON.stringify(spec.get("parts", {})))
			_auto_stage = 11
			pipeline.request({
				"mode": "preview",
				"tops": {"P2": pipeline.artifact_path("props_P2.json")},
				"launches": [_launch_dict("P2")],
				"t_max": 10.0,
			})
		11:  # CPU path drawn (the deliberate reveal); also exercise the
			# builder overlay against the local catalog, then preview P1
			var cpu_traj: Variant = pipeline.read_json("preview_P2.json")
			if cpu_traj != null:
				cpu_line.show_trajectory(cpu_traj, PLAYER_COLORS["P2"], Callable(Arena, "bowl_height"))
			var cat: Variant = pipeline.read_json("builder_catalog.json")
			if cat != null:
				builder.open("P1", cat)
				print("AUTOPILOT BUILDER: grid ok (%d blades)" % [cat.get("blades", []).size()])
			_auto_stage = 2
			pipeline.request({
				"mode": "preview",
				"tops": {"P1": pipeline.artifact_path("props_P1.json")},
				"launches": [_launch_dict("P1")],
				"t_max": 10.0,
			})
		2:  # preview done -> show line, smoke the tuning panel, then match
			_auto_stage = 20
			builder.visible = false
			var traj: Variant = pipeline.read_json("preview_P1.json")
			if traj != null:
				preview_line.show_trajectory(traj, PLAYER_COLORS["P1"], Callable(Arena, "bowl_height"))
			pipeline.request({"mode": "tuning_spec"})
		20:  # tuning catalog read -> build the panel, tag the match request
			var spec_: Variant = pipeline.read_json("tuning_spec.json")
			if spec_ == null:
				printerr("AUTOPILOT FAIL: tuning_spec.json unusable")
				get_tree().quit(1)
				return
			settings.setup(spec_, _tuning_dir())
			settings.open_panel({})
			settings.visible = false
			print("AUTOPILOT TUNING: panel ok (%d params)" % [spec_.get("params", []).size()])
			# ride-along smoke at the DEFAULT value: exercises the tuning
			# path on the match request without changing the match outcome
			tuning = {"E_RESTITUTION": 0.55}
			_auto_stage = 3
			_request_match()
		3:  # match done -> battle (handled by normal flow); quit later
			_auto_stage = 4
		30:  # solo preview done -> show line, fire the solo request directly
			var traj: Variant = pipeline.read_json("preview_P1.json")
			if traj != null:
				preview_line.show_trajectory(traj, PLAYER_COLORS["P1"], Callable(Arena, "bowl_height"))
			print("AUTOPILOT SOLO: preview ok")
			_auto_stage = 31
			_request_solo()
		31:  # solo run done -> battle (handled by normal flow); quit later
			_auto_stage = 4

# ======================================================================
# UI construction
# ======================================================================
func _panel_style() -> StyleBoxFlat:
	var sb := StyleBoxFlat.new()
	sb.bg_color = Color(0.10, 0.11, 0.14, 0.92)
	sb.corner_radius_top_left = 8
	sb.corner_radius_top_right = 8
	sb.corner_radius_bottom_left = 8
	sb.corner_radius_bottom_right = 8
	sb.content_margin_left = 14
	sb.content_margin_right = 14
	sb.content_margin_top = 10
	sb.content_margin_bottom = 12
	return sb

func _build_title() -> void:
	title_panel = CenterContainer.new()
	title_panel.set_anchors_preset(Control.PRESET_FULL_RECT)
	var box := VBoxContainer.new()
	box.alignment = BoxContainer.ALIGNMENT_CENTER
	var name_label := Label.new()
	name_label.text = "A R C"
	name_label.add_theme_font_size_override("font_size", 64)
	name_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	box.add_child(name_label)
	var sub := Label.new()
	sub.text = "battling tops on the Collider physics engine\nbring your own designs — nothing is bundled"
	sub.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	sub.modulate = Color(1, 1, 1, 0.6)
	box.add_child(sub)
	box.add_child(_spacer(24))
	var start := Button.new()
	start.text = "  Start 1v1 Match (hot-seat)  "
	start.pressed.connect(func() -> void:
		vs_cpu = false
		solo_mode = false
		_start_setup())
	box.add_child(start)
	box.add_child(_spacer(8))
	var cpu_btn := Button.new()
	cpu_btn.text = "  Battle the CPU  "
	cpu_btn.pressed.connect(func() -> void:
		vs_cpu = true
		solo_mode = false
		_start_setup())
	box.add_child(cpu_btn)
	box.add_child(_spacer(8))
	var solo_btn := Button.new()
	solo_btn.text = "  Solo Test  "
	solo_btn.pressed.connect(func() -> void:
		vs_cpu = false
		solo_mode = true
		_start_setup())
	box.add_child(solo_btn)
	var solo_note := Label.new()
	solo_note.text = "launch one top alone and watch it play out"
	solo_note.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	solo_note.modulate = Color(1, 1, 1, 0.4)
	box.add_child(solo_note)
	box.add_child(_spacer(8))
	var tune_btn := Button.new()
	tune_btn.text = "  Physics Tuning…  "
	tune_btn.pressed.connect(_open_tuning)
	box.add_child(tune_btn)
	var tune_note := Label.new()
	tune_note.text = "expose the sim's dials — save & share configs"
	tune_note.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	tune_note.modulate = Color(1, 1, 1, 0.4)
	box.add_child(tune_note)
	title_panel.add_child(box)
	ui.add_child(title_panel)

func _spacer(h: float) -> Control:
	var c := Control.new()
	c.custom_minimum_size = Vector2(0, h)
	return c

func _build_setup_panel() -> void:
	setup_panel = PanelContainer.new()
	setup_panel.add_theme_stylebox_override("panel", _panel_style())
	setup_panel.set_anchors_preset(Control.PRESET_TOP_LEFT)
	setup_panel.position = Vector2(12, 12)
	setup_panel.custom_minimum_size = Vector2(380, 0)
	var box := VBoxContainer.new()
	setup_panel.add_child(box)

	var header := Label.new()
	header.add_theme_font_size_override("font_size", 22)
	box.add_child(header)
	_setup_widgets["header"] = header

	var hint := Label.new()
	hint.text = "hot-seat: the other player should look away —\nyour preview line is for your eyes only"
	hint.modulate = Color(1, 1, 1, 0.55)
	box.add_child(hint)
	box.add_child(_spacer(8))

	var load_row := HBoxContainer.new()
	var pick := Button.new()
	pick.text = "Choose design folder…"
	pick.pressed.connect(func() -> void:
		_dialog_purpose = "design"
		file_dialog.title = "Choose a combo folder (a directory of STL parts)"
		file_dialog.popup_centered_ratio(0.6))
	load_row.add_child(pick)
	var build_btn := Button.new()
	build_btn.text = "Build a combo…"
	build_btn.pressed.connect(_open_builder)
	load_row.add_child(build_btn)
	var tune_btn := Button.new()
	tune_btn.text = "Tuning…"
	tune_btn.tooltip_text = "physics settings — applies to previews and the match"
	tune_btn.pressed.connect(_open_tuning)
	load_row.add_child(tune_btn)
	box.add_child(load_row)
	var path_label := Label.new()
	path_label.text = "(no design loaded)"
	path_label.autowrap_mode = TextServer.AUTOWRAP_ARBITRARY
	path_label.modulate = Color(1, 1, 1, 0.7)
	box.add_child(path_label)
	_setup_widgets["path"] = path_label

	var stats_label := Label.new()
	stats_label.text = ""
	box.add_child(stats_label)
	_setup_widgets["stats"] = stats_label
	box.add_child(_spacer(8))

	_setup_widgets["angle"] = _add_slider(box, "Launch position (deg around rim)", -180.0, 180.0, 1.0)
	_setup_widgets["aim"] = _add_slider(box, "Aim (deg)", -180.0, 180.0, 1.0)
	_setup_widgets["power"] = _add_slider(box, "Power (mm/s)", 60.0, 300.0, 5.0)
	_setup_widgets["rpm"] = _add_slider(box, "Spin (RPM)", 0.0, 20000.0, 100.0)
	# Launch tilt: how far off vertical the top leaves the launcher. Until
	# 2026-08-05 every top launched perfectly upright — the sim had no launch
	# attitude DOF at all. The sim contract takes tilt magnitude AND azimuth
	# (lean_deg / lean_az_deg); this slider exposes the magnitude and ties the
	# azimuth to the aim direction, i.e. the top tips the way it is thrown,
	# which is what a rip does. Aim the two independently by writing the
	# launch entry directly (see sim/arc_pipeline.py's request schema).
	_setup_widgets["tilt"] = _add_slider(box, "Launch tilt (deg)", 0.0, 20.0, 0.5)

	var dir_check := CheckButton.new()
	# Unchecked (default, spin_dir=+1.0) is already right/CW spin, matching
	# the community default — checking this box is what gives left/CCW
	# ("reverse"). The label previously claimed the opposite (said checking
	# it gives CW), which was backwards from what spin_dir=+1's actual
	# on-screen rotation direction is.
	dir_check.text = "Reverse spin (left / CCW)"
	box.add_child(dir_check)
	_setup_widgets["dir"] = dir_check

	var box_shape_check := CheckButton.new()
	box_shape_check.text = "Box stadium (flat floor + walls)"
	box_shape_check.visible = false  # solo mode only
	box_shape_check.toggled.connect(func(pressed: bool) -> void:
		solo_arena_shape = "box" if pressed else "bowl"
		Arena.set_shape(solo_arena_shape)
		arena.rebuild_geometry()
		_mark_preview_dirty())
	box.add_child(box_shape_check)
	_setup_widgets["box_shape"] = box_shape_check
	box.add_child(_spacer(8))

	var live := Label.new()
	live.text = ""
	live.modulate = Color(1, 1, 1, 0.55)
	box.add_child(live)
	_setup_widgets["live"] = live

	var row := HBoxContainer.new()
	var lock_btn := Button.new()
	lock_btn.text = "  Lock in  "
	lock_btn.pressed.connect(_lock_in)
	row.add_child(lock_btn)
	_setup_widgets["lock_btn"] = lock_btn
	var menu_btn := Button.new()
	menu_btn.text = "Main menu"
	menu_btn.pressed.connect(_return_to_title)
	row.add_child(menu_btn)
	box.add_child(row)

	ui.add_child(setup_panel)

func _add_slider(parent: Control, label_text: String, lo: float, hi: float, step: float) -> HSlider:
	var l := Label.new()
	l.text = label_text
	parent.add_child(l)
	var s := HSlider.new()
	s.min_value = lo
	s.max_value = hi
	s.step = step
	s.custom_minimum_size = Vector2(320, 16)
	s.value_changed.connect(func(v: float) -> void:
		l.text = "%s: %.0f" % [label_text.split(":")[0], v]
		_on_setup_changed())
	parent.add_child(s)
	return s

func _build_busy_panel() -> void:
	busy_panel = CenterContainer.new()
	busy_panel.set_anchors_preset(Control.PRESET_FULL_RECT)
	var pc := PanelContainer.new()
	pc.add_theme_stylebox_override("panel", _panel_style())
	busy_label = Label.new()
	busy_label.text = "computing…"
	busy_label.add_theme_font_size_override("font_size", 20)
	pc.add_child(busy_label)
	busy_panel.add_child(pc)
	ui.add_child(busy_panel)

func _build_battle_hud() -> void:
	battle_hud = Control.new()
	battle_hud.set_anchors_preset(Control.PRESET_FULL_RECT)
	battle_hud.mouse_filter = Control.MOUSE_FILTER_IGNORE

	var top_box := HBoxContainer.new()
	top_box.set_anchors_preset(Control.PRESET_TOP_WIDE)
	top_box.position = Vector2(12, 8)
	top_box.mouse_filter = Control.MOUSE_FILTER_IGNORE
	for p in ["P1", "P2"]:
		var l := Label.new()
		l.add_theme_font_size_override("font_size", 18)
		l.add_theme_color_override("font_color", PLAYER_COLORS[p])
		l.custom_minimum_size = Vector2(420, 0)
		top_box.add_child(l)
		_hud_widgets[p] = l
	battle_hud.add_child(top_box)

	var menu_btn := Button.new()
	menu_btn.text = "Main menu"
	menu_btn.set_anchors_preset(Control.PRESET_TOP_RIGHT)
	menu_btn.position = Vector2(-124, 8)
	menu_btn.pressed.connect(_return_to_title)
	battle_hud.add_child(menu_btn)

	var help := Label.new()
	help.text = "space pause · 1/2/3/4 speed 0.1/0.5/1/2x · ←/→ scrub · N/P jump to collision · F follow · drag orbit · wheel zoom · R replay · esc quit to result"
	help.set_anchors_preset(Control.PRESET_BOTTOM_WIDE)
	help.position = Vector2(12, -52)
	help.modulate = Color(1, 1, 1, 0.5)
	battle_hud.add_child(help)

	var time_label := Label.new()
	time_label.set_anchors_preset(Control.PRESET_BOTTOM_WIDE)
	time_label.position = Vector2(12, -76)
	battle_hud.add_child(time_label)
	_hud_widgets["time"] = time_label

	var slider := HSlider.new()
	slider.set_anchors_preset(Control.PRESET_BOTTOM_WIDE)
	slider.offset_left = 12
	slider.offset_right = -12
	slider.offset_top = -28
	slider.offset_bottom = -12
	slider.min_value = 0.0
	slider.max_value = 1.0
	slider.step = 0.001
	slider.value_changed.connect(func(v: float) -> void:
		if state == State.BATTLE and not playback.live and not _scrub_from_playback:
			playback.seek(v * playback.t_end))
	battle_hud.add_child(slider)
	_hud_widgets["slider"] = slider

	ui.add_child(battle_hud)

var _scrub_from_playback := false

func _build_result_panel() -> void:
	result_panel = CenterContainer.new()
	result_panel.set_anchors_preset(Control.PRESET_FULL_RECT)
	result_panel.mouse_filter = Control.MOUSE_FILTER_IGNORE
	var pc := PanelContainer.new()
	pc.add_theme_stylebox_override("panel", _panel_style())
	var box := VBoxContainer.new()
	box.alignment = BoxContainer.ALIGNMENT_CENTER
	pc.add_child(box)
	var banner := Label.new()
	banner.add_theme_font_size_override("font_size", 34)
	banner.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	box.add_child(banner)
	_hud_widgets["banner"] = banner
	var detail := Label.new()
	detail.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	detail.modulate = Color(1, 1, 1, 0.75)
	box.add_child(detail)
	_hud_widgets["detail"] = detail
	box.add_child(_spacer(14))
	var row := HBoxContainer.new()
	row.alignment = BoxContainer.ALIGNMENT_CENTER
	var replay_btn := Button.new()
	replay_btn.text = "Watch replay"
	replay_btn.pressed.connect(_start_replay)
	row.add_child(replay_btn)
	var again_btn := Button.new()
	again_btn.text = "New match"
	again_btn.pressed.connect(_start_setup)
	row.add_child(again_btn)
	var menu_btn := Button.new()
	menu_btn.text = "Main menu"
	menu_btn.pressed.connect(_return_to_title)
	row.add_child(menu_btn)
	box.add_child(row)
	result_panel.add_child(pc)
	ui.add_child(result_panel)

func _build_file_dialog() -> void:
	file_dialog = FileDialog.new()
	file_dialog.access = FileDialog.ACCESS_FILESYSTEM
	file_dialog.file_mode = FileDialog.FILE_MODE_OPEN_DIR
	file_dialog.title = "Choose a combo folder (a directory of STL parts)"
	file_dialog.dir_selected.connect(_on_folder_chosen)
	ui.add_child(file_dialog)

# ======================================================================
# State transitions
# ======================================================================
func _show_only(panel: Control) -> void:
	for p in [title_panel, setup_panel, busy_panel, battle_hud, result_panel]:
		p.visible = (p == panel)

func _enter_title() -> void:
	state = State.TITLE
	_show_only(title_panel)
	cam_rig.jump_to(Vector3.ZERO, 320.0)

## Bail out to the title screen from setup, battle, or the result screen —
## there was previously no way back once a mode was picked (setup panel and
## the result screen only offered "New match", which restarts in the SAME
## mode). Reuses _start_setup's cleanup so no ghost/trail/body/marker lingers
## behind the title screen.
func _return_to_title() -> void:
	match_data = {}
	playback.reset()
	# a match/solo run left running in the background (see _enter_live_battle)
	# must not hijack whatever screen the player navigates to next: clearing
	# _pending_action makes _on_pipeline_progress reject any further ticks,
	# and _on_pipeline_finished's own dispatch reads "" and takes no action.
	_pending_action = ""
	_live_battle_active = false
	for bid in bodies:
		bodies[bid].queue_free()
	bodies.clear()
	arena.clear_markers()
	preview_line.clear()
	cpu_line.clear()
	_clear_trail_lines()
	_clear_ghosts()
	cpu_ready = false
	_preview_dirty = false
	_deferred_match = false
	_deferred_solo = false
	vs_cpu = false
	solo_mode = false
	_enter_title()

func _start_setup() -> void:
	state = State.SETUP
	setup_player = "P1"
	match_data = {}
	playback.reset()
	for bid in bodies:
		bodies[bid].queue_free()
	bodies.clear()
	arena.clear_markers()
	preview_line.clear()
	cpu_line.clear()
	_clear_trail_lines()
	_clear_ghosts()
	cpu_ready = false
	_preview_dirty = false
	_deferred_match = false
	# Keep a design "loaded" across runs until it is deliberately changed: its
	# props/stats/GLB artifacts persist on disk, so if the path is unchanged and
	# they survive, skip the forced re-analysis. Re-picking a folder or building
	# a new combo still clears loaded + overwrites the artifacts (see
	# _on_folder_chosen / the build handler), so deliberate changes re-analyze.
	for p in ["P1", "P2"]:
		setup[p]["loaded"] = setup[p]["path"] != "" and _artifacts_present(p)
	# Persist the stadium shape too. Box is solo-only (arc_pipeline rejects it
	# for match), so only carry it across solo re-entries; reset to bowl otherwise
	# so a prior solo box choice never leaks into a 1v1/CPU render.
	if not solo_mode:
		solo_arena_shape = "bowl"
	Arena.set_shape(solo_arena_shape)
	arena.rebuild_geometry()
	_refresh_setup_ui()
	# re-stand the ghosts for any player still loaded (hidden-setup visibility is
	# gated in _update_ghosts, so a persisted P2 stays hidden until it's P2's turn)
	for p in ["P1", "P2"]:
		if setup[p]["loaded"]:
			_spawn_ghost(p)
	_show_only(setup_panel)
	cam_rig.jump_to(Vector3.ZERO, 300.0)
	if vs_cpu and not autopilot:
		_begin_cpu_pick()

func _refresh_setup_ui() -> void:
	var s: Dictionary = setup[setup_player]
	_setup_widgets["header"].text = ("Solo run — set up your shot" if solo_mode
			else "%s — set up your shot" % setup_player)
	_setup_widgets["header"].add_theme_color_override("font_color",
			Color(1, 1, 1, 0.9) if solo_mode else PLAYER_COLORS[setup_player])
	_setup_widgets["path"].text = s["path"] if s["path"] != "" else "(no design loaded)"
	_setup_widgets["stats"].text = ""
	_setup_widgets["angle"].set_value_no_signal(s["angle_deg"])
	_setup_widgets["aim"].set_value_no_signal(s["aim_deg"])
	_setup_widgets["power"].set_value_no_signal(s["power"])
	_setup_widgets["rpm"].set_value_no_signal(s["spin_rpm"])
	_setup_widgets["tilt"].set_value_no_signal(s["tilt_deg"])
	_setup_widgets["dir"].set_pressed_no_signal(s["spin_dir"] < 0)
	_setup_widgets["box_shape"].visible = solo_mode
	_setup_widgets["box_shape"].set_pressed_no_signal(solo_arena_shape == "box")
	_setup_widgets["lock_btn"].disabled = not s["loaded"]
	_setup_widgets["lock_btn"].text = "  Launch  " if solo_mode else "  Lock in  "
	_setup_widgets["live"].text = ""
	if vs_cpu and cpu_ready:
		_setup_widgets["live"].text = "the CPU locked in the red path — aim against it"
	if s["loaded"]:
		_show_stats(setup_player)

func _on_setup_changed() -> void:
	if state != State.SETUP:
		return
	var s: Dictionary = setup[setup_player]
	var new_angle: float = _setup_widgets["angle"].value
	if new_angle != s["angle_deg"]:
		# moving the rim-angle slider takes control back from a drag placement
		s["pos_x"] = NAN
		s["pos_y"] = NAN
	s["angle_deg"] = new_angle
	s["aim_deg"] = _setup_widgets["aim"].value
	s["power"] = _setup_widgets["power"].value
	s["spin_rpm"] = _setup_widgets["rpm"].value
	s["tilt_deg"] = _setup_widgets["tilt"].value
	s["spin_dir"] = -1.0 if _setup_widgets["dir"].button_pressed else 1.0
	_mark_preview_dirty()

## Live preview: any tweak re-simulates the player's own line after a short
## debounce. The old line stays up until its replacement arrives (~0.3s).
func _mark_preview_dirty() -> void:
	_preview_dirty = true
	_preview_wait = PREVIEW_DEBOUNCE

func _on_folder_chosen(dir: String) -> void:
	if _dialog_purpose == "corpus":
		_pending_action = "catalog"
		busy_label.text = "cataloging parts — a new corpus can take a minute…"
		busy_panel.visible = true
		pipeline.request({"mode": "catalog", "corpus": dir})
		return
	setup[setup_player]["path"] = dir
	setup[setup_player]["loaded"] = false
	setup[setup_player]["pos_x"] = NAN  # a new design starts at the default rim spot
	setup[setup_player]["pos_y"] = NAN
	_pending_action = "setup_" + setup_player
	busy_label.text = "analyzing geometry…"
	busy_panel.visible = true
	pipeline.request({"mode": "setup", "tops": {setup_player: dir}})

## Launch spots sit at a fixed fraction of the bowl radius so a tuned-up or
## tuned-down stadium keeps launches proportionally placed.
func _spawn_r() -> float:
	return SPAWN_R / 160.0 * Arena.R_BOWL

## Box stadium: same fixed-fraction idea, scaled off the box's half-extents
## instead of the bowl radius (solo mode only — see solo_arena_shape).
func _spawn_xy(ang: float) -> Vector2:
	if solo_mode and solo_arena_shape == "box":
		var r: float = SPAWN_R / 160.0 * min(Arena.BOX_HX, Arena.BOX_HY)
		return Vector2(r * cos(ang), r * sin(ang))
	var r0 := _spawn_r()
	return Vector2(r0 * cos(ang), r0 * sin(ang))

## The launch spot: an explicit drag-placed override if set, else the angle slider.
func _launch_pos(player: String) -> Vector2:
	var s: Dictionary = setup[player]
	if not is_nan(s["pos_x"]) and not is_nan(s["pos_y"]):
		return Vector2(s["pos_x"], s["pos_y"])
	return _spawn_xy(deg_to_rad(s["angle_deg"]))

func _launch_dict(player: String) -> Dictionary:
	var s: Dictionary = setup[player]
	var pos := _launch_pos(player)
	return {
		"player": player, "t": 0.0,
		"x": pos.x, "y": pos.y,
		"aim_deg": s["aim_deg"], "power_mm_s": s["power"],
		"spin_rpm": s["spin_rpm"], "spin_dir": s["spin_dir"],
		"lean_deg": s["tilt_deg"], "lean_az_deg": s["aim_deg"],
	}

## Fire the (silent, non-modal) live preview for the current setup player.
func _request_preview_silent() -> void:
	_pending_action = "preview_" + setup_player
	_setup_widgets["live"].text = "simulating…"
	pipeline.request(_with_tuning({
		"mode": "preview",
		"tops": {setup_player: pipeline.artifact_path("props_%s.json" % setup_player)},
		"launches": [_launch_dict(setup_player)],
		"t_max": 25.0,
	}))

func _lock_in() -> void:
	preview_line.clear()
	if solo_mode:
		_request_solo()
	elif not vs_cpu and setup_player == "P1":
		setup_player = "P2"
		_refresh_setup_ui()
	else:
		_request_match()

func _request_match() -> void:
	if pipeline.is_busy():  # a live preview is in flight; go when it lands
		_deferred_match = true
		return
	state = State.SIMULATING
	_pending_action = "match"
	busy_label.text = "battle underway — Collider is simulating…"
	_show_only(busy_panel)
	pipeline.request(_with_tuning({
		"mode": "match",
		"tops": {
			"P1": pipeline.artifact_path("props_P1.json"),
			"P2": pipeline.artifact_path("props_P2.json"),
		},
		"launches": [_launch_dict("P1"), _launch_dict("P2")],
		"t_max": 600.0,
	}))

func _request_solo() -> void:
	if pipeline.is_busy():  # a live preview is in flight; go when it lands
		_deferred_solo = true
		return
	state = State.SIMULATING
	_pending_action = "solo"
	busy_label.text = "solo run underway — Collider is simulating…"
	_show_only(busy_panel)
	pipeline.request(_with_tuning({
		"mode": "solo",
		"tops": {"P1": pipeline.artifact_path("props_P1.json")},
		"launches": [_launch_dict("P1")],
		"t_max": 300.0,
		"arena_shape": solo_arena_shape,
	}))

# ======================================================================
# UI scaling (auto window-fit + manual content_scale_factor)
# ======================================================================
## Size the window to a comfortable fraction of the screen and center it, so the
## canvas_items stretch scales the UI up to match — then apply the manual
## multiplier on top. Skipped headless (no window/screen in smoke runs).
func _init_window_scale() -> void:
	if DisplayServer.get_name() != "headless":
		var scr := DisplayServer.window_get_current_screen()
		var ss := DisplayServer.screen_get_size(scr)
		if ss.x > 0 and ss.y > 0:
			var h: int = clampi(int(ss.y * 0.85), 720, ss.y)
			var w: int = mini(int(h * 16.0 / 9.0), int(ss.x * 0.95))
			var win := get_window()
			win.size = Vector2i(w, h)
			win.position = DisplayServer.screen_get_position(scr) + (ss - Vector2i(w, h)) / 2
	_apply_ui_scale()

func _apply_ui_scale() -> void:
	get_window().content_scale_factor = clampf(_ui_scale_user, UI_SCALE_MIN, UI_SCALE_MAX)

func _on_ui_scale_changed(factor: float) -> void:
	_ui_scale_user = clampf(factor, UI_SCALE_MIN, UI_SCALE_MAX)
	_apply_ui_scale()
	_save_ui_scale()

func _load_ui_scale() -> void:
	var cfg := ConfigFile.new()
	if cfg.load("user://ui.cfg") == OK:
		_ui_scale_user = clampf(float(cfg.get_value("ui", "scale", 1.0)),
				UI_SCALE_MIN, UI_SCALE_MAX)
	settings.ui_scale = _ui_scale_user  # seed the panel's slider before it builds

func _save_ui_scale() -> void:
	var cfg := ConfigFile.new()
	cfg.set_value("ui", "scale", _ui_scale_user)
	cfg.save("user://ui.cfg")

# ======================================================================
# Physics tuning (SettingsPanel <-> pipeline tuning overlay)
# ======================================================================
func _tuning_dir() -> String:
	return pipeline.repo_root().path_join("tuning")

func _with_tuning(req: Dictionary) -> Dictionary:
	if not tuning.is_empty():
		req["tuning"] = tuning
	return req

func _open_tuning() -> void:
	if settings.has_spec():
		settings.open_panel(tuning)
		return
	if pipeline.is_busy():
		return
	_pending_action = "tuning_spec"
	busy_label.text = "reading the tuning catalog…"
	busy_panel.visible = true
	pipeline.request({"mode": "tuning_spec"})

func _on_tuning_changed(snap: Dictionary) -> void:
	tuning = snap
	# stadium dials re-shape the rendered dish (same surface the sim runs on);
	# only rebuild the mesh when those actually moved
	var geom := {}
	for k in ["R_BOWL_MM", "R_OUT_MM", "BOWL_WALL_SLOPE", "BOWL_PROFILE_EXP",
			"BOX_HALF_X_MM", "BOX_HALF_Y_MM", "BOX_OUT_MARGIN_MM"]:
		if snap.has(k):
			geom[k] = snap[k]
	if geom != _geom_applied:
		_geom_applied = geom
		Arena.apply_geometry(snap)
		arena.rebuild_geometry()
	_mark_preview_dirty()  # the live line re-simulates under the new physics

func _load_active_tuning() -> void:
	var path := _tuning_dir().path_join("_active.json")
	if not FileAccess.file_exists(path):
		return
	var parsed: Variant = JSON.parse_string(FileAccess.get_file_as_string(path))
	if parsed is Dictionary and parsed.get("tuning") is Dictionary:
		var t: Dictionary = parsed["tuning"]
		if not t.is_empty():
			_on_tuning_changed(t)

# ======================================================================
# Visual combo builder + corpus catalog
# ======================================================================
func _open_builder() -> void:
	var cat: Variant = pipeline.read_json("builder_catalog.json")
	if cat == null:
		_pick_corpus()
		return
	builder.open(setup_player, cat)

func _pick_corpus() -> void:
	_dialog_purpose = "corpus"
	file_dialog.title = "Choose your parts corpus folder (local designs; nothing ships)"
	file_dialog.popup_centered_ratio(0.6)

func _on_builder_assemble(sel: Dictionary) -> void:
	_pending_action = "build_" + str(sel["player"])
	busy_label.text = "assembling combo & analyzing geometry…"
	busy_panel.visible = true
	pipeline.request({
		"mode": "build",
		"player": sel["player"],
		"name": sel["name"],
		"blade": sel["blade"],
		"ratchet": sel["ratchet"],
		"bit": sel["bit"],
	})

# ======================================================================
# CPU opponent — picks & locks first; its path is shown on purpose
# ======================================================================
func _begin_cpu_pick() -> void:
	if pipeline.read_json("builder_catalog.json") == null:
		_alert("The CPU picks parts from your local corpus.\nChoose a corpus folder first.")
		_pick_corpus()
		return
	_pending_action = "cpu_pick"
	busy_label.text = "the CPU is choosing its combo…"
	busy_panel.visible = true
	pipeline.request({"mode": "cpu_pick", "player": "P2", "seed": randi() % 1000000})

func _apply_cpu_spec(spec: Dictionary) -> bool:
	var launch: Dictionary = spec.get("launch", {})
	if launch.is_empty():
		return false
	var s: Dictionary = setup["P2"]
	s["path"] = str(spec.get("combo_dir", ""))
	s["loaded"] = true
	s["pos_x"] = NAN  # CPU aims by angle; never let a stale drag override shadow it
	s["pos_y"] = NAN
	s["angle_deg"] = float(launch.get("angle_deg", 0.0))
	s["aim_deg"] = float(launch.get("aim_deg", 180.0))
	s["power"] = float(launch.get("power_mm_s", 140.0))
	s["spin_rpm"] = float(launch.get("spin_rpm", 3000.0))
	s["spin_dir"] = float(launch.get("spin_dir", 1.0))
	s["tilt_deg"] = float(launch.get("lean_deg", 0.0))
	cpu_ready = true
	_spawn_ghost("P2")
	return true

# ======================================================================
# Setup-phase ghosts: the loaded top standing at its launch spot
# ======================================================================
## A player counts as still-loaded across a run only if its analysis artifacts
## (props/stats/render GLB) are all present on disk from the prior setup/build.
func _artifacts_present(player: String) -> bool:
	for f in ["props_%s.json", "stats_%s.json", "top_%s.glb"]:
		if not FileAccess.file_exists(pipeline.artifact_path(f % player)):
			return false
	return true

func _spawn_ghost(player: String) -> void:
	if _ghosts.has(player):
		_ghosts[player].queue_free()
		_ghosts.erase(player)
	var body := TopBody.new()
	body.body_id = player
	add_child(body)
	if not body.load_glb(pipeline.artifact_path("top_%s.glb" % player)):
		body.use_placeholder(PLAYER_COLORS.get(player, Color.WHITE))
	_ghosts[player] = body

func _clear_ghosts() -> void:
	for p in _ghosts:
		_ghosts[p].queue_free()
	_ghosts.clear()

func _clear_trail_lines() -> void:
	for bid in _trail_lines:
		_trail_lines[bid].queue_free()
	_trail_lines.clear()

func _update_ghosts(delta: float) -> void:
	_ghost_rot += delta * 3.0  # slow idle spin, rendering flourish only
	for p in _ghosts:
		var body: TopBody = _ghosts[p]
		# hidden setup: only the current player's ghost — plus the CPU's,
		# which is public knowledge in CPU mode
		var show: bool = (p == setup_player and setup[p]["loaded"]) \
				or (vs_cpu and p == "P2" and cpu_ready)
		body.visible = show and state == State.SETUP
		if not body.visible:
			continue
		var s: Dictionary = setup[p]
		var pos := _launch_pos(p)
		# the ghost stands at its launch attitude, so a tilted rip is visible
		# before it is fired (matches the lean_deg/lean_az_deg the request sends)
		body.pose(pos.x, pos.y, 0.0,
				_ghost_rot * s["spin_dir"],
				deg_to_rad(s["tilt_deg"]), deg_to_rad(s["aim_deg"]),
				true, delta, Callable(Arena, "bowl_height"))

# ======================================================================
# Drag-to-place: grab the active player's top and move it anywhere in-bounds
# ======================================================================
## Intersect the mouse ray with the arena surface -> a sim (x,y) clamped
## in-bounds, or null if it misses. Screen coords are viewport pixels (the space
## the camera projects from — NOT scaled by content_scale_factor, so no
## correction is applied; using Control-local coords here would be wrong).
func _ray_to_surface(screen_pos: Vector2) -> Variant:
	var cam := cam_rig.cam
	if cam == null:
		return null
	var o := cam.project_ray_origin(screen_pos)
	var d := cam.project_ray_normal(screen_pos)
	if absf(d.y) < 1e-6:
		return null
	if Arena.SHAPE == "box":
		var t := -o.y / d.y  # floor plane y = 0
		if t <= 0.0:
			return null
		var hit := o + d * t
		return Vector2(clampf(hit.x, -Arena.BOX_HX * 0.98, Arena.BOX_HX * 0.98),
				clampf(hit.z, -Arena.BOX_HY * 0.98, Arena.BOX_HY * 0.98))
	# bowl: intersect a shallow plane near spawn height, then clamp inside the rim
	# (the dish is shallow; TopBody.pose re-snaps the ghost's height from the x,y)
	var h_plane: float = Arena.bowl_height(Arena.R_BOWL) * 0.5
	var tb := (h_plane - o.y) / d.y
	if tb <= 0.0:
		return null
	var p := o + d * tb
	var r := sqrt(p.x * p.x + p.z * p.z)
	if r > Arena.R_BOWL * 0.98:
		var k: float = Arena.R_BOWL * 0.98 / r
		p.x *= k
		p.z *= k
	return Vector2(p.x, p.z)

## Did a press land on the active player's ghost? (screen-space pixel test —
## unproject_position and the event position share the viewport pixel space).
func _press_hits_active_ghost(screen_pos: Vector2) -> bool:
	if not _ghosts.has(setup_player) or not setup[setup_player]["loaded"]:
		return false
	var g: TopBody = _ghosts[setup_player]
	if not is_instance_valid(g) or not g.visible:
		return false
	var cam := cam_rig.cam
	if cam == null or cam.is_position_behind(g.global_position):
		return false
	return cam.unproject_position(g.global_position).distance_to(screen_pos) <= DRAG_PICK_PIXELS

func _input(event: InputEvent) -> void:
	if state != State.SETUP:
		return
	if event is InputEventMouseButton and (event as InputEventMouseButton).button_index == MOUSE_BUTTON_LEFT:
		var mb := event as InputEventMouseButton
		if mb.pressed:
			# a click over any panel is a UI click, not a stadium grab
			# (gui_get_hovered_control is computed in the UI's own scaled space)
			if get_viewport().gui_get_hovered_control() != null:
				return
			if _press_hits_active_ghost(mb.position):
				_dragging_top = true
				get_viewport().set_input_as_handled()  # starve the camera orbit
		elif _dragging_top:
			_dragging_top = false
			_mark_preview_dirty()  # re-sim from the new spot on release
			get_viewport().set_input_as_handled()
	elif event is InputEventMouseMotion and _dragging_top:
		var hit: Variant = _ray_to_surface((event as InputEventMouseMotion).position)
		if hit != null:
			var s: Dictionary = setup[setup_player]
			s["pos_x"] = (hit as Vector2).x
			s["pos_y"] = (hit as Vector2).y
		get_viewport().set_input_as_handled()

func _on_pipeline_finished(ok: bool, error: String) -> void:
	busy_panel.visible = false
	if autopilot and _auto_stage in [1, 2, 10, 11, 20, 30]:
		_autopilot_next(ok, error)
		return
	if autopilot and _auto_stage == 3 and ok:
		_auto_stage = 4  # fall through to normal match handling below
	if autopilot and _auto_stage == 31 and ok:
		_auto_stage = 4  # fall through to normal solo handling below
	var action := _pending_action
	_pending_action = ""
	if not ok:
		if action.begins_with("preview_"):
			_setup_widgets["live"].text = "preview failed (see console)"
			printerr("preview error: " + error)
		else:
			_alert("Pipeline error:\n" + error)
		if state == State.SIMULATING or (state == State.BATTLE and playback.live):
			state = State.SETUP
			_show_only(setup_panel)
			playback.reset()
			_live_battle_active = false
			for bid in bodies:
				bodies[bid].queue_free()
			bodies.clear()
			_clear_trail_lines()
		_deferred_match = false
		_deferred_solo = false
		return
	if action.begins_with("setup_"):
		var player := action.trim_prefix("setup_")
		setup[player]["loaded"] = true
		_spawn_ghost(player)
		_refresh_setup_ui()
		_mark_preview_dirty()
	elif action == "play_setup":
		# --play preload: mark every seeded design loaded + stand its ghost, then
		# leave the human in setup. P2's ghost stays hidden until P2's turn
		# (hidden-setup gating lives in _update_ghosts, not here).
		for p in _play_paths:
			setup[p]["loaded"] = true
			_spawn_ghost(p)
		_refresh_setup_ui()
		_mark_preview_dirty()
	elif action.begins_with("build_"):
		var player := action.trim_prefix("build_")
		var status: Variant = pipeline.read_json("status.json")
		var combo_dir := str(status.get("combo_dir", "")) if status != null else ""
		setup[player]["path"] = combo_dir
		setup[player]["loaded"] = true
		setup[player]["pos_x"] = NAN  # fresh combo starts at the default rim spot
		setup[player]["pos_y"] = NAN
		builder.visible = false
		_spawn_ghost(player)
		_refresh_setup_ui()
		_mark_preview_dirty()
	elif action == "catalog":
		if vs_cpu and not cpu_ready:
			_begin_cpu_pick()  # corpus pick was in service of the CPU flow
		else:
			_open_builder()
	elif action == "tuning_spec":
		var spec_: Variant = pipeline.read_json("tuning_spec.json")
		if spec_ == null:
			_alert("tuning_spec.json missing")
			return
		settings.setup(spec_, _tuning_dir())
		settings.open_panel(tuning)
	elif action == "cpu_pick":
		var spec: Variant = pipeline.read_json("cpu_P2.json")
		if spec == null or not _apply_cpu_spec(spec):
			_alert("CPU pick produced no usable spec")
			return
		# simulate the CPU's locked-in solo path so the human can aim at it
		_pending_action = "cpu_preview"
		pipeline.request(_with_tuning({
			"mode": "preview",
			"tops": {"P2": pipeline.artifact_path("props_P2.json")},
			"launches": [_launch_dict("P2")],
			"t_max": 25.0,
		}))
	elif action == "cpu_preview":
		var traj: Variant = pipeline.read_json("preview_P2.json")
		if traj != null:
			cpu_line.show_trajectory(traj, PLAYER_COLORS["P2"], Callable(Arena, "bowl_height"))
		_refresh_setup_ui()
	elif action.begins_with("preview_"):
		var player := action.trim_prefix("preview_")
		if state == State.SETUP and player == setup_player:
			var traj: Variant = pipeline.read_json("preview_%s.json" % player)
			if traj != null:
				# comet head at the launch spot (index 0) so the initial heading
				# reads clearly while aiming/dragging the top
				preview_line.show_trajectory(traj, PLAYER_COLORS[player],
						Callable(Arena, "bowl_height"), 0)
			_setup_widgets["live"].text = "the CPU locked in the red path — aim against it" \
					if (vs_cpu and cpu_ready) else ""
	elif action == "match":
		var m: Variant = pipeline.read_json("match.json")
		if m == null:
			_alert("match.json missing")
			return
		match_data = m
		_enter_battle()
	elif action == "solo":
		var s: Variant = pipeline.read_json("solo.json")
		if s == null:
			_alert("solo.json missing")
			return
		match_data = s
		_enter_battle()
	if _deferred_match and not pipeline.is_busy():
		_deferred_match = false
		_request_match()
	if _deferred_solo and not pipeline.is_busy():
		_deferred_solo = false
		_request_solo()

func _alert(msg: String) -> void:
	var dlg := AcceptDialog.new()
	dlg.dialog_text = msg
	ui.add_child(dlg)
	dlg.popup_centered()

func _show_stats(player: String) -> void:
	var block: Variant = pipeline.read_json("stats_%s.json" % player)
	if block == null:
		return
	var s: Dictionary = block["stats"]
	_setup_widgets["stats"].text = "%s\nweight %.1fg · size %.1fmm\nstamina %.0f · attack %.0f · defense %.0f · balance %.0f" % [
		str(block.get("name", "?")), float(s["weight_g"]), float(s["size_mm"]),
		float(s["stamina"]), float(s["attack"]), float(s["defense"]), float(s["balance"])]

# ======================================================================
# Battle playback
# ======================================================================
## Fires while a match/solo pipeline call is still running (see
## PipelineClient.progress). Feeds new steps into playback as they arrive,
## and — once enough simulated time has buffered — swaps the busy overlay for
## an early, best-effort battle view instead of making the player wait out
## the full 30-60s worst case before anything is visible.
func _on_pipeline_progress(data: Dictionary) -> void:
	if _pending_action != "match" and _pending_action != "solo":
		return
	playback.append_steps(data.get("new_steps", []), data.get("new_events", []))
	if not _live_battle_active and playback.t_end >= LIVE_START_MIN_T:
		_live_battle_active = true
		_enter_live_battle()
	if _live_battle_active:
		_sync_live_bodies()

## Trimmed variant of _enter_battle() for the still-streaming case: no result,
## no collision markers yet (deferred to the final authoritative load), just
## enough to get bodies moving on screen instead of a blocking overlay.
func _enter_live_battle() -> void:
	state = State.BATTLE
	playback.live = true
	playback.speed = 1.0
	playback.paused = false
	for bid in bodies:
		bodies[bid].queue_free()
	bodies.clear()
	_clear_trail_lines()
	preview_line.clear()
	cpu_line.clear()
	_clear_ghosts()
	_show_only(battle_hud)
	cam_rig.jump_to(Vector3.ZERO, 260.0)

## Spawns a TopBody/TrajectoryLine for any body_id that has streamed-in data
## but no node yet. Bodies only ever appear mid-stream, never disappear, so
## this is a no-op past each body's first tick.
func _sync_live_bodies() -> void:
	for bid in playback.body_ids():
		if bodies.has(bid):
			continue
		var body := TopBody.new()
		body.body_id = bid
		add_child(body)
		if not body.load_glb(pipeline.artifact_path("top_%s.glb" % bid)):
			body.use_placeholder(PLAYER_COLORS.get(bid, Color.WHITE))
		bodies[bid] = body
		var tl := TrajectoryLine.new()
		add_child(tl)
		_trail_lines[bid] = tl
	cam_rig.follow_nodes = bodies.values()

func _enter_battle() -> void:
	_live_battle_active = false
	playback.live = false
	state = State.BATTLE
	var traj: Dictionary = match_data["trajectory"]
	playback.load_trajectory(traj)
	# a decided match/solo run ends shortly after the decision — battle.py
	# records the full window, but nobody wants to watch dead top(s) for
	# minutes. Any result carrying a t_end (win/draw/solo "ended") trims;
	# "unresolved" (t_end null) plays the full window.
	var res: Variant = match_data.get("result")
	if res is Dictionary and res.get("t_end") != null:
		playback.t_end = min(playback.t_end, float(res.get("t_end", playback.t_end)) + 5.0)
	playback.speed = 1.0
	playback.paused = false
	playback.seek(0.0)

	for bid in bodies:
		bodies[bid].queue_free()
	bodies.clear()
	var follow: Array = []
	for bid in playback.body_ids():
		var body := TopBody.new()
		body.body_id = bid
		add_child(body)
		if not body.load_glb(pipeline.artifact_path("top_%s.glb" % bid)):
			body.use_placeholder(PLAYER_COLORS.get(bid, Color.WHITE))
		bodies[bid] = body
		follow.append(body)
	cam_rig.follow_nodes = follow
	# per-body comet trail: the whole path, highlighted where the top is now
	_clear_trail_lines()
	for bid in playback.body_ids():
		var tl := TrajectoryLine.new()
		add_child(tl)
		_trail_lines[bid] = tl
	arena.add_collision_markers(playback.collisions)
	preview_line.clear()  # setup preview never bleeds into the battle
	cpu_line.clear()
	_clear_ghosts()
	_show_only(battle_hud)
	cam_rig.jump_to(Vector3.ZERO, 260.0)
	if autopilot:
		cam_rig.follow_mode = 3  # midpoint, close — verifies pose/lean visually
		cam_rig.dist = 130.0
		playback.seek(max(0.0, playback.t_end - 12.0))  # exercise the endgame + result screen

func _start_replay() -> void:
	if match_data.is_empty():
		return
	_enter_battle()

func _enter_result() -> void:
	state = State.RESULT
	if solo_mode:
		_enter_solo_result()
		return
	var r: Dictionary = match_data["result"]
	var tops: Dictionary = match_data.get("tops", {})
	var banner: Label = _hud_widgets["banner"]
	var detail: Label = _hud_widgets["detail"]
	match str(r.get("result")):
		"win":
			var w := str(r["winner"])
			banner.text = "%s WINS" % w
			banner.add_theme_color_override("font_color", PLAYER_COLORS.get(w, Color.WHITE))
			var cause := str(r.get("cause"))
			var cause_txt: String = {"ring_out": "ring-out", "sleep_out": "sleep-out",
					"topple": "topple"}.get(cause, cause)
			detail.text = "%s (%s) defeats %s (%s) by %s at %.1fs%s" % [
				w, str(tops.get(w, "?")), str(r.get("loser")),
				str(tops.get(str(r.get("loser")), "?")), cause_txt,
				float(r.get("t_end", 0.0)),
				"  [tie-break]" if bool(r.get("tie_break", false)) else ""]
		"draw":
			banner.text = "DRAW"
			detail.text = "simultaneous finish at %.1fs" % float(r.get("t_end", 0.0))
		_:
			banner.text = "NO RESULT"
			detail.text = "match window elapsed with both tops still spinning"
	result_panel.visible = true
	battle_hud.visible = true

## Solo mode's result screen: no winner/loser — just how the run ended plus
## the telemetry tells (sim/telemetry.py's analyze_body, computed inline by
## arc_pipeline.py's "solo" mode).
func _enter_solo_result() -> void:
	var r: Dictionary = match_data.get("result", {})
	var tell: Dictionary = match_data.get("telemetry", {})
	var banner: Label = _hud_widgets["banner"]
	var detail: Label = _hud_widgets["detail"]
	banner.add_theme_color_override("font_color", Color(0.85, 0.88, 0.95))
	var revs := float(tell.get("revolutions_about_center", 0.0))
	var parked_pct := int(float(tell.get("parked_fraction", 0.0)) * 100.0)
	var path_mm := float(tell.get("path_length_mm", 0.0))
	var peak := float(tell.get("peak_speed_mm_s", 0.0))
	if str(r.get("result")) == "ended":
		var cause := str(r.get("cause"))
		var cause_txt: String = {"ring_out": "ring-out", "sleep_out": "sleep-out",
				"topple": "topple"}.get(cause, cause)
		banner.text = "RUN COMPLETE"
		detail.text = "%s at %.1fs  ·  %.1f revs · %d%% parked · %.0fmm path · peak %.0f mm/s" % [
			cause_txt, float(r.get("t_end", 0.0)), revs, parked_pct, path_mm, peak]
	else:
		banner.text = "STILL SPINNING"
		detail.text = "run window elapsed  ·  %.1f revs · %d%% parked · %.0fmm path · peak %.0f mm/s" % [
			revs, parked_pct, path_mm, peak]
	result_panel.visible = true
	battle_hud.visible = true

func _process(delta: float) -> void:
	if state == State.SETUP:
		_update_ghosts(delta)
		# debounced latest-wins live preview: ~0.15s a sim, so this feels live
		if _preview_wait > 0.0:
			_preview_wait -= delta
		if _preview_dirty and _preview_wait <= 0.0 and _pending_action == "" \
				and not pipeline.is_busy() and setup[setup_player]["loaded"] \
				and not autopilot:
			_preview_dirty = false
			_request_preview_silent()
		return
	if state != State.BATTLE and state != State.RESULT:
		return
	playback.advance(delta)
	arena.update_markers(playback.t)
	for bid in bodies:
		var s: Dictionary = playback.sample(bid)
		var body: TopBody = bodies[bid]
		if s.is_empty():
			body.visible = false
			continue
		body.visible = true
		body.pose(float(s["x"]), float(s["y"]), float(s["spin"]), float(s["rot"]),
				float(s["lean"]), float(s["lean_az"]), bool(s["alive"]), delta,
				Callable(Arena, "bowl_height"), float(s.get("z", 0.0)))
		# comet trail: redraw the body's whole path with the glow at its live spot
		if _trail_lines.has(bid):
			var bsteps: Array = playback.body_steps(bid)
			if bsteps.size() >= 2:
				_trail_lines[bid].show_trajectory({"steps": bsteps},
						PLAYER_COLORS.get(bid, Color.WHITE),
						Callable(Arena, "bowl_height"), body.global_position)
		if _hud_widgets.has(bid):
			var rpm := absf(float(s["spin"])) * 60.0 / TAU
			var status := "" if bool(s["alive"]) else "  ✕ OUT"
			_hud_widgets[bid].text = "%s  %s  %.0f RPM%s" % [
				bid, str(match_data.get("tops", {}).get(bid, "")), rpm, status]
	_hud_widgets["time"].text = "t = %.2fs / %.1fs   speed %.2fx%s%s" % [
		playback.t, playback.t_end, playback.speed,
		"  ⏸" if playback.paused else "",
		"   [simulating live…]" if playback.live else ""]
	_scrub_from_playback = true
	_hud_widgets["slider"].set_value_no_signal(
		playback.t / playback.t_end if playback.t_end > 0 else 0.0)
	_scrub_from_playback = false
	if state == State.BATTLE and not playback.live and playback.t >= playback.t_end \
			and not result_panel.visible:
		_enter_result()
	if autopilot and state == State.RESULT:
		_auto_result_frames += 1
		if _auto_result_frames > 20:
			var r: Dictionary = match_data["result"]
			if solo_mode:
				print("AUTOPILOT OK (solo): result=%s cause=%s t_end=%s" % [
					str(r.get("result")), str(r.get("cause")), str(r.get("t_end"))])
			else:
				print("AUTOPILOT OK: %d collisions, result=%s winner=%s cause=%s t_end=%s" % [
					playback.collisions.size(), str(r.get("result")), str(r.get("winner")),
					str(r.get("cause")), str(r.get("t_end"))])
			get_tree().quit(0)

func _unhandled_key_input(event: InputEvent) -> void:
	if not (event is InputEventKey) or not event.pressed:
		return
	if state != State.BATTLE and state != State.RESULT:
		return
	if playback.live:
		return  # streaming: no pause/speed/scrub/replay/collision-jump yet
	var key := (event as InputEventKey).keycode
	match key:
		KEY_SPACE:
			playback.paused = not playback.paused
		KEY_1:
			playback.speed = 0.1
		KEY_2:
			playback.speed = 0.5
		KEY_3:
			playback.speed = 1.0
		KEY_4:
			playback.speed = 2.0
		KEY_LEFT:
			playback.seek(playback.t - (2.0 if playback.speed >= 1.0 else 0.25))
		KEY_RIGHT:
			playback.seek(playback.t + (2.0 if playback.speed >= 1.0 else 0.25))
		KEY_R:
			result_panel.visible = false
			_enter_battle()
		KEY_N:
			_jump_collision(true)
		KEY_P:
			_jump_collision(false)
		KEY_F:
			cam_rig.cycle_follow()
		KEY_ESCAPE:
			if state == State.BATTLE:
				playback.seek(playback.t_end)

## Frame the next/previous collision: rewind slightly before impact, slow to
## 0.25x, move the camera close to the contact point.
func _jump_collision(forward: bool) -> void:
	var ev: Dictionary = playback.next_collision_after(playback.t) if forward \
			else playback.prev_collision_before(playback.t)
	if ev.is_empty():
		return
	var t_ev := float(ev["t"])
	playback.seek(max(0.0, t_ev - 0.6))
	playback.paused = false
	playback.speed = 0.25
	result_panel.visible = false
	if state == State.RESULT:
		state = State.BATTLE
	var x := float(ev["x"])
	var y := float(ev["y"])
	cam_rig.jump_to(Vector3(x, Arena.bowl_height(sqrt(x * x + y * y)) + 10.0, y), 100.0)
