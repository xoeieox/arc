## SettingsPanel.gd — the physics tuning overlay.
##
## Renders the Collider tuning catalog (sim/tuning.py --spec, fetched through
## the pipeline's tuning_spec mode) as grouped sliders with exact-entry
## fields. The panel never computes physics: it edits a {PARAM: value} dict
## that rides along on preview/match requests, so every tweak re-simulates in
## Python. Configs save as plain JSON files in <repo>/tuning/ — shareable by
## sending the file; loading one reproduces the exact physics it was saved
## with (full snapshot, not deltas).
extends Control

signal tuning_changed(overrides: Dictionary)  # full snapshot, or {} at defaults
signal ui_scale_changed(factor: float)        # display preference, NOT physics
signal closed

var config_dir: String = ""
var ui_scale: float = 1.0   # current manual UI-scale multiplier (seeded by Main)

var _spec: Dictionary = {}
var _defaults: Dictionary = {}   # name -> default
var _values: Dictionary = {}     # name -> current
var _rows: Dictionary = {}       # name -> {"slider":, "edit":, "spec":}
var _built: bool = false
var _suppress_emit: bool = false

var _config_pick: OptionButton
var _name_edit: LineEdit
var _status: Label
var _rows_box: VBoxContainer

const ACTIVE_FILE := "_active.json"
const PANEL_W := 620.0

func _ready() -> void:
	visible = false
	set_anchors_preset(Control.PRESET_FULL_RECT)
	mouse_filter = Control.MOUSE_FILTER_STOP  # swallow clicks behind the panel

func has_spec() -> bool:
	return _built

## Build the whole panel from the pipeline's tuning_spec.json payload.
func setup(spec: Dictionary, dir: String) -> void:
	_spec = spec
	config_dir = dir
	for c in get_children():
		c.queue_free()
	_rows.clear()
	_defaults.clear()
	_values.clear()

	var dim := ColorRect.new()
	dim.color = Color(0, 0, 0, 0.45)
	dim.set_anchors_preset(Control.PRESET_FULL_RECT)
	add_child(dim)

	var pc := PanelContainer.new()
	var sb := StyleBoxFlat.new()
	sb.bg_color = Color(0.10, 0.11, 0.14, 0.97)
	sb.corner_radius_top_left = 8
	sb.corner_radius_bottom_left = 8
	sb.content_margin_left = 16
	sb.content_margin_right = 16
	sb.content_margin_top = 12
	sb.content_margin_bottom = 12
	pc.add_theme_stylebox_override("panel", sb)
	pc.set_anchors_preset(Control.PRESET_RIGHT_WIDE)
	pc.offset_left = -PANEL_W
	add_child(pc)

	var root := VBoxContainer.new()
	pc.add_child(root)

	# ---- header ----
	var head := HBoxContainer.new()
	var title := Label.new()
	title.text = "Physics Tuning"
	title.add_theme_font_size_override("font_size", 22)
	title.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	head.add_child(title)
	var close_btn := Button.new()
	close_btn.text = "  Close  "
	close_btn.pressed.connect(func() -> void:
		visible = false
		emit_signal("closed"))
	head.add_child(close_btn)
	root.add_child(head)

	var sub := Label.new()
	sub.text = "Every value reaches the Python sim on the next preview/match.\nConfigs are plain JSON in tuning/ — send the file to share a setup."
	sub.modulate = Color(1, 1, 1, 0.55)
	root.add_child(sub)

	# ---- UI scale (display preference — never enters the tuning snapshot) ----
	var ui_bar := HBoxContainer.new()
	var ui_lbl := Label.new()
	ui_lbl.text = "UI scale"
	ui_lbl.custom_minimum_size = Vector2(70, 0)
	ui_bar.add_child(ui_lbl)
	var ui_slider := HSlider.new()
	ui_slider.min_value = 0.75
	ui_slider.max_value = 1.5
	ui_slider.step = 0.05
	ui_slider.value = ui_scale
	ui_slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	ui_bar.add_child(ui_slider)
	var ui_val := Label.new()
	ui_val.custom_minimum_size = Vector2(48, 0)
	ui_val.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	ui_val.text = "%.2fx" % ui_scale
	ui_bar.add_child(ui_val)
	ui_slider.value_changed.connect(func(v: float) -> void:
		ui_scale = v
		ui_val.text = "%.2fx" % v
		emit_signal("ui_scale_changed", v))
	root.add_child(ui_bar)

	# ---- config bar ----
	var bar := HBoxContainer.new()
	_config_pick = OptionButton.new()
	_config_pick.custom_minimum_size = Vector2(170, 0)
	bar.add_child(_config_pick)
	var load_btn := Button.new()
	load_btn.text = "Load"
	load_btn.pressed.connect(_load_selected)
	bar.add_child(load_btn)
	var del_btn := Button.new()
	del_btn.text = "Delete"
	del_btn.pressed.connect(_delete_selected)
	bar.add_child(del_btn)
	_name_edit = LineEdit.new()
	_name_edit.placeholder_text = "config name"
	_name_edit.custom_minimum_size = Vector2(140, 0)
	_name_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bar.add_child(_name_edit)
	var save_btn := Button.new()
	save_btn.text = "Save"
	save_btn.pressed.connect(_save_named)
	bar.add_child(save_btn)
	root.add_child(bar)

	var bar2 := HBoxContainer.new()
	var reset_all := Button.new()
	reset_all.text = "Reset all to defaults"
	reset_all.pressed.connect(func() -> void:
		_set_all(_defaults.duplicate())
		_after_change())
	bar2.add_child(reset_all)
	_status = Label.new()
	_status.modulate = Color(1, 1, 1, 0.6)
	_status.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_status.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	bar2.add_child(_status)
	root.add_child(bar2)

	# ---- scrolling parameter rows ----
	var scroll := ScrollContainer.new()
	scroll.size_flags_vertical = Control.SIZE_EXPAND_FILL
	scroll.custom_minimum_size = Vector2(PANEL_W - 40, 0)
	root.add_child(scroll)
	_rows_box = VBoxContainer.new()
	_rows_box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	scroll.add_child(_rows_box)

	var params: Array = _spec.get("params", [])
	for group in _spec.get("groups", []):
		var gl := Label.new()
		gl.text = str(group)
		gl.add_theme_font_size_override("font_size", 17)
		gl.modulate = Color(0.55, 0.75, 1.0)
		_rows_box.add_child(gl)
		for p in params:
			if str(p.get("group")) == str(group):
				_add_row(p)
		var gap := Control.new()
		gap.custom_minimum_size = Vector2(0, 10)
		_rows_box.add_child(gap)

	_built = true
	_refresh_config_list()
	_refresh_status()

func _add_row(p: Dictionary) -> void:
	var name_ := str(p["name"])
	_defaults[name_] = float(p["default"])
	_values[name_] = float(p["default"])

	var head := HBoxContainer.new()
	var lbl := Label.new()
	lbl.text = name_
	lbl.tooltip_text = str(p.get("desc", ""))
	lbl.mouse_filter = Control.MOUSE_FILTER_STOP  # tooltips need mouse
	lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	head.add_child(lbl)
	var edit := LineEdit.new()
	edit.custom_minimum_size = Vector2(110, 0)
	edit.alignment = HORIZONTAL_ALIGNMENT_RIGHT
	head.add_child(edit)
	var reset := Button.new()
	reset.text = "↺"
	reset.tooltip_text = "reset to default (%s)" % _fmt(float(p["default"]))
	head.add_child(reset)
	_rows_box.add_child(head)

	var slider := HSlider.new()
	slider.min_value = float(p["min"])
	slider.max_value = float(p["max"])
	slider.step = float(p["step"])
	slider.custom_minimum_size = Vector2(PANEL_W - 80, 14)
	_rows_box.add_child(slider)

	_rows[name_] = {"slider": slider, "edit": edit, "spec": p}
	_sync_row(name_)

	slider.value_changed.connect(func(v: float) -> void:
		if _suppress_emit:
			return
		_values[name_] = v
		edit.text = _fmt(v)
		_after_change())
	edit.text_submitted.connect(func(txt: String) -> void:
		if not txt.is_valid_float():
			edit.text = _fmt(_values[name_])
			return
		# exact entry may exceed the advisory slider range on purpose
		_values[name_] = txt.to_float()
		_sync_row(name_)
		_after_change())
	reset.pressed.connect(func() -> void:
		_values[name_] = _defaults[name_]
		_sync_row(name_)
		_after_change())

func _fmt(v: float) -> String:
	return String.num(v, 6).rstrip("0").rstrip(".") if abs(v) >= 1e-3 or v == 0.0 \
			else String.num_scientific(v)

func _sync_row(name_: String) -> void:
	var row: Dictionary = _rows[name_]
	_suppress_emit = true
	(row["slider"] as HSlider).set_value_no_signal(
		clampf(_values[name_], row["slider"].min_value, row["slider"].max_value))
	(row["edit"] as LineEdit).text = _fmt(_values[name_])
	_suppress_emit = false

func _set_all(vals: Dictionary) -> void:
	for name_ in _rows:
		_values[name_] = float(vals.get(name_, _defaults[name_]))
		_sync_row(name_)

func _n_modified() -> int:
	var n := 0
	for name_ in _values:
		if _values[name_] != _defaults[name_]:
			n += 1
	return n

func _refresh_status() -> void:
	var n := _n_modified()
	_status.text = "defaults" if n == 0 else "%d of %d off default" % [n, _values.size()]

## The dict that rides on pipeline requests: {} when everything is default
## (pure params.py), else a FULL snapshot so a saved/shared config reproduces
## the exact physics even if the shipped defaults are later retuned.
func snapshot() -> Dictionary:
	if _n_modified() == 0:
		return {}
	var out := {}
	for name_ in _values:
		out[name_] = _values[name_]
	return out

func _after_change() -> void:
	_refresh_status()
	var snap := snapshot()
	_write_config(ACTIVE_FILE, snap, "last session state (autosaved)")
	emit_signal("tuning_changed", snap)

## Show the panel with the given active overrides (from Main's session state).
func open_panel(active: Dictionary) -> void:
	if not _built:
		return
	if not active.is_empty():
		_set_all(active)
	_refresh_status()
	visible = true

# ---------------------------------------------------------------------------
# Config files: <repo>/tuning/<name>.json
# ---------------------------------------------------------------------------
func _config_path(fname: String) -> String:
	return config_dir.path_join(fname)

func _write_config(fname: String, snap: Dictionary, note: String) -> void:
	if config_dir == "":
		return
	DirAccess.make_dir_recursive_absolute(config_dir)
	var f := FileAccess.open(_config_path(fname), FileAccess.WRITE)
	if f == null:
		push_warning("cannot write " + _config_path(fname))
		return
	f.store_string(JSON.stringify({
		"format": "arc-tuning-v1",
		"name": fname.get_basename(),
		"note": note,
		"tuning": snap,
	}, "  "))
	f.close()

func _save_named() -> void:
	var raw := _name_edit.text.strip_edges()
	if raw == "":
		return
	var safe := ""
	for ch in raw:
		safe += ch if (ch.is_valid_identifier() or ch in "-_ ") else "_"
	safe = safe.replace(" ", "_")
	_write_config(safe + ".json", snapshot(), "saved from the settings panel")
	_name_edit.text = ""
	_refresh_config_list(safe)

func _refresh_config_list(select_name: String = "") -> void:
	_config_pick.clear()
	var names: Array = []
	var d := DirAccess.open(config_dir)
	if d != null:
		for f in d.get_files():
			if f.ends_with(".json") and not f.begins_with("_"):
				names.append(f.get_basename())
	names.sort()
	if names.is_empty():
		_config_pick.add_item("(no saved configs)")
		_config_pick.set_item_disabled(0, true)
		return
	for i in range(names.size()):
		_config_pick.add_item(names[i])
		if names[i] == select_name:
			_config_pick.select(i)

func _selected_config() -> String:
	if _config_pick.item_count == 0 or _config_pick.is_item_disabled(_config_pick.selected):
		return ""
	return _config_pick.get_item_text(_config_pick.selected)

func _load_selected() -> void:
	var name_ := _selected_config()
	if name_ == "":
		return
	var parsed: Variant = JSON.parse_string(
		FileAccess.get_file_as_string(_config_path(name_ + ".json")))
	if parsed == null or not (parsed is Dictionary):
		push_warning("unreadable config " + name_)
		return
	var t: Variant = parsed.get("tuning", parsed)
	if not (t is Dictionary):
		return
	var vals := _defaults.duplicate()
	for k in t:
		if _rows.has(str(k)):
			vals[str(k)] = float(t[k])
	_set_all(vals)
	_after_change()

func _delete_selected() -> void:
	var name_ := _selected_config()
	if name_ == "":
		return
	DirAccess.remove_absolute(_config_path(name_ + ".json"))
	_refresh_config_list()
