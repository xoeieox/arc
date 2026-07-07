## BuilderPanel.gd — the visual combo builder overlay. Pure UI: it renders
## the alphabetical part catalog (runtime/builder_catalog.json, produced by
## sim/builder.py) as a thumbnail grid, tracks the blade/ratchet/bit
## selection, and emits signals; Main.gd owns every pipeline call. No
## physics, no filesystem writes (rendering-and-input-only invariant).
extends Control
class_name BuilderPanel

signal assemble_requested(selection: Dictionary)
signal corpus_requested
signal closed

const LAYERS := ["blade", "ratchet", "bit"]
const LAYER_TITLES := {"blade": "Blade", "ratchet": "Ratchet", "bit": "Bit"}
const GRID_COLUMNS := 5

var catalog: Dictionary = {}          # builder_catalog.json contents
var active_layer: String = "blade"
var selection: Dictionary = {"blade": {}, "ratchet": {}, "bit": {}}
var player: String = "P1"

var _slot_buttons: Dictionary = {}    # layer -> Button
var _slot_thumbs: Dictionary = {}     # layer -> TextureRect
var _slot_names: Dictionary = {}      # layer -> Label
var _grid: GridContainer
var _header: Label
var _assemble_btn: Button
var _hint: Label
var _name_edit: LineEdit
var _tex_cache: Dictionary = {}       # png path -> Texture2D

func _ready() -> void:
	set_anchors_preset(Control.PRESET_FULL_RECT)
	visible = false

	var dim := ColorRect.new()
	dim.color = Color(0, 0, 0, 0.55)
	dim.set_anchors_preset(Control.PRESET_FULL_RECT)
	add_child(dim)

	var center := CenterContainer.new()
	center.set_anchors_preset(Control.PRESET_FULL_RECT)
	add_child(center)

	var panel := PanelContainer.new()
	var sb := StyleBoxFlat.new()
	sb.bg_color = Color(0.10, 0.11, 0.14, 0.97)
	sb.corner_radius_top_left = 10
	sb.corner_radius_top_right = 10
	sb.corner_radius_bottom_left = 10
	sb.corner_radius_bottom_right = 10
	sb.content_margin_left = 16
	sb.content_margin_right = 16
	sb.content_margin_top = 12
	sb.content_margin_bottom = 14
	panel.add_theme_stylebox_override("panel", sb)
	panel.custom_minimum_size = Vector2(820, 600)
	center.add_child(panel)

	var box := VBoxContainer.new()
	panel.add_child(box)

	# header row: title + corpus switch + close
	var head := HBoxContainer.new()
	_header = Label.new()
	_header.add_theme_font_size_override("font_size", 22)
	_header.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	head.add_child(_header)
	var corpus_btn := Button.new()
	corpus_btn.text = "Change corpus…"
	corpus_btn.pressed.connect(func() -> void: emit_signal("corpus_requested"))
	head.add_child(corpus_btn)
	var close_btn := Button.new()
	close_btn.text = "  ✕  "
	close_btn.pressed.connect(func() -> void:
		visible = false
		emit_signal("closed"))
	head.add_child(close_btn)
	box.add_child(head)

	var sub := Label.new()
	sub.text = "click a layer, then pick a part — parts come from your local corpus"
	sub.modulate = Color(1, 1, 1, 0.55)
	box.add_child(sub)
	box.add_child(_v_spacer(8))

	# layer slot row: current blade / ratchet / bit selection
	var slots := HBoxContainer.new()
	slots.alignment = BoxContainer.ALIGNMENT_CENTER
	for layer in LAYERS:
		var b := Button.new()
		b.toggle_mode = true
		b.custom_minimum_size = Vector2(250, 120)
		b.pressed.connect(_set_active_layer.bind(layer))
		var inner := VBoxContainer.new()
		inner.set_anchors_preset(Control.PRESET_FULL_RECT)
		inner.alignment = BoxContainer.ALIGNMENT_CENTER
		inner.mouse_filter = Control.MOUSE_FILTER_IGNORE
		var t := Label.new()
		t.text = LAYER_TITLES[layer]
		t.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
		t.modulate = Color(1, 1, 1, 0.6)
		inner.add_child(t)
		var tr := TextureRect.new()
		tr.custom_minimum_size = Vector2(64, 64)
		tr.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
		tr.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
		tr.size_flags_horizontal = Control.SIZE_SHRINK_CENTER
		inner.add_child(tr)
		var n := Label.new()
		n.text = "(none)"
		n.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
		n.clip_text = true
		n.custom_minimum_size = Vector2(230, 0)
		inner.add_child(n)
		b.add_child(inner)
		slots.add_child(b)
		_slot_buttons[layer] = b
		_slot_thumbs[layer] = tr
		_slot_names[layer] = n
	box.add_child(slots)
	box.add_child(_v_spacer(8))

	# part grid for the active layer
	var scroll := ScrollContainer.new()
	scroll.custom_minimum_size = Vector2(780, 290)
	scroll.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_grid = GridContainer.new()
	_grid.columns = GRID_COLUMNS
	_grid.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	scroll.add_child(_grid)
	box.add_child(scroll)
	box.add_child(_v_spacer(10))

	# footer: combo name + assemble
	var foot := HBoxContainer.new()
	var name_lbl := Label.new()
	name_lbl.text = "Combo name:"
	foot.add_child(name_lbl)
	_name_edit = LineEdit.new()
	_name_edit.text = "MyCombo"
	_name_edit.custom_minimum_size = Vector2(180, 0)
	foot.add_child(_name_edit)
	_hint = Label.new()
	_hint.text = ""
	_hint.modulate = Color(1, 1, 1, 0.6)
	_hint.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_hint.clip_text = true
	foot.add_child(_hint)
	_assemble_btn = Button.new()
	_assemble_btn.text = "  Assemble & analyze  "
	_assemble_btn.pressed.connect(_on_assemble)
	foot.add_child(_assemble_btn)
	box.add_child(foot)

func _v_spacer(h: float) -> Control:
	var c := Control.new()
	c.custom_minimum_size = Vector2(0, h)
	return c

## Show the builder for a player with a loaded catalog dictionary.
func open(for_player: String, cat: Dictionary) -> void:
	player = for_player
	catalog = cat
	_header.text = "Combo Builder — %s" % player
	# default the ratchet to the generated standard one so only blade+bit are
	# required clicks (it is the entry with file == null)
	if selection["ratchet"].is_empty():
		for r in catalog.get("ratchets", []):
			if r.get("file") == null:
				selection["ratchet"] = r
				break
	_set_active_layer(active_layer)
	_refresh_slots()
	visible = true

func _layer_entries(layer: String) -> Array:
	return catalog.get(layer + "s", [])

func _set_active_layer(layer: String) -> void:
	active_layer = layer
	for l in LAYERS:
		_slot_buttons[l].set_pressed_no_signal(l == layer)
	for c in _grid.get_children():
		c.queue_free()
	for entry in _layer_entries(layer):
		_grid.add_child(_make_cell(entry))

func _make_cell(entry: Dictionary) -> Button:
	var b := Button.new()
	b.custom_minimum_size = Vector2(148, 150)
	b.pressed.connect(_on_part_picked.bind(entry))
	var inner := VBoxContainer.new()
	inner.set_anchors_preset(Control.PRESET_FULL_RECT)
	inner.alignment = BoxContainer.ALIGNMENT_CENTER
	inner.mouse_filter = Control.MOUSE_FILTER_IGNORE
	var tr := TextureRect.new()
	tr.custom_minimum_size = Vector2(100, 100)
	tr.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
	tr.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
	tr.size_flags_horizontal = Control.SIZE_SHRINK_CENTER
	tr.texture = _thumb(entry)
	inner.add_child(tr)
	var n := Label.new()
	n.text = str(entry.get("name", "?"))
	n.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	n.clip_text = true
	n.custom_minimum_size = Vector2(140, 0)
	n.tooltip_text = n.text
	inner.add_child(n)
	b.add_child(inner)
	b.tooltip_text = n.text
	return b

func _thumb(entry: Dictionary) -> Texture2D:
	var path: Variant = entry.get("thumb")
	if path == null or str(path) == "":
		return null
	var p := str(path)
	if _tex_cache.has(p):
		return _tex_cache[p]
	if not FileAccess.file_exists(p):
		return null
	var img := Image.load_from_file(p)
	if img == null:
		return null
	var tex := ImageTexture.create_from_image(img)
	_tex_cache[p] = tex
	return tex

func _on_part_picked(entry: Dictionary) -> void:
	selection[active_layer] = entry
	_refresh_slots()

func _refresh_slots() -> void:
	for layer in LAYERS:
		var e: Dictionary = selection[layer]
		_slot_names[layer].text = str(e.get("name", "(none)")) if not e.is_empty() else "(none)"
		_slot_thumbs[layer].texture = _thumb(e) if not e.is_empty() else null
	_assemble_btn.disabled = selection["blade"].is_empty() or selection["bit"].is_empty()
	_hint.text = "" if not _assemble_btn.disabled else "  pick a blade and a bit"

func set_hint(msg: String) -> void:
	_hint.text = "  " + msg

func _on_assemble() -> void:
	# a ratchet that ships as multiple physical pieces (e.g. a numbered side +
	# height core pair) carries a "files" list; send all of them, or just
	# "file" for a single-piece ratchet (null -> generated standard)
	var ratchet_sel: Dictionary = selection["ratchet"]
	var ratchet_val: Variant = ratchet_sel.get("files")
	if ratchet_val == null:
		ratchet_val = ratchet_sel.get("file")
	emit_signal("assemble_requested", {
		"player": player,
		"name": _name_edit.text,
		"blade": selection["blade"].get("folder"),
		"ratchet": ratchet_val,
		"bit": selection["bit"].get("file"),
	})
