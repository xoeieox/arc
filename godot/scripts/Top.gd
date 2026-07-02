extends MeshInstance3D

var steps: Array = []
var playback_time: float = 0.0
var playback_speed: float = 1.0
var playback_index: int = 0
var spin_0_rpm: float = 3000.0
var top_name: String = "unknown"
var dead: bool = false

@onready var hud: Node = get_node_or_null("/root/Main/HUD")

func _ready() -> void:
	# Build sphere mesh
	var sphere := SphereMesh.new()
	sphere.radius = 5.0
	sphere.height = 10.0
	mesh = sphere

	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.95, 0.95, 1.0)
	mat.emission_enabled = true
	mat.emission = Color(0.6, 0.6, 0.8)
	mat.emission_energy_multiplier = 0.4
	set_surface_override_material(0, mat)

	_load_trajectory()

func _load_trajectory() -> void:
	var path := _resolve_path()
	if path == "":
		push_error("Top: no trajectory path found")
		return

	var file := FileAccess.open(path, FileAccess.READ)
	if file == null:
		push_error("Top: cannot open trajectory: " + path)
		return

	var text := file.get_as_text()
	file.close()

	var parsed: Variant = JSON.parse_string(text)
	if parsed == null:
		push_error("Top: JSON parse error in " + path)
		return

	var traj: Dictionary = parsed as Dictionary
	steps = traj.get("steps", [])
	var params_dict: Dictionary = traj.get("params", {}) as Dictionary
	spin_0_rpm = params_dict.get("SPIN_0_RPM", 3000.0)
	var props_dict: Dictionary = traj.get("props", {}) as Dictionary
	top_name = props_dict.get("name", "unknown")

	if hud:
		hud.set_top_name(top_name)

func _resolve_path() -> String:
	# Check command-line --trajectory <path>
	var args := OS.get_cmdline_args()
	for i in range(args.size() - 1):
		if args[i] == "--trajectory":
			return args[i + 1]

	# Check project setting
	if ProjectSettings.has_setting("global_customization/trajectory_path"):
		var p: String = ProjectSettings.get_setting("global_customization/trajectory_path")
		if ResourceLoader.exists(p):
			return ProjectSettings.globalize_path(p)

	# Fallback: res://trajectory.json
	var fallback := "res://trajectory.json"
	if ResourceLoader.exists(fallback):
		return ProjectSettings.globalize_path(fallback)
	return ""

func _process(delta: float) -> void:
	if steps.is_empty() or dead:
		return

	playback_time += delta * playback_speed

	# Find the step at or just before playback_time
	while playback_index + 1 < steps.size() and steps[playback_index + 1]["t"] <= playback_time:
		playback_index += 1

	var s: Dictionary = steps[playback_index]
	var x: float = s.get("x", 0.0)
	var y_pos: float = s.get("y", 0.0)
	var lean: float = s.get("lean", 0.0)
	var alive: bool = s.get("alive", true)
	var spin: float = s.get("spin", 0.0)
	var t: float = s.get("t", 0.0)

	# Godot Y is up; X and Z are horizontal. Bowl is in XZ plane.
	# Bowl surface height at radius r is r^2/160 (must match Bowl.gd's paraboloid) -
	# without following it the top sinks below the sloped wall as orbit_r grows and
	# gets hidden behind the bowl mesh instead of climbing it.
	var r := sqrt(x * x + y_pos * y_pos)
	var bowl_height := (r * r) / 160.0
	# Lean tilts the top slightly upward (visual wobble), on top of the bowl height
	position = Vector3(x, bowl_height + lean * 10.0, y_pos)

	var spin_rpm := spin * 60.0 / TAU
	if hud:
		hud.update_frame(spin_rpm, t, alive)

	if not alive or playback_index >= steps.size() - 1:
		dead = true
		if hud:
			hud.set_toppled()
