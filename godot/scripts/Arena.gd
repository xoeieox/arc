## Arena.gd — decorative bowl + arena boundary ring + collision markers.
## Pure rendering; the paraboloid height function is shared with TopBody
## placement so tops visually ride the bowl surface.
extends Node3D
class_name Arena

# Defaults mirror sim/params.py stadium geometry; a physics-tuning config
# that moves the stadium dials re-syncs these via apply_geometry() so the
# rendered dish stays the exact surface the sim runs on.
static var R_BOWL := 160.0
static var R_OUT := 180.0
static var WALL_SLOPE := 0.5
static var PROFILE_EXP := 2.5

var _markers: Node3D
var _bowl_mi: MeshInstance3D
var _ring_mi: MeshInstance3D

static func bowl_height(r: float) -> float:
	# The same surface the physics runs on:
	# z'(r) = WALL_SLOPE*(r/R_BOWL)^PROFILE_EXP inside R_BOWL, so
	# z(r) = SLOPE*R_BOWL/(EXP+1) * (r/R_BOWL)^(EXP+1), flat catch strip
	# outside (no sloped ledge).
	var rc: float = min(r, R_BOWL) / R_BOWL
	return WALL_SLOPE * R_BOWL / (PROFILE_EXP + 1.0) * pow(rc, PROFILE_EXP + 1.0)

## Sync the rendered stadium to an active tuning snapshot ({} = defaults).
static func apply_geometry(tuning: Dictionary) -> void:
	R_BOWL = float(tuning.get("R_BOWL_MM", 160.0))
	R_OUT = float(tuning.get("R_OUT_MM", 180.0))
	WALL_SLOPE = float(tuning.get("BOWL_WALL_SLOPE", 0.5))
	PROFILE_EXP = float(tuning.get("BOWL_PROFILE_EXP", 2.5))

func rebuild_geometry() -> void:
	if _bowl_mi != null:
		_bowl_mi.queue_free()
	if _ring_mi != null:
		_ring_mi.queue_free()
	_build_bowl()
	_build_out_ring()

func _ready() -> void:
	_build_bowl()
	_build_out_ring()
	_markers = Node3D.new()
	_markers.name = "CollisionMarkers"
	add_child(_markers)

	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-55, -30, 0)
	light.light_energy = 1.2
	light.shadow_enabled = true
	add_child(light)
	var fill := DirectionalLight3D.new()
	fill.rotation_degrees = Vector3(-30, 140, 0)
	fill.light_energy = 0.4
	add_child(fill)

	var env := WorldEnvironment.new()
	var e := Environment.new()
	e.background_mode = Environment.BG_COLOR
	e.background_color = Color(0.07, 0.075, 0.095)
	e.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	e.ambient_light_color = Color(0.5, 0.52, 0.6)
	e.ambient_light_energy = 0.6
	env.environment = e
	add_child(env)

func _build_bowl() -> void:
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var rings := 28
	var segs := 64
	for i in range(rings):
		var r0 := R_OUT * float(i) / rings
		var r1 := R_OUT * float(i + 1) / rings
		for j in range(segs):
			var a0 := TAU * float(j) / segs
			var a1 := TAU * float(j + 1) / segs
			var p00 := Vector3(r0 * cos(a0), bowl_height(r0), r0 * sin(a0))
			var p01 := Vector3(r0 * cos(a1), bowl_height(r0), r0 * sin(a1))
			var p10 := Vector3(r1 * cos(a0), bowl_height(r1), r1 * sin(a0))
			var p11 := Vector3(r1 * cos(a1), bowl_height(r1), r1 * sin(a1))
			st.add_vertex(p00); st.add_vertex(p10); st.add_vertex(p11)
			st.add_vertex(p00); st.add_vertex(p11); st.add_vertex(p01)
	st.generate_normals()
	var mi := MeshInstance3D.new()
	mi.mesh = st.commit()
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.16, 0.17, 0.21)
	mat.metallic = 0.15
	mat.roughness = 0.85
	mi.set_surface_override_material(0, mat)
	add_child(mi)
	_bowl_mi = mi

func _build_out_ring() -> void:
	var im := ImmediateMesh.new()
	var mi := MeshInstance3D.new()
	mi.mesh = im
	im.surface_begin(Mesh.PRIMITIVE_LINE_STRIP)
	for j in range(129):
		var a := TAU * float(j) / 128.0
		im.surface_add_vertex(Vector3(R_OUT * cos(a), bowl_height(R_OUT) + 0.5, R_OUT * sin(a)))
	im.surface_end()
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.albedo_color = Color(0.9, 0.25, 0.25)
	mi.material_override = mat
	add_child(mi)
	_ring_mi = mi

var _marker_events: Array = []

func clear_markers() -> void:
	for c in _markers.get_children():
		c.queue_free()
	_marker_events.clear()

## One small emissive marker per collision event; brightness scales with
## impulse. Markers only light up near their event's playback time — call
## update_markers(t) each frame.
func add_collision_markers(events: Array) -> void:
	clear_markers()
	var max_j := 1.0
	for ev in events:
		max_j = max(max_j, float(ev.get("impulse", 0.0)))
	for ev in events:
		var mi := MeshInstance3D.new()
		var s := SphereMesh.new()
		var strength: float = float(ev.get("impulse", 0.0)) / max_j
		s.radius = 1.2 + 2.0 * strength
		s.height = s.radius * 2.0
		mi.mesh = s
		var mat := StandardMaterial3D.new()
		mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		mat.albedo_color = Color(1.0, 0.5 + 0.5 * (1.0 - strength), 0.2, 0.85)
		mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		mi.set_surface_override_material(0, mat)
		var x := float(ev.get("x", 0.0))
		var y := float(ev.get("y", 0.0))
		mi.position = Vector3(x, bowl_height(sqrt(x * x + y * y)) + 6.0, y)
		mi.visible = false
		_markers.add_child(mi)
		_marker_events.append(float(ev.get("t", 0.0)))

const MARKER_WINDOW_S := 1.5

func update_markers(t: float) -> void:
	var kids := _markers.get_children()
	for i in range(min(kids.size(), _marker_events.size())):
		var dt: float = abs(_marker_events[i] - t)
		var mi := kids[i] as MeshInstance3D
		mi.visible = dt < MARKER_WINDOW_S
		if mi.visible:
			mi.scale = Vector3.ONE * (1.0 + 0.6 * (1.0 - dt / MARKER_WINDOW_S))
