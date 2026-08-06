## Arena.gd — decorative bowl (or box) + arena boundary ring + collision
## markers. Pure rendering; the height function is shared with TopBody
## placement so tops visually ride the arena surface.
extends Node3D
class_name Arena

# Defaults mirror sim/params.py stadium geometry; a physics-tuning config
# that moves the stadium dials re-syncs these via apply_geometry() so the
# rendered dish stays the exact surface the sim runs on.
static var R_BOWL := 160.0
static var R_OUT := 180.0
static var WALL_SLOPE := 0.5
static var PROFILE_EXP := 2.5
# Outer zones — see battle.dish_slope. R_WALL defaults to R_BOWL (no apron)
# and RIM_SLOPE to LEDGE_SLOPE (no wall band), which together collapse the
# surface to the two-zone dish this file rendered before 2026-08-05.
static var LEDGE_SLOPE := 0.0
static var R_WALL := 160.0
static var RIM_SLOPE := 0.0
static var WALL_EXP := 2.0

# Arena shape (solo mode only — see Main.gd/arc_pipeline.py's arena_shape).
# "bowl" (default) is the circular sloped dish above. "box" is a flat
# rectangular floor with vertical walls; set via set_shape().
static var SHAPE := "bowl"
static var BOX_HX := 260.0
static var BOX_HY := 170.0
static var BOX_MARGIN := 20.0

var _markers: Node3D
var _bowl_mi: MeshInstance3D
var _ring_mi: MeshInstance3D

static func bowl_height(r: float) -> float:
	# The same surface the physics runs on. Box stadium: flat floor, height 0
	# everywhere (dish_slope()/dish_height() are 0 for box in battle.py too) —
	# every caller of this function (TopBody pose, ghosts, collision markers,
	# camera framing) keeps working unchanged since a flat floor's height
	# doesn't depend on position.
	if SHAPE == "box":
		return 0.0
	# A term-for-term port of battle.dish_height's three zones:
	#   centre dish   z'(r) = WALL_SLOPE*(r/R_BOWL)^PROFILE_EXP
	#   outer apron   z'(r) = LEDGE_SLOPE
	#   boundary wall z'(r) = LEDGE + (RIM-LEDGE)*u^WALL_EXP,
	#                         u = (r-R_WALL)/(R_OUT-R_WALL)
	# Before 2026-08-05 this clamped r to R_BOWL and rendered a flat strip
	# outside regardless of WALL_LEDGE_SLOPE — so the drawn surface silently
	# diverged from the one physics ran on for any sloped-apron config. It
	# does not any more: the wall is real geometry now, and the whole point
	# is that the player can see what contains them.
	var r_wall: float = max(R_WALL, R_BOWL)
	var r_out: float = max(R_OUT, r_wall)
	var z_rim: float = WALL_SLOPE * R_BOWL / (PROFILE_EXP + 1.0)
	if r <= R_BOWL:
		return z_rim * pow(r / R_BOWL, PROFILE_EXP + 1.0)
	# One expression for apron+wall, and an exact (not is_equal_approx)
	# comparison, so this stays arithmetically identical to dish_height rather
	# than merely close — same reason as the comment there.
	var z: float = z_rim + (r - R_BOWL) * LEDGE_SLOPE
	if r <= r_wall or RIM_SLOPE == LEDGE_SLOPE:
		return z
	var q: float = max(WALL_EXP, 0.0001)
	var w: float = max(r_out - r_wall, 0.0001)
	var u: float = (r - r_wall) / w
	return z + (RIM_SLOPE - LEDGE_SLOPE) * w * pow(u, q + 1.0) / (q + 1.0)

## Sync the rendered stadium to an active tuning snapshot ({} = defaults).
static func apply_geometry(tuning: Dictionary) -> void:
	R_BOWL = float(tuning.get("R_BOWL_MM", 160.0))
	R_OUT = float(tuning.get("R_OUT_MM", 180.0))
	WALL_SLOPE = float(tuning.get("BOWL_WALL_SLOPE", 0.5))
	PROFILE_EXP = float(tuning.get("BOWL_PROFILE_EXP", 2.5))
	LEDGE_SLOPE = float(tuning.get("WALL_LEDGE_SLOPE", 0.0))
	R_WALL = float(tuning.get("R_WALL_MM", R_BOWL))
	RIM_SLOPE = float(tuning.get("WALL_RIM_SLOPE", LEDGE_SLOPE))
	WALL_EXP = float(tuning.get("WALL_PROFILE_EXP", 2.0))
	BOX_HX = float(tuning.get("BOX_HALF_X_MM", 260.0))
	BOX_HY = float(tuning.get("BOX_HALF_Y_MM", 170.0))
	BOX_MARGIN = float(tuning.get("BOX_OUT_MARGIN_MM", 20.0))

## Solo mode's arena-shape toggle (orthogonal to the numeric tuning snapshot —
## see params.py's STADIUM_SHAPE comment on why shape isn't a tuning param).
static func set_shape(shape: String) -> void:
	SHAPE = shape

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
	if SHAPE == "box":
		_add_box_floor(st)
		_add_box_walls(st)
	else:
		# Two radial segments so a steep wall band gets its own tessellation:
		# a uniform 28 rings out to R_WALL would put only 2-3 across a 40 mm
		# boundary wall that climbs 150+ mm, rendering it as a faceted cliff.
		var r_wall: float = clamp(max(R_WALL, R_BOWL), 0.0, R_OUT)
		var radii: Array[float] = []
		for i in range(29):
			radii.append(r_wall * float(i) / 28.0)
		if R_OUT > r_wall:
			for i in range(1, 17):
				radii.append(r_wall + (R_OUT - r_wall) * float(i) / 16.0)
		var segs := 64
		for i in range(radii.size() - 1):
			var r0: float = radii[i]
			var r1: float = radii[i + 1]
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

## Flat floor quad, extending slightly past the wall (the box-shape analogue
## of the bowl's flat catch strip past the rim).
func _add_box_floor(st: SurfaceTool) -> void:
	var ex := BOX_HX + BOX_MARGIN
	var ey := BOX_HY + BOX_MARGIN
	var p00 := Vector3(-ex, 0.0, -ey)
	var p10 := Vector3(ex, 0.0, -ey)
	var p11 := Vector3(ex, 0.0, ey)
	var p01 := Vector3(-ex, 0.0, ey)
	st.add_vertex(p00); st.add_vertex(p10); st.add_vertex(p11)
	st.add_vertex(p00); st.add_vertex(p11); st.add_vertex(p01)

## A low perimeter curb at the box walls (BOX_HX/BOX_HY) so the recoil has a
## visible surface to bounce off — same rim-depth order of magnitude as the
## bowl's rendered dish.
const BOX_WALL_HEIGHT := 20.0

func _add_box_walls(st: SurfaceTool) -> void:
	var h := BOX_WALL_HEIGHT
	var sides := [
		[Vector3(-BOX_HX, 0.0, -BOX_HY), Vector3(BOX_HX, 0.0, -BOX_HY)],   # -Y wall
		[Vector3(BOX_HX, 0.0, -BOX_HY), Vector3(BOX_HX, 0.0, BOX_HY)],     # +X wall
		[Vector3(BOX_HX, 0.0, BOX_HY), Vector3(-BOX_HX, 0.0, BOX_HY)],     # +Y wall
		[Vector3(-BOX_HX, 0.0, BOX_HY), Vector3(-BOX_HX, 0.0, -BOX_HY)],   # -X wall
	]
	for side in sides:
		var a: Vector3 = side[0]
		var b: Vector3 = side[1]
		var a_top := a + Vector3(0, h, 0)
		var b_top := b + Vector3(0, h, 0)
		st.add_vertex(a); st.add_vertex(b); st.add_vertex(b_top)
		st.add_vertex(a); st.add_vertex(b_top); st.add_vertex(a_top)

func _build_out_ring() -> void:
	var im := ImmediateMesh.new()
	var mi := MeshInstance3D.new()
	mi.mesh = im
	im.surface_begin(Mesh.PRIMITIVE_LINE_STRIP)
	if SHAPE == "box":
		var ex := BOX_HX + BOX_MARGIN
		var ey := BOX_HY + BOX_MARGIN
		var corners := [Vector3(-ex, 0, -ey), Vector3(ex, 0, -ey),
			Vector3(ex, 0, ey), Vector3(-ex, 0, ey), Vector3(-ex, 0, -ey)]
		for c in corners:
			im.surface_add_vertex(c + Vector3(0, 0.5, 0))
	else:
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
