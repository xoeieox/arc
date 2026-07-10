## TrajectoryLine.gd — draws a player's own preview trajectory as a fading
## polyline above the bowl surface. Only ever shown for the player currently
## setting up: the opponent's line is never rendered (hidden-setup rule).
extends MeshInstance3D
class_name TrajectoryLine

# Comet highlight: a bright, whitened section around the "head" that fades along
# the path so the direction of travel reads clearly. The head is the top's
# current position — the launch spot while aiming (index 0), the live top during
# playback (a world position). head_position: an int vertex index, a Vector3
# world position, or null for a plain flat line (CPU/autopilot — unchanged).
const COMET_WINDOW := 55        # vertices of glow on each side of the head
const COMET_TAIL_ALPHA := 0.5   # opacity of the path away from the head

func show_trajectory(traj: Dictionary, color: Color, bowl_height_fn: Callable,
		head_position: Variant = null) -> void:
	var im := ImmediateMesh.new()
	mesh = im
	var steps: Array = traj.get("steps", [])
	if steps.size() < 2:
		return
	# build the drawn point list first (downsampled, stop at first dead sample)
	var pts: PackedVector3Array = []
	var n := steps.size()
	var stride: int = max(1, n / 600)
	for i in range(0, n, stride):
		var s: Dictionary = steps[i]
		if not bool(s.get("alive", true)):
			break
		var x := float(s["x"])
		var y := float(s["y"])
		var h: float = bowl_height_fn.call(sqrt(x * x + y * y))
		pts.append(Vector3(x, h + 3.0, y))
	if pts.size() < 2:
		return

	# resolve the comet head vertex (-1 = no comet, draw the old flat line)
	var head := -1
	if head_position is int:
		head = clampi(head_position, 0, pts.size() - 1)
	elif head_position is Vector3:
		var best := INF
		for i in range(pts.size()):
			var d := pts[i].distance_squared_to(head_position)
			if d < best:
				best = d
				head = i

	im.surface_begin(Mesh.PRIMITIVE_LINE_STRIP)
	for i in range(pts.size()):
		var vcol := color
		if head >= 0:
			var f: float = clampf(1.0 - float(absi(i - head)) / float(COMET_WINDOW), 0.0, 1.0)
			vcol = color.lerp(Color(1, 1, 1, 1), 0.6 * f)  # whiten toward the head
			vcol.a = lerpf(COMET_TAIL_ALPHA, 1.0, f)        # fade the tail
		im.surface_set_color(vcol)
		im.surface_add_vertex(pts[i])
	im.surface_end()

	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.albedo_color = color
	if head >= 0:
		mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	material_override = mat

func clear() -> void:
	mesh = ImmediateMesh.new()
