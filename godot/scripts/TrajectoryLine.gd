## TrajectoryLine.gd — draws a player's own preview trajectory as a fading
## polyline above the bowl surface. Only ever shown for the player currently
## setting up: the opponent's line is never rendered (hidden-setup rule).
extends MeshInstance3D
class_name TrajectoryLine

func show_trajectory(traj: Dictionary, color: Color, bowl_height_fn: Callable) -> void:
	var im := ImmediateMesh.new()
	mesh = im
	var steps: Array = traj.get("steps", [])
	if steps.size() < 2:
		return
	im.surface_begin(Mesh.PRIMITIVE_LINE_STRIP)
	var n := steps.size()
	var stride: int = max(1, n / 600)
	for i in range(0, n, stride):
		var s: Dictionary = steps[i]
		if not bool(s.get("alive", true)):
			break
		var x := float(s["x"])
		var y := float(s["y"])
		var h: float = bowl_height_fn.call(sqrt(x * x + y * y))
		im.surface_set_color(color)
		im.surface_add_vertex(Vector3(x, h + 3.0, y))
	im.surface_end()
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.albedo_color = color
	material_override = mat

func clear() -> void:
	mesh = ImmediateMesh.new()
