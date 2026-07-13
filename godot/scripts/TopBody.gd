## TopBody.gd — one battling top: real geometry loaded from a runtime GLB
## (never a bundled asset), posed from trajectory steps. Rendering only —
## every number comes from the Python trajectory.
extends Node3D
class_name TopBody

var body_id: String = ""
var mesh_root: Node3D = null
var _spin_angle: float = 0.0
var _fallen_progress: float = 0.0  # 0..1 extra fall after death
var dead: bool = false

func load_glb(path: String) -> bool:
	if mesh_root != null:
		mesh_root.queue_free()
		mesh_root = null
	if not FileAccess.file_exists(path):
		push_error("TopBody: no GLB at " + path)
		return false
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	var err := doc.append_from_file(path, state)
	if err != OK:
		push_error("TopBody: GLB load error %s for %s" % [err, path])
		return false
	var scene := doc.generate_scene(state)
	if scene == null:
		push_error("TopBody: GLB generated no scene: " + path)
		return false
	# STL/CAD tops are Z-up; Godot is Y-up. Also drop the assembly so its
	# lowest point (the bit tip) touches y=0.
	var wrapper := Node3D.new()
	wrapper.name = "MeshRoot"
	wrapper.rotate_x(-PI / 2.0)
	wrapper.add_child(scene)
	add_child(wrapper)
	mesh_root = wrapper
	var aabb := _combined_aabb(wrapper)
	wrapper.position.y = -aabb.position.y
	return true

func use_placeholder(color: Color) -> void:
	if mesh_root != null:
		mesh_root.queue_free()
	var mi := MeshInstance3D.new()
	var cyl := CylinderMesh.new()
	cyl.top_radius = 25.0
	cyl.bottom_radius = 8.0
	cyl.height = 18.0
	mi.mesh = cyl
	var mat := StandardMaterial3D.new()
	mat.albedo_color = color
	mi.set_surface_override_material(0, mat)
	mi.position.y = 9.0
	var wrapper := Node3D.new()
	wrapper.add_child(mi)
	add_child(wrapper)
	mesh_root = wrapper

func _combined_aabb(root: Node3D) -> AABB:
	var aabb := AABB()
	var first := true
	var stack: Array = [root]
	while not stack.is_empty():
		var n: Node = stack.pop_back()
		if n is MeshInstance3D:
			var mi := n as MeshInstance3D
			var box: AABB = mi.global_transform * mi.get_aabb()
			aabb = box if first else aabb.merge(box)
			first = false
		for c in n.get_children():
			stack.push_back(c)
	# convert to root-local: root is at identity here (before posing), so ok
	return aabb

## Pose from an interpolated trajectory sample (sim mm coordinates: x,y in the
## horizontal plane; Godot: x->x, sim y->z, up=y). bowl_h = visual bowl height.
## z_rel is the sim's airtime height LOCAL-RELATIVE to the dish surface at
## (x,y) (Phase 2, 2026-07-13) — added on top of bowl_height_fn's result,
## same convention as sim/battle.py's world height = dish_height(r)+z.
func pose(x: float, y: float, spin: float, rot: float, lean: float, lean_az: float,
		alive: bool, delta: float, bowl_height_fn: Callable, z_rel: float = 0.0) -> void:
	var h: float = bowl_height_fn.call(sqrt(x * x + y * y)) + z_rel
	position = Vector3(x, h, y)
	dead = not alive

	if not alive:
		_fallen_progress = min(1.0, _fallen_progress + delta * 1.4)
	else:
		_fallen_progress = 0.0

	# lean tilts the spin axis toward lean_az (world horizontal direction);
	# after death, ease to fully fallen (~90deg) for a convincing settle
	var lean_now: float = lean + (PI / 2.0 - lean) * ease(_fallen_progress, 0.4)
	var lean_dir := Vector3(cos(lean_az), 0.0, sin(lean_az))
	var tilt_axis := Vector3.UP.cross(lean_dir).normalized() if lean_dir.length() > 0.5 else Vector3.RIGHT
	# spin angle from the trajectory's accumulated rot (deterministic), sign = direction
	_spin_angle = rot
	var q_spin := Quaternion(Vector3.UP, -_spin_angle)
	var q_lean := Quaternion(tilt_axis, lean_now)
	quaternion = q_lean * q_spin
