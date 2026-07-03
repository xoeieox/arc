## CameraRig.gd — free orbit camera: RMB/LMB-drag orbits, wheel zooms,
## MMB pans, F cycles follow mode (free / follow P1 / follow P2 / follow
## midpoint). jump_to() frames a world point (used for collision replays).
extends Node3D
class_name CameraRig

var cam: Camera3D
var yaw: float = -0.6
var pitch: float = -0.55
var dist: float = 260.0
var target: Vector3 = Vector3.ZERO
var follow_mode: int = 0  # 0 free, 1 P1, 2 P2, 3 midpoint
var follow_nodes: Array = []  # [TopBody, TopBody]
var _dragging: bool = false
var _panning: bool = false

func _ready() -> void:
	cam = Camera3D.new()
	cam.far = 5000.0
	cam.near = 1.0
	cam.fov = 55.0
	add_child(cam)
	_update_transform()

func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_RIGHT or mb.button_index == MOUSE_BUTTON_LEFT:
			_dragging = mb.pressed
		elif mb.button_index == MOUSE_BUTTON_MIDDLE:
			_panning = mb.pressed
		elif mb.button_index == MOUSE_BUTTON_WHEEL_UP and mb.pressed:
			dist = max(40.0, dist * 0.9)
		elif mb.button_index == MOUSE_BUTTON_WHEEL_DOWN and mb.pressed:
			dist = min(1200.0, dist * 1.1)
	elif event is InputEventMouseMotion:
		var mm := event as InputEventMouseMotion
		if _dragging:
			yaw -= mm.relative.x * 0.008
			pitch = clamp(pitch - mm.relative.y * 0.008, -1.45, -0.05)
			follow_mode = follow_mode  # orbiting is allowed while following
		elif _panning:
			var right := cam.global_transform.basis.x
			var fwd := -cam.global_transform.basis.z
			fwd.y = 0.0
			fwd = fwd.normalized()
			target += (-right * mm.relative.x + fwd * mm.relative.y) * dist * 0.0015
			follow_mode = 0

func cycle_follow() -> int:
	follow_mode = (follow_mode + 1) % 4
	return follow_mode

func jump_to(point: Vector3, distance: float = 90.0) -> void:
	follow_mode = 0
	target = point
	dist = distance

func _process(_delta: float) -> void:
	match follow_mode:
		1:
			if follow_nodes.size() > 0 and is_instance_valid(follow_nodes[0]):
				target = follow_nodes[0].position
		2:
			if follow_nodes.size() > 1 and is_instance_valid(follow_nodes[1]):
				target = follow_nodes[1].position
		3:
			if follow_nodes.size() > 1 and is_instance_valid(follow_nodes[0]) and is_instance_valid(follow_nodes[1]):
				target = (follow_nodes[0].position + follow_nodes[1].position) * 0.5
	_update_transform()

func _update_transform() -> void:
	var offset := Vector3(
		dist * cos(pitch) * sin(yaw),
		-dist * sin(pitch),
		dist * cos(pitch) * cos(yaw))
	cam.global_position = target + offset
	cam.look_at(target, Vector3.UP)
