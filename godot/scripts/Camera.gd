extends Camera3D

# Set at runtime rather than as a tscn-authored Transform3D: a transform baked
# directly into the scene file doesn't reliably reach the rendering server on
# a plain `godot --path` launch (only via editor Play) - camera ends up
# positioned correctly per get_transform() but renders nothing until touched
# in code. look_at() here is the fix, not just a style preference.
func _ready() -> void:
	global_position = Vector3(0, 130, 130)
	look_at(Vector3(0, 15, 0), Vector3.UP)
