extends MeshInstance3D

const R_BOWL := 80.0
const GRID_RINGS := 24
const GRID_SEGS := 48

func _ready() -> void:
	var arr := ArrayMesh.new()
	var verts := PackedVector3Array()
	var normals := PackedVector3Array()
	var uvs := PackedVector2Array()
	var indices := PackedInt32Array()

	# Paraboloid: z = r^2 / 160  (at r=80mm, z=40mm)
	for ring in range(GRID_RINGS + 1):
		var frac := float(ring) / float(GRID_RINGS)
		var r := frac * R_BOWL
		var z := (r * r) / 160.0
		for seg in range(GRID_SEGS + 1):
			var theta := float(seg) / float(GRID_SEGS) * TAU
			var x := r * cos(theta)
			var y := r * sin(theta)
			verts.append(Vector3(x, z, y))
			var dz_dr := 2.0 * r / 160.0
			var n := Vector3(-dz_dr * cos(theta), 1.0, -dz_dr * sin(theta)).normalized()
			normals.append(n)
			uvs.append(Vector2(float(seg) / float(GRID_SEGS), frac))

	for ring in range(GRID_RINGS):
		for seg in range(GRID_SEGS):
			var a := ring * (GRID_SEGS + 1) + seg
			var b := a + 1
			var c := a + (GRID_SEGS + 1)
			var d := c + 1
			indices.append_array([a, c, b, b, c, d])

	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_NORMAL] = normals
	arrays[Mesh.ARRAY_TEX_UV] = uvs
	arrays[Mesh.ARRAY_INDEX] = indices
	arr.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)

	mesh = arr

	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.25, 0.25, 0.28)
	mat.roughness = 0.85
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	set_surface_override_material(0, mat)
