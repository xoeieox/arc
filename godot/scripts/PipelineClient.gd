## PipelineClient.gd — invokes the Collider pipeline (sim/arc_pipeline.py).
## Godot NEVER computes physics: it writes a request JSON, spawns Python
## non-blocking, polls status.json, and reads the artifacts back.
extends Node
class_name PipelineClient

signal finished(ok: bool, error: String)

var _pid: int = -1
var _out_dir: String = ""
var _busy: bool = false
var _t_started: float = 0.0
const TIMEOUT_S := 300.0

func repo_root() -> String:
	# godot/ project lives one level under the repo root
	return ProjectSettings.globalize_path("res://").get_base_dir().get_base_dir()

func runtime_dir() -> String:
	return repo_root().path_join("runtime")

func python_path() -> String:
	var env := OS.get_environment("ARC_PYTHON")
	if env != "":
		return env
	var venv := repo_root().path_join(".venv/bin/python")
	if FileAccess.file_exists(venv):
		return venv
	return "python3"

func is_busy() -> bool:
	return _busy

func request(req: Dictionary) -> bool:
	if _busy:
		push_warning("PipelineClient: already busy")
		return false
	_out_dir = runtime_dir()
	DirAccess.make_dir_recursive_absolute(_out_dir)
	var status_path := _out_dir.path_join("status.json")
	if FileAccess.file_exists(status_path):
		DirAccess.remove_absolute(status_path)
	var req_path := _out_dir.path_join("request.json")
	var f := FileAccess.open(req_path, FileAccess.WRITE)
	if f == null:
		emit_signal("finished", false, "cannot write " + req_path)
		return false
	f.store_string(JSON.stringify(req))
	f.close()

	var script := repo_root().path_join("sim/arc_pipeline.py")
	_pid = OS.create_process(python_path(), [script, req_path, _out_dir])
	if _pid <= 0:
		emit_signal("finished", false, "failed to spawn python (" + python_path() + ")")
		return false
	_busy = true
	_t_started = Time.get_ticks_msec() / 1000.0
	set_process(true)
	return true

func _process(_delta: float) -> void:
	if not _busy:
		set_process(false)
		return
	var status_path := _out_dir.path_join("status.json")
	var running := OS.is_process_running(_pid)
	if FileAccess.file_exists(status_path) and not running:
		_busy = false
		var parsed: Variant = JSON.parse_string(FileAccess.get_file_as_string(status_path))
		if parsed == null:
			emit_signal("finished", false, "unreadable status.json")
			return
		var status: Dictionary = parsed
		var err_val: Variant = status.get("error")
		var err_str: String = str(err_val) if err_val != null else ""
		emit_signal("finished", bool(status.get("ok", false)), err_str)
		return
	if not running and not FileAccess.file_exists(status_path):
		_busy = false
		emit_signal("finished", false, "python exited without writing status.json")
		return
	if Time.get_ticks_msec() / 1000.0 - _t_started > TIMEOUT_S:
		_busy = false
		OS.kill(_pid)
		emit_signal("finished", false, "pipeline timed out")

func read_json(fname: String) -> Variant:
	var path := _out_dir.path_join(fname) if _out_dir != "" else runtime_dir().path_join(fname)
	if not FileAccess.file_exists(path):
		return null
	return JSON.parse_string(FileAccess.get_file_as_string(path))

func artifact_path(fname: String) -> String:
	return runtime_dir().path_join(fname)
