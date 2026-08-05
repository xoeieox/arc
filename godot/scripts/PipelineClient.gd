## PipelineClient.gd — invokes the Collider pipeline (sim/arc_pipeline.py).
## Godot NEVER computes physics: it writes a request JSON, spawns Python
## non-blocking, polls status.json, and reads the artifacts back.
extends Node
class_name PipelineClient

signal finished(ok: bool, error: String)
## Emitted while busy, at most every STREAM_POLL_S, carrying only the NEW
## records read since the last emission (never the full accumulated
## history) — so a listener never has to dedup. {"new_steps": [...],
## "new_events": [...]}. A request whose mode has no stream file (e.g.
## "preview", or an older Python without this feature) simply never emits
## this — pure enhancement, no capability handshake needed.
signal progress(data: Dictionary)

var _pid: int = -1
var _out_dir: String = ""
var _busy: bool = false
var _t_started: float = 0.0
# Must exceed the WORST-CASE legitimate compute for the longest request, not
# the typical one. A "match" runs t_max = 300 s of sim time (arc_pipeline.py)
# and two-body battles measure ~1.15x SLOWER than realtime at 8000 rpm, worse
# at higher spin — so a match that runs to the wire legitimately costs ~350 s+
# and the old 300 s ceiling killed it mid-flight ("pipeline timed out").
# Matches usually end early on topple/ring-out, which is why this only ever
# failed intermittently. 1200 s leaves headroom at the documented 2.6x-slower
# extreme while still catching a genuinely hung process.
const TIMEOUT_S := 1200.0

var _stream_path: String = ""
var _stream_offset: int = 0
var _stream_partial_line: String = ""
var _stream_poll_accum: float = 0.0
const STREAM_POLL_S := 0.35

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
	_stream_path = _out_dir.path_join("stream_%s.jsonl" % str(req.get("mode", "")))
	if FileAccess.file_exists(_stream_path):
		DirAccess.remove_absolute(_stream_path)
	_stream_offset = 0
	_stream_partial_line = ""
	_stream_poll_accum = 0.0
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

func _process(delta: float) -> void:
	if not _busy:
		set_process(false)
		return
	_stream_poll_accum += delta
	if _stream_poll_accum >= STREAM_POLL_S:
		_stream_poll_accum = 0.0
		_tail_stream()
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

## Tails _stream_path by byte offset (never re-reads the whole growing
## file), buffers any trailing partial line, and emits "progress" with only
## the records new since the last call. A missing/never-appearing stream
## file (older Python, or "preview"/"setup" modes that don't write one) is a
## silent permanent no-op — the feature this enables is purely additive.
func _tail_stream() -> void:
	if not FileAccess.file_exists(_stream_path):
		return
	var f := FileAccess.open(_stream_path, FileAccess.READ)
	if f == null:
		return
	var len_ := f.get_length()
	if len_ <= _stream_offset:
		f.close()
		return
	f.seek(_stream_offset)
	var chunk := f.get_buffer(len_ - _stream_offset).get_string_from_utf8()
	_stream_offset = len_
	f.close()

	var text := _stream_partial_line + chunk
	var lines := text.split("\n")
	_stream_partial_line = lines[-1]  # "" if the chunk ended exactly on a line boundary
	var new_steps: Array = []
	var new_events: Array = []
	for i in range(lines.size() - 1):
		var line := lines[i].strip_edges()
		if line == "":
			continue
		var parsed: Variant = JSON.parse_string(line)
		if parsed == null:
			continue  # a torn/corrupt line — skip rather than crash the poll
		var rec: Dictionary = parsed
		match rec.get("kind", ""):
			"batch":
				for s in rec.get("steps", []):
					new_steps.push_back(s)
				for ev in rec.get("collisions", []):
					new_events.push_back(ev)
			# "stream_header"/"done" carry no per-step data Playback needs
			_:
				pass
	if new_steps.size() > 0 or new_events.size() > 0:
		emit_signal("progress", {"new_steps": new_steps, "new_events": new_events})

func read_json(fname: String) -> Variant:
	var path := _out_dir.path_join(fname) if _out_dir != "" else runtime_dir().path_join(fname)
	if not FileAccess.file_exists(path):
		return null
	return JSON.parse_string(FileAccess.get_file_as_string(path))

func artifact_path(fname: String) -> String:
	return runtime_dir().path_join(fname)
