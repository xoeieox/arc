extends CanvasLayer

@onready var top_name_label: Label = $VBoxContainer/TopName
@onready var spin_label: Label = $VBoxContainer/SpinLabel
@onready var time_label: Label = $VBoxContainer/TimeLabel
@onready var status_label: Label = $VBoxContainer/StatusLabel

func set_top_name(name_str: String) -> void:
	if top_name_label:
		top_name_label.text = name_str

func update_frame(spin_rpm: float, t: float, alive: bool) -> void:
	if spin_label:
		spin_label.text = "Spin: %.0f RPM" % spin_rpm
	if time_label:
		time_label.text = "T: %.1f s" % t
	if status_label and alive:
		status_label.text = ""

func set_toppled() -> void:
	if status_label:
		status_label.text = "TOPPLED"
		status_label.add_theme_color_override("font_color", Color(1.0, 0.2, 0.2))
