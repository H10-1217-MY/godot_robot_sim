extends CharacterBody3D

@export_group("Avoidance watchdog 12.10")
@export var enable_avoidance_watchdog: bool = true
@export var watchdog_window_seconds: float = 10.0
@export var watchdog_min_avoidance_fraction: float = 0.8
@export var watchdog_max_displacement: float = 0.25
@export var watchdog_max_attempts: int = 3
@export var watchdog_turn_seconds: float = 1.6
@export_group("")
var wd_time: float = 0.0
var wd_avoid: float = 0.0
var wd_origin: Vector3 = Vector3.ZERO
var wd_extent: float = 0.0
var wd_attempts: int = 0
var wd_stopped: bool = false
var wd_events: Array = []
var wd_path: String = ""
var wd_used: bool = false

# 移動パラメータ
@export var move_speed: float = 4.0
@export var turn_speed: float = 2.0

# 車輪パラメータ
@export var wheel_radius: float = 0.3
@export var wheel_distance: float = 1.3

# 障害物との安全距離  
@export var safe_distance: float = 1.2

# 自動運転の状態
var auto_mode: bool = false
var avoiding: bool = false
var avoid_direction: float = 0.0
var clear_time: float = 0.0
# 車輪
@onready var left_wheel: MeshInstance3D = $LeftWheel
@onready var right_wheel: MeshInstance3D = $RightWheel

# センサー
@onready var front_sensor: RayCast3D = $FrontSensor
@onready var front_shape_sensor: ShapeCast3D = $FrontShapeSensor
@onready var left_sensor: RayCast3D = $LeftSensor
@onready var right_sensor: RayCast3D = $RightSensor
@onready var ground_sensor: RayCast3D = $GroundSensor
@onready var heatmap: Node = $"../Heatmap"
# 移動履歴
var position_history: Array[Vector3] = []
# ========================================
# グリッドによる走行履歴
# ========================================

# グリッドの一辺の長さ（m）
@export var grid_size: float = 1.0

# 分析対象となる時間（秒）
@export var grid_window_seconds: float = 30.0

# ログの出力間隔（秒）
@export var grid_report_interval: float = 5.0

# 各マスの訪問回数
var grid_visit_counts: Dictionary = {}

# 直近30秒間の訪問イベント
var grid_events: Array[Dictionary] = []

# 経過時間
var grid_elapsed: float = 0.0
var grid_report_timer: float = 0.0

# 最後に訪問したマス
var last_grid_cell: Vector2i = Vector2i.ZERO
var has_last_grid_cell: bool = false


# 履歴の記録間隔
var history_timer: float = 0.0
var sample_interval: float = 0.5

# 10秒分 + 開始地点
var max_samples: int = 21

# ========================================
# CSVログ
# ========================================
var csv_file: FileAccess = null
var edge_experience_csv_path: String = ""
var exploration_diagnostic_csv_path: String = ""
# 移動効率の判定値（仮）
@export var efficiency_threshold: float = 0.2

# ========================================
# 行き詰まり検知・脱出
# ========================================

@export var stuck_time_limit: float = 0.8
@export var escape_turn_duration: float = 1.4

var stuck_timer: float = 0.0
var escape_turn_timer: float = 0.0
var escape_direction: float = -1.0

# ========================================
# Baseline 02: 探索停滞時だけ進行方向を変える
# インスペクターでOFFにするとBaseline 01として動作
# ========================================
@export var enable_exploration_recovery: bool = false

# 新規探索率が30%未満
@export var exploration_rate_threshold: float = 0.30

# 直近30秒の新規訪問マス数が10以下
@export var exploration_new_cells_limit: int = 20

# 2回連続で条件を満たしたら介入
@export var exploration_confirm_reports: int = 2

# 強制旋回する時間
@export var exploration_turn_duration: float = 0.6

# 介入後の待機時間
@export var exploration_cooldown: float = 20.0

var low_exploration_reports: int = 0
var exploration_turn_timer: float = 0.0
var exploration_cooldown_timer: float = 0.0
var exploration_turn_direction: float = -1.0
var exploration_recovery_count: int = 0

# ShapeCast3D比較実験（OFFなら従来のRayCast3Dで制御）
@export var use_shape_cast: bool = true
@export var sensor_comparison_logs: bool = true
var sensor_comparison_timer: float = 0.0

# ========================================
# Baseline 05: 未知領域の境界 + A* 経路探索
# Baseline 04との比較時は enable_visit_guidance をOFFにする
# ========================================
@export var enable_frontier_navigation: bool = true
@onready var frontier_planner: FrontierPlanner = $FrontierPlanner

# ========================================
# Baseline 04: 周辺の訪問回数に基づく進路選択
# ========================================
@export var enable_visit_guidance: bool = false
@export var guidance_decision_interval: float = 1.5
@export var guidance_scan_distance: float = 3.0
@export var guidance_body_half_width: float = 0.65
@export var guidance_floor_margin: float = 0.9
@export var guidance_turn_deadzone_degrees: float = 15.0

var guidance_decision_timer: float = 0.0
var guidance_turning: bool = false
var guidance_target_direction: Vector3 = Vector3.ZERO
var guidance_decisions: int = 0
var guidance_turns: int = 0
var obstacle_avoidances: int = 0
var edge_avoidances: int = 0
var physical_stuck_recoveries: int = 0

# ========================================
# Baseline 06: 局所訪問履歴誘導 + Frontier / A* のハイブリッド
# 探索制御のみを切り替え、安全回避は最優先のまま。
# ========================================
@export var enable_hybrid_navigation: bool = true
@export var hybrid_scan_interval: float = 0.5
@export var hybrid_min_local_seconds: float = 4.0
@export var hybrid_min_frontier_seconds: float = 7.0
@export var hybrid_enter_local_cells: int = 3
@export var hybrid_exit_local_cells: int = 1
# LOCALからFRONTIERへ移るまで、低候補状態が連続して必要な秒数
@export var hybrid_local_stagnation_seconds: float = 2.5
# Baseline 07: switch OFF to reproduce Baseline 06.
@export var enable_goal_recovery: bool = true

# 0=LOCAL, 1=FRONTIER, 2=REEXPLORE, 3=COMPLETE (Baseline 11.2)
var hybrid_mode: int = 0
var hybrid_mode_elapsed: float = 0.0
var hybrid_scan_timer: float = 0.0
var hybrid_switches: int = 0
var hybrid_local_frames: int = 0
var hybrid_frontier_frames: int = 0
var hybrid_near_unvisited: int = 0
var hybrid_local_stagnation_elapsed: float = 0.0


# Baseline 11.1: re-use LOCAL guidance when no planned target remains.
# Never relax physical safety or clear the experience dictionaries.
@export var enable_reexplore: bool = true
@export_range(0.5, 60.0, 0.5) var reexplore_no_goal_seconds: float = 5.0
@export_range(1.0, 60.0, 1.0) var reexplore_evaluation_seconds: float = 10.0
@export_range(5.0, 300.0, 5.0) var reexplore_window_seconds: float = 30.0
var reexplore_no_goal_elapsed: float = 0.0
var reexplore_entries: int = 0
var reexplore_returns: int = 0
var reexplore_evaluations: int = 0
var reexplore_windows_completed: int = 0
var reexplore_frames: int = 0
var reexplore_total_seconds: float = 0.0
var reexplore_new_cells: int = 0
var reexplore_started_at: float = 0.0
var reexplore_window_started_at: float = 0.0
var reexplore_window_start_new: int = 0
var reexplore_next_eval_at: float = 0.0
var reexplore_last_window_new: int = 0
var reexplore_last_state: String = ""

# Baseline 11.2: conservative, latched termination of a static-map mission.
# Evaluate only in REEXPLORE, never relax physical safety or erase experience.
@export var enable_exploration_completion: bool = true
@export_range(0, 20, 1) var completion_max_new_cells: int = 1
@export_range(1, 10, 1) var completion_required_low_windows: int = 2
var completion_low_windows: int = 0
var completion_window_eligible: bool = true
var completion_last_gate: String = "NOT_REEXPLORING"
var completion_events: int = 0
var completion_time: float = -1.0
var completion_reason: String = ""

# Baseline 12.1: partial completion requires evidence AND low progress.
@export_range(0.0, 1.0, 0.01) var deferred_completion_min_coverage: float = 0.95
var completion_window_gate: String = ""
var completion_deferred_cells: int = 0

# Baseline 12.2: observation only. Nothing in navigation consumes these values.
@export var enable_strategy_evaluation: bool = true
var strategy_evaluation_active: bool = false
var strategy_csv: FileAccess = null
var strategy_csv_path: String = ""
var strategy_totals: Array[Dictionary] = []
var strategy_previous: Array[Dictionary] = []
var strategy_previous_time: float = 0.0
var strategy_previous_visited: int = 0
const STRATEGY_NAMES: Array[String] = ["LOCAL", "FRONTIER", "REEXPLORE"]
const STRATEGY_KEYS: Array[String] = [
	"time_s", "distance_m", "new_cells", "revisit_entries", "avoidance_s",
	"obstacle_avoidances", "floor_avoidances", "physical_stuck_recoveries",
	"goal_stalls", "astar_replans", "fallback_frames"
]


# Baseline 12.3: context-conditioned observation, not a navigation input.
@export var enable_context_evaluation: bool = true
@export_range(5.0, 120.0, 1.0) var context_window_seconds: float = 30.0
@export_range(1.0, 30.0, 1.0) var context_min_sample_seconds: float = 5.0
var context_evaluation_active: bool = false
var context_episode_csv: FileAccess = null
var context_summary_path: String = ""
var context_episode: Dictionary = {}
var context_stats: Dictionary = {}
var context_buckets: Dictionary = {}
var context_episode_count: int = 0
var context_recent_stalls: Array[float] = []

# Baseline 12.4: shadow decisions only. Never changes navigation or learning data.
@export var enable_shadow_strategy_selection: bool = true
@export_range(1, 20, 1) var shadow_min_valid_samples: int = 2
@export_range(0.0, 1.0, 0.01) var shadow_min_relative_gain: float = 0.10
@export_range(0.0, 1.0, 0.005) var shadow_min_absolute_gain: float = 0.005
var shadow_selection_active: bool = false
var shadow_csv: FileAccess = null
var shadow_decisions: int = 0
var shadow_comparisons: int = 0
var shadow_alternative_recommendations: int = 0
# Baseline 12.5: persistent strategy evidence, separate from run-local counters.
@export var enable_persistent_strategy_memory: bool = true
@export var memory_same_environment_only: bool = false
const MEMORY_DIRECTORY: String = "user://strategy_memory_v1"
const MEMORY_SCHEMA: String = "context_strategy_v1"
var memory_active: bool = false
var memory_prior_buckets: Dictionary = {}
var memory_prior_runs_by_bucket: Dictionary = {}
var memory_loaded_runs: int = 0
var memory_loaded_ids: Dictionary = {}
var memory_environment: String = ""
var memory_run_id: String = ""
var memory_settings: String = ""
var memory_summary_path: String = ""
var memory_saved: bool = false
var memory_interrupted: bool = false
# Baseline 12.6: bounded, count-based trials between LOCAL and FRONTIER.
# No learned greedy selection yet. Completion and physical safety remain authoritative.
@export var enable_active_strategy_trials: bool = true
@export_range(5.0, 30.0, 1.0) var trial_duration_seconds: float = 30.0
@export_range(0.0, 300.0, 5.0) var trial_warmup_seconds: float = 30.0
@export_range(10.0, 300.0, 5.0) var trial_cooldown_seconds: float = 60.0
@export_range(1, 10, 1) var trial_max_per_run: int = 4
@export_range(1, 20, 1) var trial_target_valid_samples: int = 2
const TRIAL_MEMORY_DIRECTORY: String = "user://strategy_memory_v2_active"
const TRIAL_POLICY: String = "bounded_local_frontier_v1"
var trials_enabled: bool = false
var trial_running: bool = false
var trial_csv: FileAccess = null
var trial_attempted_keys: Dictionary = {}
var trial_info: Dictionary = {}
var trial_next_allowed_at: float = 0.0
var trial_count: int = 0
var trial_valid_count: int = 0
var trial_total_seconds: float = 0.0
var trial_total_new: int = 0
var trial_end_requested: String = ""

# Baseline 12.7: arbitration BEFORE normal rule transitions.
@export var enable_policy_experiment: bool = true
@export var enable_learned_strategy_selection: bool = true
@export var policy_freeze_memory: bool = true
@export_range(5.0, 30.0, 1.0) var policy_hold_seconds: float = 30.0
@export_range(0.0, 300.0, 5.0) var policy_warmup_seconds: float = 30.0
@export_range(10.0, 300.0, 5.0) var policy_cooldown_seconds: float = 60.0
@export_range(1, 10, 1) var policy_max_per_run: int = 4
const POLICY_MEMORY_DIRECTORY: String = "user://strategy_memory_v3_policy"
const POLICY_NAME: String = "bounded_transition_arbitration_v1"
var policy_experiment_active: bool = false
var policy_logging_ready: bool = false
var policy_running: bool = false
var policy_decision_csv: FileAccess = null
var policy_hold_csv: FileAccess = null
var policy_info: Dictionary = {}
var policy_attempted_keys: Dictionary = {}
var policy_next_allowed_at: float = 0.0
var policy_decision_count: int = 0
var policy_comparison_count: int = 0
var policy_prefer_count: int = 0
var policy_hold_count: int = 0
var policy_valid_count: int = 0
var policy_total_seconds: float = 0.0
var policy_total_new: int = 0

# Baseline 12.8: passive observation only. Never feeds back into policy evidence.
@export var enable_policy_observation: bool = true
const OBS_MEMORY_DIRECTORY: String = "user://strategy_memory_v4_observation"
const OBS_HORIZONS: Array[int] = [30, 60, 120]
const OBS_MAP_KEYS: Array[String] = ["state", "unknown", "reachable_unvisited", "frontier_available",
	"frontier_without_temporary", "frontier_after_deferral", "reachable_map_cells", "reachable_map_visited",
	"reachable_after_deferral_cells", "reachable_after_deferral_visited", "disconnected", "edge_blocked",
	"goal_excluded", "deferred", "unsafe_clearance", "unsafe_floor", "occupied", "current_unvisited"]
var obs_state_csv: FileAccess = null
var obs_follow_csv: FileAccess = null
var obs_pending: Array[Dictionary] = []
var obs_prior_environments: Dictionary = {}
var obs_state_rows: int = 0
var obs_follow_rows: int = 0
var obs_complete_rows: int = 0

# Baseline 12.9: decision-level memory, strictly shadow-only.
@export var enable_decision_memory: bool = true
@export_range(2, 20, 1) var decision_min_runs: int = 2
@export_range(1, 10, 1) var decision_min_environments: int = 2
@export_range(0.0, 10.0, 0.1) var decision_min_gain_cells: float = 1.0
@export_group("Active decision learning 12.11")
@export var enable_active_decision_learning: bool = false
@export_range(1, 10, 1) var decision_trial_target_runs: int = 2
@export_range(1, 4, 1) var decision_trial_max_per_run: int = 2
@export_group("Experience quality 12.12")
@export var enable_experience_quality: bool = true
@export_range(1, 10, 1) var quality_max_safety_runs_per_environment: int = 2
const DEC12_DIRECTORY: String = "user://strategy_memory_v7_quality"
var quality_results: Dictionary = {}
var quality_prior: Dictionary = {}
var quality_safety: Dictionary = {}
var quality_csv: FileAccess = null
var decision_trial_count: int = 0
var decision_trial_keys: Dictionary = {}
var decision_trial_csv: FileAccess = null
const DEC11_DIRECTORY: String = "user://strategy_memory_v6_active_decision"
const DEC9_DIRECTORY: String = "user://strategy_memory_v5_decision"
const DEC9_SCHEMA: String = "decision_outcome_v1"
const DEC9_REASONS: Array[String] = ["INSUFFICIENT_EVIDENCE", "RULE_BEST_OR_GAIN_TOO_SMALL", "CONTROL_ONLY", "RETAIN_BY_EXPERIENCE", "ACTIVE_DECISION_KEEP", "ACTIVE_DECISION_SWITCH"]
var dec9_csv: FileAccess = null
var dec9_states: Dictionary = {}
var dec9_records: Array[Dictionary] = []
var dec9_prior: Dictionary = {}
var dec9_loaded_ids: Dictionary = {}
var dec9_rows: int = 0
var dec9_recommendations: int = 0

const CONTEXT_STAGES: Array[String] = ["C00_50", "C50_70", "C70_80", "C80_PLUS"]
const CONTEXT_NEAR: Array[String] = ["N0_1", "N2", "N3_PLUS"]
const CONTEXT_START_KEYS: Array[String] = [
	"start_visited", "start_coverage_rate", "start_near_unvisited", "start_diagnostic_state",
	"start_unknown", "start_reachable_unvisited", "start_frontier_available",
	"start_reachable_map_cells", "start_reachable_map_visited", "start_disconnected",
	"start_blocked_edges", "start_excluded_goals", "start_deferred_edges", "start_deferred_cells",
	"start_recent_new_30s", "start_recent_revisits_30s", "start_recent_goal_stalls_30s",
	"start_x", "start_z", "start_avoiding"
]


func is_exploration_completion_active() -> bool:
	return enable_exploration_completion and is_reexplore_active()


func completion_gate_is_eligible(gate: String) -> bool:
	return gate == "ELIGIBLE" or gate == "ELIGIBLE_WITH_DEFERRED"


func deferred_completion_gate(summary: Dictionary) -> String:
	# Only reachable cells cut off by the deferred edges qualify. Ordinary
	# disconnected cells, unexplored map, and reachable cooldowns still veto.
	if str(summary["state"]) != "NO_CURRENT_MAP_TARGET":
		return str(summary["state"])
	if int(summary["unknown"]) > 0 or frontier_planner.known_free_count + frontier_planner.known_occupied_count != 400:
		return "UNKNOWN_MAP_CELLS"
	if frontier_planner.recovery_replan_pending or int(summary["edge_blocked"]) > 0 or int(summary["goal_excluded"]) > 0:
		return "TEMPORARY_RESTRICTIONS"
	var total: int = int(summary["reachable_map_cells"])
	var visited: int = int(summary["reachable_map_visited"])
	var deferred: int = int(summary["deferred"])
	var remaining_total: int = int(summary["reachable_after_deferral_cells"])
	if (total <= 0 or remaining_total <= 0 or visited + deferred != total
		or int(summary["reachable_after_deferral_visited"]) != remaining_total
		or int(summary["disconnected"]) > 0 or int(summary["current_unvisited"]) > 0
		or int(summary["reachable_unvisited"]) > 0 or int(summary["frontier_available"]) > 0
		or int(summary["frontier_without_temporary"]) > 0):
		return "UNRESOLVED_REACHABILITY"
	if float(visited) / float(total) < deferred_completion_min_coverage:
		return "DEFERRED_COVERAGE_TOO_LOW"
	return "ELIGIBLE_WITH_DEFERRED"


func completion_gate(summary: Dictionary) -> String:
	if frontier_planner.is_edge_deferral_active() and int(summary.get("deferred", 0)) > 0:
		return deferred_completion_gate(summary)
	# The exclusive diagnostics classify VISITED first; check raw known map
	# counts too, so a visited but as-yet unknown cell cannot pass this gate.
	if str(summary["state"]) != "NO_CURRENT_MAP_TARGET":
		return str(summary["state"])
	if int(summary["unknown"]) > 0 or frontier_planner.known_free_count + frontier_planner.known_occupied_count != 400:
		return "UNKNOWN_MAP_CELLS"
	if (int(summary["edge_blocked"]) > 0 or int(summary["goal_excluded"]) > 0
		or frontier_planner.edge_blocked_until.size() > 0
		or frontier_planner.goal_excluded_until.size() > 0
		or frontier_planner.recovery_replan_pending):
		return "TEMPORARY_RESTRICTIONS"
	if (int(summary["reachable_map_cells"]) <= 0
		or int(summary["reachable_map_visited"]) != int(summary["reachable_map_cells"])
		or int(summary["disconnected"]) > 0
		or int(summary["current_unvisited"]) > 0
		or int(summary["reachable_unvisited"]) > 0
		or int(summary["frontier_available"]) > 0
		or int(summary["frontier_without_temporary"]) > 0):
		return "UNRESOLVED_REACHABILITY"
	return "ELIGIBLE"


func update_completion_evidence(summary: Dictionary, window_due: bool, window_new: int) -> bool:
	# A failed intermediate check invalidates the current observation window.
	# A fresh eligible window must follow before we count low progress again.
	completion_last_gate = completion_gate(summary)
	if not completion_gate_is_eligible(completion_last_gate):
		completion_low_windows = 0
		completion_window_eligible = false
	elif completion_window_gate != completion_last_gate:
		# Do not mix normal and partial-completion evidence across windows.
		completion_low_windows = 0
		completion_window_eligible = false
	if not window_due:
		return false
	var qualified: bool = completion_window_eligible and completion_gate_is_eligible(completion_last_gate)
	if qualified and window_new <= completion_max_new_cells:
		completion_low_windows += 1
	else:
		completion_low_windows = 0
	print("[Baseline11.2] 終了判定 | 時間:%.1f秒 | 区間新規:%d | 区間適格:%s | 低成果:%d/%d | 条件:%s" % [
		grid_elapsed, window_new, str(qualified), completion_low_windows,
		completion_required_low_windows, completion_last_gate
	])
	# Carry the current boundary check into the next window as its start check.
	completion_window_eligible = completion_gate_is_eligible(completion_last_gate)
	completion_window_gate = completion_last_gate
	return qualified and completion_low_windows >= completion_required_low_windows


func finish_exploration(summary: Dictionary) -> void:
	completion_events += 1
	completion_time = grid_elapsed
	completion_deferred_cells = int(summary.get("deferred", 0))
	completion_reason = "LOW_PROGRESS_WITH_DEFERRED" if completion_last_gate == "ELIGIBLE_WITH_DEFERRED" else "LOW_PROGRESS_AND_NO_MAP_TARGETS"
	switch_hybrid_mode(3)
	velocity = Vector3.ZERO
	avoiding = false
	clear_time = 0.0
	stuck_timer = 0.0
	escape_turn_timer = 0.0
	exploration_turn_timer = 0.0
	print("[Baseline11.2] 探索終了 #%d | 時間:%.3f秒 | 理由:%s | 低成果:%d/%d | 再探索新規:%d" % [
		completion_events, completion_time, completion_reason, completion_low_windows,
		completion_required_low_windows, reexplore_new_cells
	])


func completion_status_text() -> String:
	return "[Baseline11.2] 完了:%s | 低成果:%d/%d | 区間適格:%s | 条件:%s | 終了回数:%d | 終了時刻:%.3f | 理由:%s" % [
		str(hybrid_mode == 3), completion_low_windows, completion_required_low_windows,
		str(completion_window_eligible), completion_last_gate, completion_events,
		completion_time, completion_reason
	]


func is_reexplore_active() -> bool:
	return enable_reexplore and is_exploration_diagnostics_active()


func hybrid_mode_name() -> String:
	if hybrid_mode == 3:
		return "COMPLETE_WITH_DEFERRED" if completion_reason == "LOW_PROGRESS_WITH_DEFERRED" else "COMPLETE"
	if hybrid_mode == 2:
		return "REEXPLORE"
	return "LOCAL" if hybrid_mode == 0 else "FRONTIER"


func start_reexplore(state: String, summary: Dictionary) -> void:
	if is_exploration_completion_active():
		completion_low_windows = 0
		completion_last_gate = completion_gate(summary)
		completion_window_eligible = completion_gate_is_eligible(completion_last_gate)
		completion_window_gate = completion_last_gate
	reexplore_entries += 1
	reexplore_last_state = state
	reexplore_started_at = grid_elapsed
	reexplore_window_started_at = grid_elapsed
	reexplore_window_start_new = reexplore_new_cells
	reexplore_next_eval_at = grid_elapsed + maxf(reexplore_evaluation_seconds, 1.0)
	print("[Baseline11.1] 再探索開始 #%d | 時間:%.1f秒 | 理由:%s | 目標なし:%.2f秒" % [
		reexplore_entries, grid_elapsed, state, reexplore_no_goal_elapsed
	])
	switch_hybrid_mode(2)


func update_reexplore(delta: float) -> Vector2:
	# Only called from the existing safety-cleared branch. Evaluation uses
	# auto-run time, including avoidance; execution can be delayed by avoidance.
	# Keep the existing near-unvisited telemetry fresh in the new mode.
	hybrid_scan_timer -= delta
	if hybrid_scan_timer <= 0.0:
		hybrid_scan_timer = maxf(hybrid_scan_interval, 0.1)
		hybrid_near_unvisited = count_safe_nearby_unvisited_cells()
	var window_due: bool = grid_elapsed - reexplore_window_started_at >= maxf(reexplore_window_seconds, 5.0)
	if grid_elapsed >= reexplore_next_eval_at or window_due:
		var snapshot: Dictionary = frontier_planner.build_exploration_diagnostics()
		var summary: Dictionary = snapshot["summary"]
		reexplore_last_state = str(summary["state"])
		reexplore_evaluations += 1
		reexplore_next_eval_at = grid_elapsed + maxf(reexplore_evaluation_seconds, 1.0)
		var window_new: int = reexplore_new_cells - reexplore_window_start_new
		print("[Baseline11.1] 再評価 #%d | 時間:%.1f秒 | 状態:%s | 到達候補:%d | 境界候補:%d | 区間新規:%d" % [
			reexplore_evaluations, grid_elapsed, reexplore_last_state,
			summary["reachable_unvisited"], summary["frontier_available"], window_new
		])
		if window_due:
			reexplore_windows_completed += 1
			reexplore_last_window_new = window_new
			print("[Baseline11.1] 観測区間 #%d | %.1f秒 | 新規:%d | 状態:%s" % [
				reexplore_windows_completed, grid_elapsed - reexplore_window_started_at,
				window_new, reexplore_last_state
			])
			reexplore_window_started_at = grid_elapsed
			reexplore_window_start_new = reexplore_new_cells
		if is_exploration_completion_active():
			if update_completion_evidence(summary, window_due, window_new):
				# Only evaluated in the safety-cleared branch. Never stop in midair.
				if is_on_floor():
					finish_exploration(summary)
					return Vector2.ZERO
				completion_low_windows = 0
				completion_window_eligible = false
				completion_last_gate = "NOT_ON_FLOOR"
		if reexplore_last_state == "TARGETS_AVAILABLE" and policy_allow_transition(1, summary):
			# BFS indicates a candidate, not physical success. Replan normally.
			if is_exploration_completion_active():
				completion_low_windows = 0
				completion_window_eligible = true
				completion_last_gate = "TARGETS_AVAILABLE"
			reexplore_returns += 1
			print("[Baseline11.1] FRONTIER復帰 #%d | 時間:%.1f秒 | 再探索:%.1f秒" % [
				reexplore_returns, grid_elapsed, grid_elapsed - reexplore_started_at
			])
			switch_hybrid_mode(1)
			hybrid_frontier_frames += 1
			return frontier_planner.tick(delta)
	# Continue the existing visit-guidance policy until termination is justified.
	reexplore_frames += 1
	return update_visit_guidance(delta)


func reexplore_status_text() -> String:
	var episode_seconds: float = grid_elapsed - reexplore_started_at if hybrid_mode == 2 else 0.0
	var window_new: int = reexplore_new_cells - reexplore_window_start_new if hybrid_mode == 2 else 0
	return "[Baseline11.1] mode:%s | 目標なし:%.2f秒 | 開始:%d 復帰:%d 再評価:%d 区間:%d | 累積再探索:%.1f秒 今回:%.1f秒 | 新規累積:%d 区間新規:%d 前回完了区間:%d | 最終再評価:%s" % [
		hybrid_mode_name(), reexplore_no_goal_elapsed, reexplore_entries, reexplore_returns,
		reexplore_evaluations, reexplore_windows_completed, reexplore_total_seconds,
		episode_seconds, reexplore_new_cells, window_new, reexplore_last_window_new, reexplore_last_state
	]


func update_hybrid_navigation(delta: float) -> Vector2:
	hybrid_mode_elapsed += delta
	if hybrid_mode == 2:
		return update_reexplore(delta)
	hybrid_scan_timer -= delta
	if hybrid_scan_timer <= 0.0:
		hybrid_scan_timer = maxf(hybrid_scan_interval, 0.1)
		hybrid_near_unvisited = count_safe_nearby_unvisited_cells()
		if hybrid_mode == 0:
			# 近傍未訪問マスが少ない状態が継続した場合だけFRONTIERへ移る。
			# 判定が回復したら蓄積時間はリセット（連続判定）。
			if hybrid_near_unvisited <= hybrid_exit_local_cells:
				hybrid_local_stagnation_elapsed += maxf(hybrid_scan_interval, 0.1)
			else:
				hybrid_local_stagnation_elapsed = 0.0
			if (
				hybrid_mode_elapsed >= hybrid_min_local_seconds
				and hybrid_local_stagnation_elapsed >= hybrid_local_stagnation_seconds
				and policy_allow_transition(1)
			):
				print("[Hybrid06-delay] 低候補状態 %.1f秒継続 → FRONTIER" % hybrid_local_stagnation_elapsed)
				switch_hybrid_mode(1)
		else:
			# 目的地を維持し、A*を使う利点を損なわない。
			# 現在の目標を訪問できた場合か、目標がない場合にだけ戻る。
			var goal: Vector2i = frontier_planner.goal_cell
			var goal_done: bool = goal == FrontierPlanner.NO_GOAL
			if not goal_done:
				goal_done = int(grid_visit_counts.get(goal, 0)) > 0
			if (
				hybrid_mode_elapsed >= hybrid_min_frontier_seconds
				and hybrid_near_unvisited >= hybrid_enter_local_cells
				and goal_done
				and not frontier_planner.recovery_replan_pending
				and policy_allow_transition(0)
			):
				switch_hybrid_mode(0)

	if hybrid_mode == 0:
		hybrid_local_frames += 1
		return update_visit_guidance(delta)
	var controls: Vector2 = frontier_planner.tick(delta)
	if is_reexplore_active():
		# Require an actual planning attempt with no target, not just an empty
		# path cleared by avoidance or a pending recovery replan.
		if (frontier_planner.goal_cell == FrontierPlanner.NO_GOAL
			and frontier_planner.path.size() < 2
			and not frontier_planner.recovery_replan_pending):
			reexplore_no_goal_elapsed += delta
			if reexplore_no_goal_elapsed >= maxf(reexplore_no_goal_seconds, 0.5):
				var snapshot: Dictionary = frontier_planner.build_exploration_diagnostics()
				var summary: Dictionary = snapshot["summary"]
				var state: String = str(summary["state"])
				if state == "NO_CURRENT_MAP_TARGET" or state == "TEMPORARILY_RESTRICTED":
					start_reexplore(state, summary)
					return update_reexplore(delta)
				# A diagnostic mismatch or outside-map pose is not completion.
				reexplore_no_goal_elapsed = 0.0
		else:
			reexplore_no_goal_elapsed = 0.0
	hybrid_frontier_frames += 1
	return controls


func switch_hybrid_mode(next_mode: int) -> void:
	if next_mode == hybrid_mode:
		return
	if policy_running:
		policy_finish("MODE_CHANGE")
	hybrid_mode = next_mode
	reexplore_no_goal_elapsed = 0.0
	hybrid_mode_elapsed = 0.0
	hybrid_local_stagnation_elapsed = 0.0
	hybrid_switches += 1
	guidance_turning = false
	guidance_decision_timer = 0.0
	if hybrid_mode == 1:
		# 新しいフロンティア目標を選び直す。
		frontier_planner.reset_navigation()
	else:
		# LOCAL中の描画や経路を残さない。占有地図は保持。
		frontier_planner.reset_navigation()
	print("[Hybrid06] %sに切替 (近傍未訪問:%d, 切替:%d回)" % [
		hybrid_mode_name(),
		hybrid_near_unvisited, hybrid_switches
	])


func count_safe_nearby_unvisited_cells() -> int:
	# 進める方向にある「異なる」未訪問グリッドを数える。
	# 04と同じ5方向/3サンプル。衝突レイヤー2と床境界を確認する。
	var seen: Dictionary = {}
	var forward_direction: Vector3 = -global_transform.basis.z
	forward_direction.y = 0.0
	forward_direction = forward_direction.normalized()
	for degree in [-60.0, -30.0, 0.0, 30.0, 60.0]:
		var direction: Vector3 = forward_direction.rotated(Vector3.UP, deg_to_rad(degree))
		if not is_guidance_direction_safe(direction):
			continue
		for distance in [1.0, 2.0, 3.0]:
			var point: Vector3 = global_position + direction * distance
			var cell: Vector2i = Vector2i(
				floori(point.x / grid_size), floori(point.z / grid_size)
			)
			if int(grid_visit_counts.get(cell, 0)) == 0:
				seen[cell] = true
	return seen.size()

func _physics_process(delta: float) -> void:
	# 自動運転の切り替え
	if Input.is_action_just_pressed("toggle_auto"):
		if auto_mode and context_evaluation_active:
			if policy_running:
				policy_finish("AUTO_OFF")
			if trial_running:
				trial_finish("AUTO_OFF")
			context_close_episode("AUTO_OFF")
			obs_update("AUTO_OFF")
			if memory_active and hybrid_mode != 3:
				memory_interrupted = true
		if auto_mode and wd_used and not wd_stopped:
			wd_save("AUTO_OFF")
		auto_mode = not auto_mode
		wd_stopped = false
		wd_attempts = 0
		wd_reset_window()
		avoiding = false
		clear_time = 0.0
		stuck_timer = 0.0
		escape_turn_timer = 0.0
		low_exploration_reports = 0
		exploration_turn_timer = 0.0
		exploration_cooldown_timer = 0.0
		guidance_turning = false
		guidance_decision_timer = 0.0
		hybrid_mode = 0
		completion_low_windows = 0
		completion_window_eligible = true
		completion_last_gate = "NOT_REEXPLORING"
		completion_window_gate = ""
		completion_deferred_cells = 0
		reexplore_no_goal_elapsed = 0.0
		reexplore_last_state = ""
		hybrid_mode_elapsed = 0.0
		hybrid_scan_timer = 0.0
		hybrid_local_stagnation_elapsed = 0.0
		if enable_frontier_navigation or enable_hybrid_navigation:
			frontier_planner.reset_navigation()
		if auto_mode:
			print("自動運転 ON")
		else:
			print("自動運転 OFF")

	# COMPLETE is latched until Space releases auto mode or the scene restarts.
	# The simulation body is held still; no new mission time or map updates.
	if auto_mode and (hybrid_mode == 3 or wd_stopped):
		velocity = Vector3.ZERO
		return

	# 2種類の前方センサーの結果を取得
	var ray_front_distance: float = get_sensor_distance(front_sensor)
	# 最新の位置・形状でクエリを行い、当たり判定を更新する
	front_shape_sensor.force_shapecast_update()
	var shape_front_distance: float = get_shape_front_distance(front_shape_sensor)
	var front_distance: float = shape_front_distance if use_shape_cast else ray_front_distance

	# 1秒ごとに、障害物を検知している間のみ比較ログを出す
	if sensor_comparison_logs:
		sensor_comparison_timer += delta
		if sensor_comparison_timer >= 1.0:
			sensor_comparison_timer -= 1.0
			if front_sensor.is_colliding() or front_shape_sensor.is_colliding():
				print(
					"[前方センサー比較] Ray: %s (%.2fm) | Shape: %s (%.2fm) | 制御: %s"
					% [
						str(front_sensor.is_colliding()), ray_front_distance,
						str(front_shape_sensor.is_colliding()), shape_front_distance,
						"ShapeCast" if use_shape_cast else "RayCast"
					]
				)

	var left_distance: float = get_sensor_distance(left_sensor)
	var right_distance: float = get_sensor_distance(right_sensor)
	var ground_detected: bool = ground_sensor.is_colliding()

	# 旋回・回避中でも環境を観測して、既知地図を更新する
	if auto_mode and (enable_frontier_navigation or enable_hybrid_navigation):
		frontier_planner.observe(delta)

	var move_input: float = 0.0
	var turn_input: float = 0.0
	var strategy_before: PackedInt64Array = PackedInt64Array()
	var strategy_avoidance_frame: bool = false
	if auto_mode and strategy_evaluation_active:
		strategy_before = strategy_event_counters()

	if auto_mode:
		# 探索停滞対策には一定のクールダウンを設ける
		exploration_cooldown_timer = maxf(
			0.0, exploration_cooldown_timer - delta
		)

		if exploration_turn_timer > 0.0:
			# 探索停滞時の進行方向変更: その場で旋回
			# 回避状態/停滞検知はこの間は実行しない
			turn_input = exploration_turn_direction
			exploration_turn_timer = maxf(0.0, exploration_turn_timer - delta)
			if exploration_turn_timer <= 0.0:
				print("探索停滞対策 → 旋回終了")

		else:
			# 通常の障害物・床端回避 (Baseline 01と共通)
			if not avoiding and (front_distance <= safe_distance or not ground_detected):
				if enable_hybrid_navigation and enable_goal_recovery and hybrid_mode == 1:
					print("[回避診断] 制御距離:%.3fm | 安全距離:%.2fm | 床:%s | 目標:%s" % [
						front_distance, safe_distance, str(ground_detected), str(frontier_planner.goal_cell)
					])
				avoiding = true
				clear_time = 0.0
				guidance_turning = false
				guidance_decision_timer = guidance_decision_interval
				if enable_frontier_navigation or enable_hybrid_navigation:
					frontier_planner.pause_navigation_for_avoidance()
				if not ground_detected:
					edge_avoidances += 1
					avoid_direction = -1.0
					print("床の端を検知 → 右旋回")
				elif left_distance >= right_distance:
					obstacle_avoidances += 1
					avoid_direction = 1.0
					print("障害物検知 → 左旋回")
				else:
					obstacle_avoidances += 1
					avoid_direction = -1.0
					print("障害物検知 → 右旋回")

			if avoiding:
				strategy_avoidance_frame = true
				turn_input = avoid_direction
				if escape_turn_timer > 0.0:
					escape_turn_timer = maxf(0.0, escape_turn_timer - delta)
					clear_time = 0.0
				else:
					if front_distance > safe_distance + 0.5 and ground_detected:
						clear_time += delta
					else:
						clear_time = 0.0

					if clear_time >= 0.4:
						avoiding = false
						clear_time = 0.0
						print("回避完了 → 前進再開")
			else:
				if enable_hybrid_navigation:
					var hybrid_controls: Vector2 = trial_navigation(delta) if trials_enabled else update_hybrid_navigation(delta)
					move_input = hybrid_controls.x
					turn_input = hybrid_controls.y
				elif enable_frontier_navigation:
					var frontier_controls: Vector2 = frontier_planner.tick(delta)
					move_input = frontier_controls.x
					turn_input = frontier_controls.y
				elif enable_visit_guidance:
					var guidance_controls: Vector2 = update_visit_guidance(delta)
					move_input = guidance_controls.x
					turn_input = guidance_controls.y
				else:
					move_input = 1.0
	else:
		# 手動運転
		move_input = Input.get_axis("move_backward", "move_forward")
		turn_input = Input.get_axis("turn_right", "turn_left")

		# 手動操作でも障害物の手前では前進を停止
		if front_distance <= safe_distance and move_input > 0.0:
			move_input = 0.0

	# The transition to COMPLETE occurs in update_reexplore above. Save an
	# exact final report before any rotation/movement or time increment.
	if auto_mode and hybrid_mode == 3:
		velocity = Vector3.ZERO
		if context_evaluation_active:
			context_close_episode("COMPLETE")
		obs_update("COMPLETE")
		if wd_used:
			wd_save("COMPLETE_AFTER_RECOVERY")
		if memory_active:
			memory_save_completed_run()
		print_grid_report()
		print_navigation_debug()
		return

	# Observe after strategy selection, before physical motion and visit updates.
	if auto_mode and context_evaluation_active:
		context_begin_frame(strategy_avoidance_frame or avoiding or not ground_detected
			or front_distance <= safe_distance or exploration_turn_timer > 0.0 or not is_on_floor())

	# 本体の旋回・移動
	rotate_y(turn_input * turn_speed * delta)
	var forward: Vector3 = -transform.basis.z
	velocity.x = forward.x * move_input * move_speed
	velocity.z = forward.z * move_input * move_speed

	# 重力
	if not is_on_floor():
		velocity.y -= 9.8 * delta
	else:
		velocity.y = 0.0

	# Baseline 10: capture actual displacement, not commanded velocity.
	var success_before: Vector3 = global_position
	var success_planned_edge: Vector4i = FrontierPlanner.NO_EDGE
	if auto_mode and is_success_memory_active() and hybrid_mode == 1 and not avoiding and move_input > 0.0:
		if frontier_planner.path.size() >= 2:
			var planned_from: Vector2i = frontier_planner.world_to_cell(success_before)
			if frontier_planner.path[0] == planned_from:
				success_planned_edge = frontier_planner.make_edge(planned_from, frontier_planner.path[1])
	move_and_slide()
	if auto_mode and is_success_memory_active():
		frontier_planner.record_edge_success(success_before, global_position, success_planned_edge)

	# 指令上は前進しているのに実際に進んでいないか確認する
	if auto_mode and not avoiding and move_input > 0.5:
		var actual_move: Vector3 = get_position_delta()
		actual_move.y = 0.0
		var forward_progress: float = actual_move.dot(-global_transform.basis.z)

		if forward_progress < move_speed * delta * 0.2:
			stuck_timer += delta
		else:
			stuck_timer = 0.0

		if stuck_timer >= stuck_time_limit:
			stuck_timer = 0.0
			avoiding = true
			clear_time = 0.0
			escape_direction *= -1.0
			avoid_direction = escape_direction
			escape_turn_timer = escape_turn_duration
			guidance_turning = false
			guidance_decision_timer = guidance_decision_interval
			if enable_frontier_navigation or enable_hybrid_navigation:
				frontier_planner.pause_navigation_for_avoidance()
			physical_stuck_recoveries += 1
			print("行き詰まり検知 → 強制旋回開始")
	else:
		stuck_timer = 0.0

	# 自動走行中のグリッド記録
	if auto_mode:
		if enable_hybrid_navigation and enable_goal_recovery:
			var movement: Vector3 = get_position_delta()
			movement.y = 0.0
			frontier_planner.update_goal_recovery(delta, hybrid_mode == 1, movement.length())
		if strategy_evaluation_active:
			strategy_record_frame(delta, success_before, strategy_avoidance_frame, strategy_before)
		update_grid_tracking(delta)
		if trial_running:
			trial_after_frame()
		if policy_running:
			policy_after_frame()
		if context_evaluation_active:
			context_after_frame()
		obs_update()
		wd_tick(delta, strategy_avoidance_frame or avoiding)

	# 直近10秒の移動効率
	history_timer += delta
	if history_timer >= sample_interval:
		history_timer -= sample_interval
		update_movement_history()

	# 車輪の見た目を回転
	var forward_distance: float = move_input * move_speed * delta
	var turn_distance: float = turn_input * turn_speed * wheel_distance / 2.0 * delta
	var left_distance_moved: float = forward_distance - turn_distance
	var right_distance_moved: float = forward_distance + turn_distance
	var left_rotation: float = left_distance_moved / wheel_radius
	var right_rotation: float = right_distance_moved / wheel_radius
	left_wheel.rotate_object_local(Vector3.UP, -left_rotation)
	right_wheel.rotate_object_local(Vector3.UP, -right_rotation)


# センサーから障害物までの距離を取得
func get_sensor_distance(sensor: RayCast3D) -> float:

	if sensor.is_colliding():

		var hit_position: Vector3 = sensor.get_collision_point()

		return sensor.global_position.distance_to(hit_position)

	# 何も検知しなかったらセンサーの最大距離を返す
	return sensor.to_global(sensor.target_position).distance_to(
		sensor.global_position
	)

# ShapeCastのスイープ方向に沿った、障害物までの近似距離。
# BoxShapeの厚みと設置位置があるため、RayCastの距離と原点は一致しない。
func get_shape_front_distance(sensor: ShapeCast3D) -> float:
	var cast_length: float = sensor.target_position.length()
	if not sensor.is_colliding():
		return cast_length
	return cast_length * sensor.get_closest_collision_safe_fraction()


# ========================================
# Baseline 04: 近傍の訪問回数を使った進路選択
# 安全回避より優先度は低く、回避中は呼ばれない。
# ========================================
func update_visit_guidance(delta: float) -> Vector2:
	# 戻り値は (前進入力, 旋回入力)
	if guidance_turning:
		var forward_direction: Vector3 = -global_transform.basis.z
		forward_direction.y = 0.0
		forward_direction = forward_direction.normalized()
		var angle_error: float = atan2(
			forward_direction.cross(guidance_target_direction).y,
			forward_direction.dot(guidance_target_direction)
		)
		if absf(angle_error) <= deg_to_rad(5.0):
			guidance_turning = false
			guidance_decision_timer = guidance_decision_interval
			return Vector2.ZERO
		# 旋回の行き過ぎ防止: 最終フレームだけ入力を弱める
		var turn_command: float = clampf(
			angle_error / maxf(turn_speed * delta, 0.0001), -1.0, 1.0
		)
		return Vector2(0.0, turn_command)

	guidance_decision_timer -= delta
	if guidance_decision_timer > 0.0:
		return Vector2(1.0, 0.0)

	var current_direction: Vector3 = -global_transform.basis.z
	current_direction.y = 0.0
	current_direction = current_direction.normalized()
	var best_direction: Vector3 = choose_low_visit_direction(current_direction)
	guidance_decisions += 1
	guidance_decision_timer = guidance_decision_interval

	var heading_error: float = atan2(
		current_direction.cross(best_direction).y,
		current_direction.dot(best_direction)
	)
	if absf(heading_error) > deg_to_rad(guidance_turn_deadzone_degrees):
		guidance_target_direction = best_direction
		guidance_turning = true
		guidance_turns += 1
		print("[訪問履歴誘導] %d回目: %.0f度へ旋回" % [
			guidance_turns, rad_to_deg(heading_error)
		])
		return Vector2.ZERO

	return Vector2(1.0, 0.0)


func choose_low_visit_direction(current_direction: Vector3) -> Vector3:
	# 右60/30度・前方・左30/60度を評価する。
	# あくまで局所ヒューリスティクス。遠方の未探索領域への経路計画はしない。
	var candidate_angles: Array[float] = [
		-deg_to_rad(60.0), -deg_to_rad(30.0), 0.0,
		deg_to_rad(30.0), deg_to_rad(60.0)
	]
	var best_score: float = -INF
	var best_direction: Vector3 = current_direction

	for angle in candidate_angles:
		var direction: Vector3 = current_direction.rotated(Vector3.UP, angle)
		if not is_guidance_direction_safe(direction):
			continue

		var score: float = 0.0
		for distance in [1.0, 2.0, 3.0]:
			var point: Vector3 = global_position + direction * distance
			var cell: Vector2i = Vector2i(
				floori(point.x / grid_size),
				floori(point.z / grid_size)
			)
			var visits: int = int(grid_visit_counts.get(cell, 0))
			score += 1.0 / (1.0 + float(visits))

		# 小さな差では直進を優先し、頻繁な方向転換を抑える。
		score -= 0.25 * absf(angle) / deg_to_rad(60.0)
		if score > best_score:
			best_score = score
			best_direction = direction

	return best_direction


func is_guidance_direction_safe(direction: Vector3) -> bool:
	# 20m四方の床の外側を候補から除く。
	# マージンはロボットの車幅・床端センサー位置に合わせて調整する。
	for i in range(1, 7):
		var distance: float = guidance_scan_distance * float(i) / 6.0
		var point: Vector3 = global_position + direction * distance
		if absf(point.x) >= 10.0 - guidance_floor_margin:
			return false
		if absf(point.z) >= 10.0 - guidance_floor_margin:
			return false

	# 障害物のCollision Layer 2を3本のRayで調べる。
	# 候補選択時だけ使い、実際の前進中は既存のShapeCast/RayCastで守る。
	var right_direction: Vector3 = direction.cross(Vector3.UP).normalized()
	var space_state: PhysicsDirectSpaceState3D = get_world_3d().direct_space_state
	for offset in [-guidance_body_half_width, 0.0, guidance_body_half_width]:
		var start: Vector3 = global_position + Vector3.UP * 0.25
		start += right_direction * offset
		var finish: Vector3 = start + direction * guidance_scan_distance
		var query: PhysicsRayQueryParameters3D = PhysicsRayQueryParameters3D.create(
			start, finish, 2
		)
		if not space_state.intersect_ray(query).is_empty():
			return false

	return true


# 移動履歴を記録・分析する
func update_movement_history() -> void:

	# 現在位置を取得
	var current_pos: Vector3 = global_position

	# 高さ方向は無視する
	current_pos.y = 0.0

	# 履歴に追加
	position_history.append(current_pos)

	# 古いデータを削除
	if position_history.size() > max_samples:
		position_history.pop_front()

	# 10秒分のデータが揃うまで待つ
	if position_history.size() < max_samples:
		return

	# 累積移動距離
	var total_distance: float = 0.0

	for i in range(1, position_history.size()):
		var previous_pos: Vector3 = position_history[i - 1]
		var next_pos: Vector3 = position_history[i]

		total_distance += previous_pos.distance_to(next_pos)

	# 開始地点からの変位
	var displacement: float = position_history[0].distance_to(
		position_history.back()
	)

	# 移動効率
	var efficiency: float = 0.0

	if total_distance > 0.01:
		efficiency = displacement / total_distance

	# 結果表示
	print(
		"移動距離: %.2f m | 変位: %.2f m | 効率: %.2f"
		% [total_distance, displacement, efficiency]
	)

	# 行き詰まりの疑い
	if total_distance > 2.0 and efficiency < efficiency_threshold:
		print("行き詰まりの疑い：移動効率が低下")
# ========================================
# グリッド走行履歴の更新
# ========================================

func update_grid_tracking(delta: float) -> void:

	grid_elapsed += delta
	if hybrid_mode == 2:
		reexplore_total_seconds += delta

	# 現在位置をグリッド座標に変換
	var cell_size: float = maxf(grid_size, 0.1)

	var current_cell: Vector2i = Vector2i(
		floori(global_position.x / cell_size),
		floori(global_position.z / cell_size)
	)

	# 別のマスに移動した場合のみ記録
	if not has_last_grid_cell or current_cell != last_grid_cell:

		has_last_grid_cell = true
		last_grid_cell = current_cell

		# 過去の訪問回数
		var previous_count: int = int(
			grid_visit_counts.get(current_cell, 0)
		)

		# 初めて訪れた場所か
		var is_new: bool = previous_count == 0
		if strategy_evaluation_active and hybrid_mode >= 0 and hybrid_mode < 3:
			# Match the original coverage report's 20 x 20 grid exactly.
			if current_cell.x >= -10 and current_cell.x < 10 and current_cell.y >= -10 and current_cell.y < 10:
				var visit_key: String = "new_cells" if is_new else "revisit_entries"
				strategy_totals[hybrid_mode][visit_key] += 1
				if context_evaluation_active and not context_episode.is_empty():
					context_stats[visit_key] += 1
		if hybrid_mode == 2 and is_new and frontier_planner.is_inside_floor(current_cell):
			reexplore_new_cells += 1

		# 訪問回数を更新
		grid_visit_counts[current_cell] = previous_count + 1
		# ヒートマップの色を更新
		heatmap.call("set_cell_visits", current_cell, previous_count + 1)
		# 訪問イベントを記録
		grid_events.append({
			"time": grid_elapsed,
			"is_new": is_new
		})

	# 30秒より古いイベントを削除
	while not grid_events.is_empty():

		var oldest_time: float = float(
			grid_events[0]["time"]
		)

		if grid_elapsed - oldest_time <= grid_window_seconds:
			break

		grid_events.pop_front()

	# 一定間隔で分析結果を出力
	grid_report_timer += delta

	if grid_report_timer >= grid_report_interval:

		grid_report_timer -= grid_report_interval

		print_grid_report()
		print_navigation_debug()
# ========================================
# グリッド探索状況の分析
# ========================================
func print_grid_report() -> void:

	var new_count: int = 0
	var revisit_count: int = 0

	# 直近30秒の訪問イベントを集計
	for event in grid_events:

		if bool(event["is_new"]):
			new_count += 1
		else:
			revisit_count += 1

	var total_entries: int = new_count + revisit_count

	# 新規探索率と再訪率
	var new_rate: float = 0.0
	var revisit_rate: float = 0.0

	if total_entries > 0:
		new_rate = float(new_count) / float(total_entries)
		revisit_rate = float(revisit_count) / float(total_entries)

	# ヒートマップ内の訪問済みマスを数える
	var visited_cells: int = 0

	for cell_key in grid_visit_counts.keys():

		var cell: Vector2i = cell_key

		# 20×20マップ（-10 ～ 9）
		if (
			cell.x >= -10 and cell.x < 10
			and cell.y >= -10 and cell.y < 10
		):
			visited_cells += 1

	# 床400マスに対する探索率
	var coverage_rate: float = float(visited_cells) / 400.0

	# コンソール表示
	print(
		"時間: %.1f秒 | 訪問済み: %d | 探索率: %.2f | 新規率: %.2f"
		% [
			grid_elapsed,
			visited_cells,
			coverage_rate,
			new_rate
		]
	)

	if enable_hybrid_navigation:
		print("[Baseline06] mode:%s 近傍未訪問:%d 切替:%d LOCAL:%d FRONTIER:%d" % [
			hybrid_mode_name(),
			hybrid_near_unvisited, hybrid_switches,
			hybrid_local_frames, hybrid_frontier_frames
		])
		print(frontier_planner.status_text())
		if enable_goal_recovery:
			print(frontier_planner.recovery_status_text())
	elif enable_frontier_navigation:
		print(frontier_planner.status_text())
	elif enable_visit_guidance:
		print("[Baseline04] 誘導判定:%d 旋回:%d 障害物回避:%d 床端回避:%d" % [
			guidance_decisions, guidance_turns,
			obstacle_avoidances, edge_avoidances
		])

	if is_success_memory_active():
		print(frontier_planner.success_memory_status_text())
		if frontier_planner.is_success_cost_recovery_active():
			print(frontier_planner.success_cost_recovery_status_text())
		if not edge_experience_csv_path.is_empty():
			frontier_planner.save_edge_experience_snapshot(edge_experience_csv_path, grid_elapsed)

	# Baseline 11: observe the latest map only; no navigation changes.
	var diagnosis: Dictionary = {}
	if is_exploration_diagnostics_active():
		var snapshot: Dictionary = frontier_planner.build_exploration_diagnostics()
		diagnosis = snapshot["summary"]
		print(frontier_planner.exploration_diagnostic_status(diagnosis))
		if not exploration_diagnostic_csv_path.is_empty():
			frontier_planner.save_exploration_diagnostic_snapshot(exploration_diagnostic_csv_path, grid_elapsed, snapshot["rows"])

	if is_reexplore_active():
		print(reexplore_status_text())
	if is_exploration_completion_active():
		print(completion_status_text())

	if frontier_planner.is_adaptive_edge_blocking_active():
		print(frontier_planner.adaptive_edge_block_status_text())
	if frontier_planner.is_edge_deferral_active():
		print("[Baseline12.1] 保留方向:%d 発動:%d 解除:%d 保留マス:%d | 保留後到達可能の訪問:%d/%d | 終了時保留:%d" % [
			frontier_planner.deferred_edges.size(), frontier_planner.edge_deferral_events, frontier_planner.edge_deferral_releases,
			int(diagnosis.get("deferred", 0)), int(diagnosis.get("reachable_after_deferral_visited", 0)),
			int(diagnosis.get("reachable_after_deferral_cells", 0)), completion_deferred_cells
		])

	if strategy_evaluation_active:
		strategy_write_report(visited_cells, diagnosis)

	# 同じ時刻のCSVに介入回数を反映させるため、先に停滞判定
	check_exploration_stagnation(new_rate, new_count)

	# CSVに保存
	if csv_file != null:

		csv_file.store_csv_line(PackedStringArray([
			"%.1f" % grid_elapsed,
			str(visited_cells),
			"%.4f" % coverage_rate,
			str(new_count),
			str(revisit_count),
			"%.4f" % new_rate,
			"%.4f" % revisit_rate,
			str(exploration_recovery_count),
			str(guidance_decisions),
			str(guidance_turns),
			str(obstacle_avoidances),
			str(edge_avoidances),
			str(physical_stuck_recoveries),
			str(frontier_planner.known_free_count if (enable_frontier_navigation or enable_hybrid_navigation) else 0),
			str(frontier_planner.known_occupied_count if (enable_frontier_navigation or enable_hybrid_navigation) else 0),
			str(frontier_planner.frontier_count if (enable_frontier_navigation or enable_hybrid_navigation) else 0),
			str(frontier_planner.goals_selected if (enable_frontier_navigation or enable_hybrid_navigation) else 0),
			str(frontier_planner.replans if (enable_frontier_navigation or enable_hybrid_navigation) else 0),
			str(frontier_planner.fallback_frames if (enable_frontier_navigation or enable_hybrid_navigation) else 0),
			str(hybrid_mode if enable_hybrid_navigation else -1),
			str(hybrid_near_unvisited if enable_hybrid_navigation else 0),
			str(hybrid_switches),
			str(hybrid_local_frames),
			str(hybrid_frontier_frames),
			str(frontier_planner.goal_recoveries),
			str(frontier_planner.goal_excluded_until.size()),
			str(frontier_planner.goal_failure_counts.size()),
			str(frontier_planner.repeated_goal_failures),
			str(frontier_planner.edge_failures),
			str(frontier_planner.edge_failure_counts.size()),
			str(frontier_planner.repeated_edge_failures),
			str(frontier_planner.edge_reroutes),
			str(frontier_planner.edge_fallback_exclusions),
			str(frontier_planner.edge_retry_limit_hits),
			str(frontier_planner.goal_reroute_attempts),
			str(frontier_planner.edge_blocked_until.size()),
			str(frontier_planner.edge_block_events),
			str(frontier_planner.edge_block_expirations),
			str(frontier_planner.edge_successes),
			str(frontier_planner.edge_success_counts.size()),
			str(frontier_planner.edge_planned_successes),
			str(frontier_planner.edge_successes_after_failure),
			str(frontier_planner.edge_success_after_failure_counts.size()),
			str(frontier_planner.edge_noncardinal_skips),
			str(frontier_planner.edge_planned_successes_after_failure),
			str(frontier_planner.edge_cost_recovery_events),
			str(frontier_planner.edge_cost_recovered_edges.size()),
			str(frontier_planner.get_discounted_edge_count()),
			str(diagnosis.get("state", "")),
			str(diagnosis.get("visited", "")),
			str(diagnosis.get("unknown", "")),
			str(diagnosis.get("occupied", "")),
			str(diagnosis.get("unsafe_floor", "")),
			str(diagnosis.get("unsafe_clearance", "")),
			str(diagnosis.get("disconnected", "")),
			str(diagnosis.get("edge_blocked", "")),
			str(diagnosis.get("goal_excluded", "")),
			str(diagnosis.get("reachable_unvisited", "")),
			str(diagnosis.get("current_unvisited", "")),
			str(diagnosis.get("frontier_available", "")),
			str(diagnosis.get("frontier_without_temporary", "")),
			str(diagnosis.get("reachable_map_cells", "")),
			str(diagnosis.get("reachable_map_visited", "")),
			str(reexplore_no_goal_elapsed),
			str(reexplore_entries),
			str(reexplore_returns),
			str(reexplore_evaluations),
			str(reexplore_windows_completed),
			str(reexplore_frames),
			"%.3f" % reexplore_total_seconds,
			"%.3f" % (grid_elapsed - reexplore_started_at if hybrid_mode == 2 else 0.0),
			str(reexplore_new_cells),
			str(reexplore_new_cells - reexplore_window_start_new if hybrid_mode == 2 else 0),
			str(reexplore_last_window_new),
			reexplore_last_state,
			str(int(hybrid_mode == 3)),
			str(completion_low_windows),
			str(int(completion_window_eligible)),
			completion_last_gate,
			str(completion_events),
			"%.3f" % completion_time,
			completion_reason,
			str(frontier_planner.adaptive_edge_block_events),
			str(frontier_planner.adaptive_edge_extended_blocks),
			str(frontier_planner.adaptive_edge_success_resets),
			"%.3f" % frontier_planner.adaptive_edge_last_duration,
			"%.3f" % frontier_planner.adaptive_edge_peak_duration,
			str(frontier_planner.deferred_edges.size()),
			str(frontier_planner.edge_deferral_events),
			str(frontier_planner.edge_deferral_releases),
			str(diagnosis.get("deferred", "")),
			str(diagnosis.get("reachable_after_deferral_cells", "")),
			str(diagnosis.get("reachable_after_deferral_visited", "")),
			str(diagnosis.get("frontier_after_deferral", "")),
			str(completion_deferred_cells),
			str(int(hybrid_mode == 3 and completion_reason == "LOW_PROGRESS_WITH_DEFERRED"))
		]))

		csv_file.flush()


# 直近30秒の探索停滞が2回連続で観測されたら方向を変える
func check_exploration_stagnation(new_rate: float, new_cells: int) -> void:
	if not enable_exploration_recovery or not auto_mode or hybrid_mode == 3:
		return

	# 記録開始直後は30秒分の履歴がないため判定しない
	if grid_elapsed < grid_window_seconds:
		return

	var low_progress: bool = (
		new_rate < exploration_rate_threshold
		and new_cells <= exploration_new_cells_limit
	)
	# 停滞判定のデバッグログ
	print(
		"[探索判定] 時間: %.1f秒 | 新規率: %.2f | 新規マス: %d | 停滞: %s"
		% [grid_elapsed, new_rate, new_cells, str(low_progress)]
	)
	if low_progress:
		low_exploration_reports += 1
	else:
		low_exploration_reports = 0

	# 物理的な脱出・通常回避と競合しない
	if avoiding or escape_turn_timer > 0.0 or exploration_turn_timer > 0.0:
		return
	if exploration_cooldown_timer > 0.0:
		return
	if low_exploration_reports < exploration_confirm_reports:
		return

	# 介入は一度に1回。前回とは逆方向へ旋回して偏りを抑える
	low_exploration_reports = 0
	exploration_turn_direction *= -1.0
	exploration_turn_timer = exploration_turn_duration
	exploration_cooldown_timer = exploration_cooldown
	exploration_recovery_count += 1
	avoiding = false
	clear_time = 0.0
	stuck_timer = 0.0

	print(
		"探索停滞 → 方向変更 (%d回目, 新規率: %.2f, 新規マス: %d)"
		% [exploration_recovery_count, new_rate, new_cells]
	)


func _ready() -> void:

	# 実行日時をファイル名にする
	var timestamp: String = Time.get_datetime_string_from_system()
	timestamp = timestamp.replace(":", "-")

	var mode_label: String = "baseline01"
	if enable_hybrid_navigation:
		mode_label = "baseline06_hybrid_shape_delay25" if use_shape_cast else "baseline06_hybrid_ray_delay25"
		if enable_goal_recovery:
			mode_label = "baseline07_hybrid_shape_delay25_recovery" if use_shape_cast else "baseline07_hybrid_ray_delay25_recovery"
			if frontier_planner.enable_failure_memory:
				mode_label = "baseline08_hybrid_shape_delay25_memory" if use_shape_cast else "baseline08_hybrid_ray_delay25_memory"
			if frontier_planner.enable_edge_memory:
				mode_label = "baseline09_hybrid_shape_delay25_edge_memory" if use_shape_cast else "baseline09_hybrid_ray_delay25_edge_memory"
				if frontier_planner.edge_max_reroutes_per_goal >= 0:
					mode_label = "baseline09_1_hybrid_shape_delay25_edge_memory" if use_shape_cast else "baseline09_1_hybrid_ray_delay25_edge_memory"
				if frontier_planner.enable_edge_blocking:
					mode_label = "baseline09_2_hybrid_shape_delay25_edge_blocking" if use_shape_cast else "baseline09_2_hybrid_ray_delay25_edge_blocking"
	elif enable_frontier_navigation:
		mode_label = "baseline05_frontier_shape" if use_shape_cast else "baseline05_frontier_ray"
	elif enable_visit_guidance:
		mode_label = "baseline04_visit_shape" if use_shape_cast else "baseline04_visit_ray"
	elif enable_exploration_recovery:
		mode_label = "baseline02_shape" if use_shape_cast else "baseline02"
	elif use_shape_cast:
		mode_label = "baseline03_shape"
	if is_success_memory_active():
		mode_label = "baseline10_hybrid_shape_delay25_success_memory" if use_shape_cast else "baseline10_hybrid_ray_delay25_success_memory"
	if frontier_planner.is_success_cost_recovery_active():
		mode_label = "baseline10_1_hybrid_shape_delay25_success_recovery" if use_shape_cast else "baseline10_1_hybrid_ray_delay25_success_recovery"
	if is_exploration_diagnostics_active():
		mode_label = "baseline11_hybrid_shape_delay25_exploration_diagnostics" if use_shape_cast else "baseline11_hybrid_ray_delay25_exploration_diagnostics"
	if is_reexplore_active():
		mode_label = "baseline11_1_hybrid_shape_delay25_reexplore" if use_shape_cast else "baseline11_1_hybrid_ray_delay25_reexplore"
	if is_exploration_completion_active():
		mode_label = "baseline11_2_hybrid_shape_delay25_completion" if use_shape_cast else "baseline11_2_hybrid_ray_delay25_completion"
	if frontier_planner.is_adaptive_edge_blocking_active():
		mode_label = "baseline12_hybrid_shape_adaptive_blocking" if use_shape_cast else "baseline12_hybrid_ray_adaptive_blocking"
	if frontier_planner.is_edge_deferral_active():
		mode_label = "baseline12_1_hybrid_shape_deferred" if use_shape_cast else "baseline12_1_hybrid_ray_deferred"
	strategy_evaluation_active = (enable_strategy_evaluation and is_exploration_completion_active()
		and frontier_planner.is_edge_deferral_active())
	if strategy_evaluation_active:
		mode_label = "baseline12_2_hybrid_shape_strategy_evaluation" if use_shape_cast else "baseline12_2_hybrid_ray_strategy_evaluation"
	context_evaluation_active = enable_context_evaluation and strategy_evaluation_active
	if context_evaluation_active:
		mode_label = "baseline12_3_hybrid_shape_context_evaluation" if use_shape_cast else "baseline12_3_hybrid_ray_context_evaluation"
	shadow_selection_active = enable_shadow_strategy_selection and context_evaluation_active
	if shadow_selection_active:
		mode_label = "baseline12_4_hybrid_shape_shadow_selection" if use_shape_cast else "baseline12_4_hybrid_ray_shadow_selection"
	memory_active = enable_persistent_strategy_memory and shadow_selection_active
	if memory_active:
		mode_label = "baseline12_5_hybrid_shape_persistent_memory" if use_shape_cast else "baseline12_5_hybrid_ray_persistent_memory"
	trials_enabled = enable_active_strategy_trials and memory_active
	if trials_enabled:
		mode_label = "baseline12_6_hybrid_shape_active_trials" if use_shape_cast else "baseline12_6_hybrid_ray_active_trials"
	policy_experiment_active = enable_policy_experiment and memory_active
	if policy_experiment_active:
		mode_label = "baseline12_7_hybrid_shape_policy" if use_shape_cast else "baseline12_7_hybrid_ray_policy"
		mode_label += "_learned" if enable_learned_strategy_selection else "_control"
		mode_label += "_frozen" if policy_freeze_memory else "_online"
		mode_label += "_trials" if trials_enabled else "_no_trials"
		if enable_policy_observation:
			mode_label = mode_label.replace("baseline12_7", "baseline12_8")
			if enable_decision_memory:
				mode_label = mode_label.replace("baseline12_8", "baseline12_9")
	var experiment_name: String = get_experiment_name()
	if enable_avoidance_watchdog:
		mode_label = mode_label.replace("baseline12_9", "baseline12_10")
	mode_label = mode_label.replace("baseline12_10", "baseline12_11").replace("baseline12_9", "baseline12_11")
	mode_label = mode_label.replace("baseline12_11", "baseline12_12")
	if enable_active_decision_learning:
		mode_label += "_active_decision"
	if enable_experience_quality:
		mode_label += "_quality"
	wd_path = "user://watchdog_%s_%s_%s.json" % [experiment_name, mode_label, timestamp]
	wd_reset_window()
	if policy_experiment_active:
		policy_initialize(experiment_name, mode_label, timestamp)
		if enable_policy_observation:
			obs_initialize(experiment_name, mode_label, timestamp)
	if trials_enabled:
		trial_initialize(experiment_name, mode_label, timestamp)
		if not trials_enabled and not policy_experiment_active:
			mode_label = "baseline12_5_hybrid_shape_persistent_memory" if use_shape_cast else "baseline12_5_hybrid_ray_persistent_memory"
	if strategy_evaluation_active:
		strategy_csv_path = "user://strategy_evaluation_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
		strategy_initialize()
	if context_evaluation_active:
		context_initialize(experiment_name, mode_label, timestamp)
	if memory_active:
		memory_initialize(experiment_name, mode_label, timestamp)
		if dec9_active():
			dec9_initialize(experiment_name, mode_label, timestamp)
	if shadow_selection_active:
		shadow_initialize(experiment_name, mode_label, timestamp)
	if is_success_memory_active():
		edge_experience_csv_path = "user://edge_experience_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]

	if is_exploration_diagnostics_active():
		exploration_diagnostic_csv_path = "user://exploration_cells_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]

	var csv_path: String = (
		"user://exploration_%s_%s_%s.csv"
		% [experiment_name, mode_label, timestamp]
	)
	# CSVファイルを作成
	csv_file = FileAccess.open(csv_path, FileAccess.WRITE)

	if csv_file == null:
		push_error("CSVファイルを作成できませんでした")
		return

	# ヘッダーを書き込む
	csv_file.store_csv_line(PackedStringArray([
		"elapsed_s",
		"visited_cells",
		"coverage_rate",
		"new_30s",
		"revisits_30s",
		"new_rate_30s",
		"revisit_rate_30s",
		"exploration_recoveries",
		"guidance_decisions",
		"guidance_turns",
		"obstacle_avoidances",
		"edge_avoidances",
		"physical_stuck_recoveries",
		"frontier_known_free",
		"frontier_known_occupied",
		"frontier_candidates",
		"frontier_goals_selected",
		"frontier_replans",
		"frontier_fallback_frames",
		"hybrid_mode",
		"hybrid_near_unvisited",
		"hybrid_switches",
		"hybrid_local_frames",
		"hybrid_frontier_frames",
		"frontier_goal_recoveries",
		"frontier_excluded_goals",
		"frontier_failed_goal_unique_count",
		"frontier_repeated_goal_failures",
		"frontier_edge_failures",
		"frontier_failed_edge_unique_count",
		"frontier_repeated_edge_failures",
		"frontier_edge_reroutes",
		"frontier_edge_fallback_exclusions",
		"frontier_edge_retry_limit_hits",
		"frontier_current_goal_reroutes",
		"frontier_blocked_edges",
		"frontier_edge_block_events",
		"frontier_edge_block_expirations",
		"frontier_edge_successes",
		"frontier_successful_edge_unique_count",
		"frontier_planned_edge_successes",
		"frontier_edge_successes_after_failure",
		"frontier_recovered_edge_unique_count",
		"frontier_edge_noncardinal_skips",
		"frontier_planned_edge_successes_after_failure",
		"frontier_edge_cost_recovery_events",
		"frontier_cost_recovered_edge_unique_count",
		"frontier_discounted_edge_count",
		"diagnostic_state",
		"diagnostic_visited",
		"diagnostic_unknown",
		"diagnostic_occupied",
		"diagnostic_unsafe_floor",
		"diagnostic_unsafe_clearance",
		"diagnostic_disconnected",
		"diagnostic_edge_blocked",
		"diagnostic_goal_excluded",
		"diagnostic_reachable_unvisited",
		"diagnostic_current_unvisited",
		"diagnostic_frontier_available",
		"diagnostic_frontier_without_temporary",
		"diagnostic_reachable_map_cells",
		"diagnostic_reachable_map_visited",
		"reexplore_no_goal_seconds",
		"reexplore_entries",
		"reexplore_frontier_returns",
		"reexplore_evaluations",
		"reexplore_windows_completed",
		"reexplore_frames",
		"reexplore_total_seconds",
		"reexplore_episode_seconds",
		"reexplore_new_cells",
		"reexplore_window_new_cells",
		"reexplore_last_completed_window_new_cells",
		"reexplore_last_evaluation_state",
		"exploration_complete",
		"completion_low_windows",
		"completion_window_eligible",
		"completion_last_gate",
		"completion_events",
		"completion_time_s",
		"completion_reason",
		"adaptive_edge_block_events",
		"adaptive_edge_extended_blocks",
		"adaptive_edge_success_resets",
		"adaptive_edge_last_duration_s",
		"adaptive_edge_peak_duration_s",
		"deferred_edge_count",
		"edge_deferral_events",
		"edge_deferral_releases",
		"diagnostic_deferred",
		"diagnostic_reachable_after_deferral_cells",
		"diagnostic_reachable_after_deferral_visited",
		"diagnostic_frontier_after_deferral",
		"completion_deferred_cells",
		"completion_with_deferred"
	]))

	csv_file.flush()

	print("CSV保存先: ", ProjectSettings.globalize_path(csv_path))
	if is_success_memory_active():
		if frontier_planner.is_success_cost_recovery_active():
			print("[Baseline10.1] 成功経験による評価回復 ON | 成功1回の補正:%.1f" % frontier_planner.edge_success_recovery_credit)
		else:
			print("[Baseline10] 成功経験記録 ON（経路選択には未反映）")
		print("経路経験CSV保存先: ", ProjectSettings.globalize_path(edge_experience_csv_path))

	if is_exploration_diagnostics_active():
		print("[Baseline11] 探索状態診断 ON（再探索判定に使用）" if is_reexplore_active() else "[Baseline11] 探索状態診断 ON（行動制御には未反映）")
		print("探索マス診断CSV保存先: ", ProjectSettings.globalize_path(exploration_diagnostic_csv_path))

	if is_reexplore_active():
		print("[Baseline11.1] 再探索 ON | 目標なし:%.1f秒 | 再評価:%.1f秒 | 観測区間:%.1f秒" % [
			reexplore_no_goal_seconds, reexplore_evaluation_seconds, reexplore_window_seconds
		])
	if is_exploration_completion_active():
		print("[Baseline11.2] 自律終了 ON | 区間新規上限:%d | 連続区間:%d | 観測:%.1f秒" % [
			completion_max_new_cells, completion_required_low_windows, reexplore_window_seconds
		])
	elif is_reexplore_active():
		print("[Baseline11.1] 自動停止なし")
	if frontier_planner.is_adaptive_edge_blocking_active():
		print("[Baseline12] 適応禁止 ON | 基準:%.1f秒 | 上限:%.1f秒 | 計画一致成功で連続失敗をリセット" % [
			frontier_planner.edge_block_seconds, maxf(frontier_planner.edge_block_seconds, frontier_planner.adaptive_edge_block_max_seconds)
		])

	if frontier_planner.is_edge_deferral_active():
		print("[Baseline12.1] 方向保留 ON | 連続失敗:%d | 実通過成功なし | 保留終了の最低地図訪問率:%.1f%%" % [
			frontier_planner.edge_deferral_failure_limit, deferred_completion_min_coverage * 100.0
		])


func is_exploration_diagnostics_active() -> bool:
	return (is_success_memory_active() and frontier_planner.is_success_cost_recovery_active()
		and frontier_planner.enable_exploration_diagnostics)


func is_success_memory_active() -> bool:
	# Baseline 10 is specifically the observation extension of 09.2.
	return (enable_hybrid_navigation and enable_goal_recovery
		and frontier_planner.enable_failure_memory and frontier_planner.enable_edge_memory
		and frontier_planner.enable_edge_blocking and frontier_planner.enable_success_memory)

# 現在実行している実験シーンの名前を取得
func get_experiment_name() -> String:
	var scene_root: Node = get_tree().current_scene

	if scene_root == null:
		return "unknown"

	var scene_path: String = scene_root.scene_file_path

	if scene_path.is_empty():
		return "unknown"

	return scene_path.get_file().get_basename()

func print_navigation_debug() -> void:
	if frontier_planner == null:
		return
	var current_cell: Vector2i = frontier_planner.world_to_cell(global_position)
	var goal: Vector2i = frontier_planner.goal_cell
	var goal_distance: float = -1.0
	if goal != FrontierPlanner.NO_GOAL:
		goal_distance = global_position.distance_to(frontier_planner.cell_to_world(goal))
	front_shape_sensor.force_shapecast_update()
	var shape_distance: float = get_shape_front_distance(front_shape_sensor)
	print(
		"[移動診断] 現在マス:", current_cell,
		" | 目標マス:", goal,
		" | 同一マス:", current_cell == goal,
		" | 目標距離:", snappedf(goal_distance, 0.01), "m",
		" | 経路長:", frontier_planner.path.size(),
		" | Shape検知:", front_shape_sensor.is_colliding(),
		" | Shape制御距離:", snappedf(shape_distance, 0.01), "m",
		" | 安全距離:", safe_distance,
		" | 回避中:", avoiding,
		" | 向き:", snappedf(rotation_degrees.y, 0.1)
	)
	if frontier_planner.path.size() >= 2:
		var next_cell: Vector2i = frontier_planner.path[1]
		print("[経路診断] 次のマス:", next_cell,
			" | 最終目標:", goal,
			" | 次と目標が同じ:", next_cell == goal)
	else:
		print("[経路診断] 経路長:", frontier_planner.path.size())


# ===== Baseline 12.2: strategy telemetry (never feeds back into control) =====
func strategy_initialize() -> void:
	for mode_id in range(3):
		var stats: Dictionary = {}
		for key in STRATEGY_KEYS:
			stats[key] = 0.0 if key == "time_s" or key == "distance_m" or key == "avoidance_s" else 0
		strategy_totals.append(stats)
		strategy_previous.append(stats.duplicate(true))
	strategy_csv = FileAccess.open(strategy_csv_path, FileAccess.WRITE)
	if strategy_csv == null:
		push_warning("[Baseline12.2] 戦略評価CSVを作成できません")
	else:
		var header: PackedStringArray = PackedStringArray([
			"elapsed_s", "scope", "start_s", "mode", "start_visited", "end_visited",
			"end_coverage_rate", "end_diagnostic_state", "end_reachable_map_cells",
			"end_reachable_map_visited", "end_near_unvisited"
		])
		header.append_array(PackedStringArray(STRATEGY_KEYS))
		header.append_array(PackedStringArray([
			"new_cells_per_s", "new_cells_per_m", "new_visit_fraction", "avoidance_fraction",
			"goal_stalls_per_min", "astar_replans_per_min"
		]))
		strategy_csv.store_csv_line(header)
		strategy_csv.flush()
		print("戦略評価CSV保存先: ", ProjectSettings.globalize_path(strategy_csv_path))
	print("[Baseline12.2] 戦略評価 ON（記録のみ、行動選択には未反映）")


func strategy_event_counters() -> PackedInt64Array:
	return PackedInt64Array([
		obstacle_avoidances, edge_avoidances, physical_stuck_recoveries,
		frontier_planner.goal_recoveries, frontier_planner.replans, frontier_planner.fallback_frames
	])


func strategy_record_frame(delta: float, before: Vector3, safety_frame: bool, counters_before: PackedInt64Array) -> void:
	# Attribute the executed physics frame to its final strategy, including
	# safety avoidance. Planning counters always belong to FRONTIER, even
	# when a planning attempt triggers REEXPLORE in the same frame.
	if hybrid_mode < 0 or hybrid_mode >= 3:
		return
	var stats: Dictionary = strategy_totals[hybrid_mode]
	var displacement: Vector3 = global_position - before
	displacement.y = 0.0
	stats["time_s"] += delta
	stats["distance_m"] += displacement.length()
	if safety_frame:
		stats["avoidance_s"] += delta
	var after: PackedInt64Array = strategy_event_counters()
	stats["obstacle_avoidances"] += after[0] - counters_before[0]
	stats["floor_avoidances"] += after[1] - counters_before[1]
	stats["physical_stuck_recoveries"] += after[2] - counters_before[2]
	strategy_totals[1]["goal_stalls"] += after[3] - counters_before[3]
	strategy_totals[1]["astar_replans"] += after[4] - counters_before[4]
	strategy_totals[1]["fallback_frames"] += after[5] - counters_before[5]
	if context_evaluation_active and not context_episode.is_empty():
		context_stats["time_s"] += delta
		context_stats["distance_m"] += displacement.length()
		if safety_frame:
			context_stats["avoidance_s"] += delta
		context_stats["obstacle_avoidances"] += after[0] - counters_before[0]
		context_stats["floor_avoidances"] += after[1] - counters_before[1]
		context_stats["physical_stuck_recoveries"] += after[2] - counters_before[2]
		# Context attributes ALL work on a frame to the executed strategy.
		# 12.2 instead attributes planning counters to FRONTIER on switch frames.
		context_stats["goal_stalls"] += after[3] - counters_before[3]
		context_stats["astar_replans"] += after[4] - counters_before[4]
		context_stats["fallback_frames"] += after[5] - counters_before[5]
		for event_index in range(after[3] - counters_before[3]):
			context_recent_stalls.append(grid_elapsed + delta)
		while not context_recent_stalls.is_empty() and grid_elapsed + delta - context_recent_stalls[0] > 30.0:
			context_recent_stalls.pop_front()


func strategy_ratio(numerator: float, denominator: float) -> String:
	# Empty means undefined, not zero performance.
	return "%.6f" % (numerator / denominator) if denominator > 0.000001 else ""


func strategy_write_report(visited: int, diagnosis: Dictionary) -> void:
	# At each existing report (and exact completion), emit three cumulative
	# rows and three interval rows. COMPLETE adds no executed frame.
	for mode_id in range(3):
		var total: Dictionary = strategy_totals[mode_id]
		var interval: Dictionary = {}
		for key in STRATEGY_KEYS:
			interval[key] = total[key] - strategy_previous[mode_id][key]
		strategy_write_row(mode_id, "cumulative", total, 0.0, 0, visited, diagnosis)
		strategy_write_row(mode_id, "interval", interval, strategy_previous_time, strategy_previous_visited, visited, diagnosis)
		if float(total["time_s"]) > 0.0:
			print("[Baseline12.2] %s | 時間:%.1fs 距離:%.1fm 新規:%d 再訪:%d 新規/s:%s 新規/m:%s | 区間新規:%d 区間時間:%.1fs" % [
				STRATEGY_NAMES[mode_id], total["time_s"], total["distance_m"], total["new_cells"], total["revisit_entries"],
				strategy_ratio(float(total["new_cells"]), float(total["time_s"])),
				strategy_ratio(float(total["new_cells"]), float(total["distance_m"])),
				interval["new_cells"], interval["time_s"]
			])
		strategy_previous[mode_id] = total.duplicate(true)
	strategy_previous_time = grid_elapsed
	strategy_previous_visited = visited
	if strategy_csv != null:
		strategy_csv.flush()


func strategy_write_row(mode_id: int, scope: String, stats: Dictionary, start_s: float, start_visited: int, visited: int, diagnosis: Dictionary) -> void:
	if strategy_csv == null:
		return
	var seconds: float = float(stats["time_s"])
	var distance: float = float(stats["distance_m"])
	var new_cells: float = float(stats["new_cells"])
	var entries: float = new_cells + float(stats["revisit_entries"])
	var row: PackedStringArray = PackedStringArray([
		"%.6f" % grid_elapsed, scope, "%.6f" % start_s, STRATEGY_NAMES[mode_id],
		str(start_visited), str(visited), "%.6f" % (float(visited) / 400.0),
		str(diagnosis.get("state", "")), str(diagnosis.get("reachable_map_cells", "")),
		str(diagnosis.get("reachable_map_visited", "")), str(hybrid_near_unvisited)
	])
	for key in STRATEGY_KEYS:
		if key == "time_s" or key == "distance_m" or key == "avoidance_s":
			row.append("%.6f" % float(stats[key]))
		else:
			row.append(str(int(stats[key])))
	row.append_array(PackedStringArray([
		strategy_ratio(new_cells, seconds), strategy_ratio(new_cells, distance),
		strategy_ratio(new_cells, entries), strategy_ratio(float(stats["avoidance_s"]), seconds),
		strategy_ratio(60.0 * float(stats["goal_stalls"]), seconds),
		strategy_ratio(60.0 * float(stats["astar_replans"]), seconds)
	]))
	strategy_csv.store_csv_line(row)


# ===== Baseline 12.3: state at interval START, outcomes at interval END =====
func context_initialize(experiment_name: String, mode_label: String, timestamp: String) -> void:
	var episode_path: String = "user://context_evaluation_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	context_summary_path = "user://context_summary_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	context_episode_csv = FileAccess.open(episode_path, FileAccess.WRITE)
	if context_episode_csv == null:
		push_warning("[Baseline12.3] 状況評価CSVを作成できません")
	else:
		var header: PackedStringArray = PackedStringArray([
			"episode_id", "start_s", "end_s", "end_reason", "stage", "near_bin", "mode", "valid_sample"
		])
		header.append_array(PackedStringArray(CONTEXT_START_KEYS))
		header.append_array(PackedStringArray(["end_visited", "end_coverage_rate"]))
		header.append_array(PackedStringArray(STRATEGY_KEYS))
		header.append_array(PackedStringArray(["new_cells_per_s", "new_cells_per_m", "new_visit_fraction", "avoidance_fraction"]))
		context_episode_csv.store_csv_line(header)
		context_episode_csv.flush()
		print("状況評価CSV保存先: ", ProjectSettings.globalize_path(episode_path))
	context_write_summary()
	print("状況別集計CSV保存先: ", ProjectSettings.globalize_path(context_summary_path))
	print("[Baseline12.3] 状況評価 ON | 区間:%.1fs | 統計最低時間:%.1fs | 記録のみ" % [context_window_seconds, context_min_sample_seconds])


func context_stage(visited: int) -> String:
	if visited < 200:
		return CONTEXT_STAGES[0]
	if visited < 280:
		return CONTEXT_STAGES[1]
	if visited < 320:
		return CONTEXT_STAGES[2]
	return CONTEXT_STAGES[3]


func context_near_bin(near_count: int) -> String:
	if near_count <= 1:
		return CONTEXT_NEAR[0]
	if near_count == 2:
		return CONTEXT_NEAR[1]
	return CONTEXT_NEAR[2]


func context_visited_count() -> int:
	var visited: int = 0
	for cell_key in grid_visit_counts.keys():
		var cell: Vector2i = cell_key
		if cell.x >= -10 and cell.x < 10 and cell.y >= -10 and cell.y < 10:
			visited += 1
	return visited


func context_begin_frame(safety_frame: bool = false) -> void:
	if not context_episode.is_empty():
		if int(context_episode["mode_id"]) == hybrid_mode:
			return
		context_close_episode("MODE_CHANGE")
	if hybrid_mode < 0 or hybrid_mode >= 3:
		return
	var visited: int = context_visited_count()
	# These are read-only queries, performed only at an episode boundary.
	var near_count: int = count_safe_nearby_unvisited_cells()
	var snapshot: Dictionary = frontier_planner.build_exploration_diagnostics()
	var diagnosis: Dictionary = snapshot["summary"]
	var recent_new: int = 0
	var recent_revisits: int = 0
	for event in grid_events:
		if grid_elapsed - float(event["time"]) <= 30.0:
			if bool(event["is_new"]):
				recent_new += 1
			else:
				recent_revisits += 1
	while not context_recent_stalls.is_empty() and grid_elapsed - context_recent_stalls[0] > 30.0:
		context_recent_stalls.pop_front()
	context_episode = {
		"start_s": grid_elapsed, "mode_id": hybrid_mode,
		"stage": context_stage(visited), "near_bin": context_near_bin(near_count),
		"start_visited": visited, "start_coverage_rate": float(visited) / 400.0,
		"start_near_unvisited": near_count, "start_diagnostic_state": diagnosis["state"],
		"start_unknown": diagnosis["unknown"], "start_reachable_unvisited": diagnosis["reachable_unvisited"],
		"start_frontier_available": diagnosis["frontier_available"],
		"start_reachable_map_cells": diagnosis["reachable_map_cells"],
		"start_reachable_map_visited": diagnosis["reachable_map_visited"],
		"start_disconnected": diagnosis["disconnected"],
		"start_blocked_edges": frontier_planner.edge_blocked_until.size(),
		"start_excluded_goals": frontier_planner.goal_excluded_until.size(),
		"start_deferred_edges": frontier_planner.deferred_edges.size(), "start_deferred_cells": diagnosis["deferred"],
		"start_recent_new_30s": recent_new, "start_recent_revisits_30s": recent_revisits,
		"start_recent_goal_stalls_30s": context_recent_stalls.size(),
		"start_x": global_position.x, "start_z": global_position.z, "start_avoiding": int(avoiding)
	}
	context_stats = {}
	for key in STRATEGY_KEYS:
		context_stats[key] = 0.0 if key == "time_s" or key == "distance_m" or key == "avoidance_s" else 0
	if shadow_selection_active and not trial_running and not policy_running:
		shadow_record_decision(context_episode, safety_frame)


func context_after_frame() -> void:
	if trial_running or policy_running:
		return # A trial/hold owns exactly one context episode.
	if not context_episode.is_empty() and float(context_stats["time_s"]) + 0.000001 >= maxf(context_window_seconds, 5.0):
		context_close_episode("WINDOW")


func context_close_episode(reason: String) -> void:
	if context_episode.is_empty():
		return
	var seconds: float = float(context_stats["time_s"])
	if seconds <= 0.0:
		context_episode.clear()
		return
	var mode_id: int = int(context_episode["mode_id"])
	var stage: String = str(context_episode["stage"])
	var near_bin: String = str(context_episode["near_bin"])
	var bucket_key: String = "%s|%s|%s" % [stage, near_bin, STRATEGY_NAMES[mode_id]]
	var distance: float = float(context_stats["distance_m"])
	var new_cells: float = float(context_stats["new_cells"])
	var entries: float = new_cells + float(context_stats["revisit_entries"])
	var valid_sample: bool = seconds + 0.000001 >= context_min_sample_seconds
	var visited: int = context_visited_count()
	context_episode_count += 1
	if context_episode_csv != null:
		var row: PackedStringArray = PackedStringArray([
			str(context_episode_count), "%.6f" % float(context_episode["start_s"]), "%.6f" % grid_elapsed,
			reason, stage, near_bin, STRATEGY_NAMES[mode_id], str(int(valid_sample))
		])
		for key in CONTEXT_START_KEYS:
			row.append(str(context_episode[key]))
		row.append(str(visited))
		row.append("%.6f" % (float(visited) / 400.0))
		for key in STRATEGY_KEYS:
			row.append("%.6f" % float(context_stats[key]) if key == "time_s" or key == "distance_m" or key == "avoidance_s" else str(int(context_stats[key])))
		row.append_array(PackedStringArray([
			strategy_ratio(new_cells, seconds), strategy_ratio(new_cells, distance),
			strategy_ratio(new_cells, entries), strategy_ratio(float(context_stats["avoidance_s"]), seconds)
		]))
		context_episode_csv.store_csv_line(row)
		context_episode_csv.flush()
	if not context_buckets.has(bucket_key):
		var initial: Dictionary = {"samples": 0, "valid_samples": 0, "mean": 0.0, "m2": 0.0}
		for key in STRATEGY_KEYS:
			initial[key] = 0.0 if key == "time_s" or key == "distance_m" or key == "avoidance_s" else 0
		context_buckets[bucket_key] = initial
	var bucket: Dictionary = context_buckets[bucket_key]
	bucket["samples"] += 1
	for key in STRATEGY_KEYS:
		bucket[key] += context_stats[key]
	# Welford: unweighted mean and sample variance of rates, only >= min duration.
	if valid_sample:
		bucket["valid_samples"] += 1
		var rate: float = new_cells / seconds
		var difference: float = rate - float(bucket["mean"])
		bucket["mean"] += difference / float(bucket["valid_samples"])
		bucket["m2"] += difference * (rate - float(bucket["mean"]))
	print("[Baseline12.3] 区間 #%d | %s %s %s | %.1fs 新規:%d 新規/s:%.3f | %s | 統計対象:%s" % [
		context_episode_count, stage, near_bin, STRATEGY_NAMES[mode_id], seconds, int(new_cells), new_cells / seconds, reason, str(valid_sample)
	])
	context_episode.clear()
	context_stats.clear()
	context_write_summary()
	if memory_active:
		memory_write_summary()


func context_write_summary() -> void:
	if context_summary_path.is_empty():
		return
	var file: FileAccess = FileAccess.open(context_summary_path, FileAccess.WRITE)
	if file == null:
		push_warning("[Baseline12.3] 状況別集計CSVを作成できません")
		return
	var header: PackedStringArray = PackedStringArray([
		"elapsed_s", "stage", "near_bin", "mode", "samples", "valid_samples", "short_samples", "evaluation_status"
	])
	header.append_array(PackedStringArray(STRATEGY_KEYS))
	header.append_array(PackedStringArray([
		"weighted_new_cells_per_s", "weighted_new_cells_per_m", "new_visit_fraction", "avoidance_fraction",
		"mean_sample_new_cells_per_s", "sample_variance_new_cells_per_s", "sample_std_new_cells_per_s"
	]))
	file.store_csv_line(header)
	for stage in CONTEXT_STAGES:
		for near_bin in CONTEXT_NEAR:
			for mode_name in STRATEGY_NAMES:
				var bucket_key: String = "%s|%s|%s" % [stage, near_bin, mode_name]
				var bucket: Dictionary = context_buckets.get(bucket_key, {})
				var samples: int = int(bucket.get("samples", 0))
				var valid_samples: int = int(bucket.get("valid_samples", 0))
				var status: String = "UNOBSERVED" if samples == 0 else ("SHORT_ONLY" if valid_samples == 0 else "OBSERVED")
				var row: PackedStringArray = PackedStringArray([
					"%.6f" % grid_elapsed, stage, near_bin, mode_name, str(samples), str(valid_samples), str(samples - valid_samples), status
				])
				for key in STRATEGY_KEYS:
					row.append("%.6f" % float(bucket.get(key, 0.0)) if key == "time_s" or key == "distance_m" or key == "avoidance_s" else str(int(bucket.get(key, 0))))
				var seconds: float = float(bucket.get("time_s", 0.0))
				var new_cells: float = float(bucket.get("new_cells", 0))
				var variance_text: String = ""
				var std_text: String = ""
				if valid_samples >= 2:
					var variance: float = maxf(0.0, float(bucket["m2"]) / float(valid_samples - 1))
					variance_text = "%.6f" % variance
					std_text = "%.6f" % sqrt(variance)
				row.append_array(PackedStringArray([
					strategy_ratio(new_cells, seconds), strategy_ratio(new_cells, float(bucket.get("distance_m", 0.0))),
					strategy_ratio(new_cells, new_cells + float(bucket.get("revisit_entries", 0))),
					strategy_ratio(float(bucket.get("avoidance_s", 0.0)), seconds),
					"%.6f" % float(bucket["mean"]) if valid_samples > 0 else "", variance_text, std_text
				]))
				file.store_csv_line(row)
	file.flush()
	file.close()


func _exit_tree() -> void:
	if wd_used and not wd_stopped and hybrid_mode != 3:
		wd_save("SCENE_EXIT")
	if policy_running:
		policy_finish("SCENE_EXIT")
	if policy_decision_csv != null:
		policy_decision_csv.close()
	if policy_hold_csv != null:
		policy_hold_csv.close()
	if trial_running:
		trial_finish("SCENE_EXIT")
	if trial_csv != null:
		trial_csv.close()
	if context_evaluation_active:
		context_close_episode("SCENE_EXIT")
		if context_episode_csv != null:
			context_episode_csv.close()
	if shadow_csv != null:
		shadow_csv.close()
	obs_update("SCENE_EXIT")
	if obs_state_csv != null:
		obs_state_csv.close()
	if obs_follow_csv != null:
		obs_follow_csv.close()
	if dec9_csv != null:
		dec9_csv.close()
	if decision_trial_csv != null:
		decision_trial_csv.close()
	if quality_csv != null:
		quality_csv.close()


# Baseline 12.4: evaluate the rule-selected strategy at the start of each
# context episode, BEFORE collecting any reward from this episode.
# The candidate mask describes potential strategies, not guaranteed physical paths.
# No method below writes to hybrid_mode, the planner, or context_buckets.
func shadow_initialize(experiment_name: String, mode_label: String, timestamp: String) -> void:
	var path_name: String = "user://shadow_decisions_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	shadow_csv = FileAccess.open(path_name, FileAccess.WRITE)
	if shadow_csv == null:
		push_warning("[Baseline12.4] 仮想判断CSVを作成できません")
	else:
		var header: PackedStringArray = PackedStringArray([
			"decision_id", "context_episode_id", "elapsed_s", "stage", "near_bin", "coverage_rate",
			"near_unvisited", "diagnostic_state", "reachable_unvisited", "frontier_available",
			"blocked_edges", "excluded_goals", "deferred_edges", "recent_new_30s", "recent_goal_stalls_30s",
			"safety_active", "recovery_pending", "active_frontier_goal", "rule_mode",
			"min_valid_samples", "min_relative_gain", "min_absolute_gain"
		])
		for mode_name in STRATEGY_NAMES:
			var prefix: String = mode_name.to_lower() + "_"
			for suffix in ["eligible", "samples", "valid_samples", "mean_new_per_s", "std_new_per_s"]:
				header.append(prefix + str(suffix))
		header.append_array(PackedStringArray([
			"eligible_count", "qualified_count", "best_observed_mode", "best_qualified_mode",
			"compared", "shadow_choice", "choice_differs", "reason", "rule_mean", "best_qualified_mean",
			"advantage", "required_advantage", "comparisons_total", "alternatives_total"
		]))
		if memory_active:
			for mode_name in STRATEGY_NAMES:
				var prefix: String = mode_name.to_lower() + "_"
				header.append(prefix + "prior_valid_samples")
				header.append(prefix + "current_valid_samples")
			header.append("memory_loaded_runs")
		shadow_csv.store_csv_line(header)
		shadow_csv.flush()
		print("仮想戦略判断CSV保存先: ", ProjectSettings.globalize_path(path_name))
	if policy_experiment_active:
		print("[Baseline12.7] 仮想判断の参照: ", "保存済み経験のみ" if policy_freeze_memory else "保存済み+今回の完了区間")
	print("[Baseline12.4] シャドーモード ON | 最低有効区間:%d | 相対改善:%.1f%% | 絶対改善:%.3fマス/s | 行動変更なし" % [
		shadow_min_valid_samples, shadow_min_relative_gain * 100.0, shadow_min_absolute_gain
	])


func shadow_record_decision(episode: Dictionary, safety_active: bool) -> void:
	var rule_id: int = int(episode["mode_id"])
	var rule_name: String = STRATEGY_NAMES[rule_id]
	var stage: String = str(episode["stage"])
	var near_bin: String = str(episode["near_bin"])
	var diagnostic_state: String = str(episode["start_diagnostic_state"])
	var in_map: bool = diagnostic_state == "TARGETS_AVAILABLE" or diagnostic_state == "TEMPORARILY_RESTRICTED" or diagnostic_state == "NO_CURRENT_MAP_TARGET"
	var has_targets: bool = diagnostic_state == "TARGETS_AVAILABLE" and (int(episode["start_reachable_unvisited"]) + int(episode["start_frontier_available"]) > 0)
	# LOCAL and REEXPLORE use existing guidance even when near candidates are 0.
	# REEXPLORE can return to FRONTIER under its existing rules; this is not a
	# command to disable that rule. FRONTIER needs a currently available target.
	var eligible: Array[bool] = [in_map, in_map and has_targets, in_map and is_reexplore_active()]
	var pending: bool = frontier_planner.recovery_replan_pending
	var active_goal: bool = hybrid_mode == 1 and frontier_planner.goal_cell != FrontierPlanner.NO_GOAL
	var min_samples: int = maxi(1, shadow_min_valid_samples)
	var evidence: Array[Dictionary] = []
	var eligible_count: int = 0
	var qualified_count: int = 0
	var observed_best: int = -1
	var qualified_best: int = -1
	var observed_value: float = -1.0
	var qualified_value: float = -1.0
	for i in range(3):
		var key: String = "%s|%s|%s" % [stage, near_bin, STRATEGY_NAMES[i]]
		var bucket: Dictionary = context_buckets.get(key, {})
		if memory_active:
			bucket = policy_evidence(key)
		var n: int = int(bucket.get("valid_samples", 0))
		var mean: float = float(bucket.get("mean", 0.0))
		var sd: String = ""
		if n >= 2:
			sd = "%.6f" % sqrt(maxf(0.0, float(bucket["m2"]) / float(n - 1)))
		evidence.append({"samples": int(bucket.get("samples", 0)), "n": n, "mean": mean, "std": sd})
		if not eligible[i]:
			continue
		eligible_count += 1
		if n > 0:
			if observed_best < 0 or mean > observed_value + 0.000000001 or (absf(mean - observed_value) <= 0.000000001 and i == rule_id):
				observed_best = i
				observed_value = mean
		if n >= min_samples:
			qualified_count += 1
			if qualified_best < 0 or mean > qualified_value + 0.000000001 or (absf(mean - qualified_value) <= 0.000000001 and i == rule_id):
				qualified_best = i
				qualified_value = mean
	var choice: int = rule_id
	var reason: String = ""
	var compared: bool = false
	var rule_n: int = int(evidence[rule_id]["n"])
	var rule_mean: float = float(evidence[rule_id]["mean"])
	var required: float = maxf(maxf(0.0, shadow_min_absolute_gain), maxf(0.0, shadow_min_relative_gain) * rule_mean)
	var advantage: float = qualified_value - rule_mean
	if safety_active:
		reason = "SAFETY_ACTIVE"
	elif pending:
		reason = "RECOVERY_PENDING"
	elif not in_map:
		reason = "OUTSIDE_MAP"
	elif not eligible[rule_id]:
		reason = "RULE_NOT_ELIGIBLE"
	elif rule_n < min_samples:
		reason = "RULE_INSUFFICIENT_EVIDENCE"
	elif qualified_count < 2:
		reason = "NO_QUALIFIED_ALTERNATIVE"
	else:
		compared = true
		if qualified_best == rule_id:
			reason = "RULE_BEST"
		elif advantage <= 0.000000001 or advantage + 0.000000001 < required:
			reason = "GAIN_TOO_SMALL"
		else:
			choice = qualified_best
			reason = "PREFER_ALTERNATIVE"
	shadow_decisions += 1
	if compared:
		shadow_comparisons += 1
	if choice != rule_id:
		shadow_alternative_recommendations += 1
	var observed_name: String = STRATEGY_NAMES[observed_best] if observed_best >= 0 else ""
	var qualified_name: String = STRATEGY_NAMES[qualified_best] if qualified_best >= 0 else ""
	if shadow_csv != null:
		var row: PackedStringArray = PackedStringArray([
			str(shadow_decisions), str(context_episode_count + 1), "%.6f" % float(episode["start_s"]), stage, near_bin,
			"%.6f" % float(episode["start_coverage_rate"]), str(episode["start_near_unvisited"]), diagnostic_state,
			str(episode["start_reachable_unvisited"]), str(episode["start_frontier_available"]), str(episode["start_blocked_edges"]),
			str(episode["start_excluded_goals"]), str(episode["start_deferred_edges"]), str(episode["start_recent_new_30s"]),
			str(episode["start_recent_goal_stalls_30s"]), str(int(safety_active)), str(int(pending)), str(int(active_goal)), rule_name,
			str(min_samples), "%.6f" % shadow_min_relative_gain, "%.6f" % shadow_min_absolute_gain
		])
		for i in range(3):
			var item: Dictionary = evidence[i]
			row.append_array(PackedStringArray([
				str(int(eligible[i])), str(item["samples"]), str(item["n"]),
				"%.6f" % float(item["mean"]) if int(item["n"]) > 0 else "", str(item["std"])
			]))
		row.append_array(PackedStringArray([
			str(eligible_count), str(qualified_count), observed_name, qualified_name, str(int(compared)), STRATEGY_NAMES[choice],
			str(int(choice != rule_id)), reason, "%.6f" % rule_mean if rule_n > 0 else "",
			"%.6f" % qualified_value if qualified_best >= 0 else "", "%.6f" % advantage if compared else "",
			"%.6f" % required if compared else "", str(shadow_comparisons), str(shadow_alternative_recommendations)
		]))
		if memory_active:
			for mode_name in STRATEGY_NAMES:
				var memory_key: String = "%s|%s|%s" % [stage, near_bin, mode_name]
				var prior: Dictionary = memory_prior_buckets.get(memory_key, {})
				var current: Dictionary = context_buckets.get(memory_key, {})
				row.append(str(int(prior.get("valid_samples", 0))))
				row.append(str(int(current.get("valid_samples", 0))))
			row.append(str(memory_loaded_runs))
		shadow_csv.store_csv_line(row)
		shadow_csv.flush()
	print("[Baseline12.4] 判断 #%d | %.3fs | %s %s | 実際:%s 仮想:%s | 比較可能:%d | 理由:%s | 比較累積:%d 相違累積:%d" % [
		shadow_decisions, float(episode["start_s"]), stage, near_bin, rule_name, STRATEGY_NAMES[choice], qualified_count,
		reason, shadow_comparisons, shadow_alternative_recommendations
	])


# ===== Baseline 12.5: immutable completed-run files; no map or edge memory =====
func memory_settings_signature() -> String:
	var settings: Dictionary = {"physics_ticks_per_second": str(Engine.physics_ticks_per_second)}
	settings["robot.move_speed"] = str(move_speed)
	settings["robot.turn_speed"] = str(turn_speed)
	settings["robot.wheel_radius"] = str(wheel_radius)
	settings["robot.wheel_distance"] = str(wheel_distance)
	settings["robot.safe_distance"] = str(safe_distance)
	settings["robot.grid_size"] = str(grid_size)
	settings["robot.grid_window_seconds"] = str(grid_window_seconds)
	settings["robot.grid_report_interval"] = str(grid_report_interval)
	settings["robot.efficiency_threshold"] = str(efficiency_threshold)
	settings["robot.stuck_time_limit"] = str(stuck_time_limit)
	settings["robot.escape_turn_duration"] = str(escape_turn_duration)
	settings["robot.enable_exploration_recovery"] = str(enable_exploration_recovery)
	settings["robot.exploration_rate_threshold"] = str(exploration_rate_threshold)
	settings["robot.exploration_new_cells_limit"] = str(exploration_new_cells_limit)
	settings["robot.exploration_confirm_reports"] = str(exploration_confirm_reports)
	settings["robot.exploration_turn_duration"] = str(exploration_turn_duration)
	settings["robot.exploration_cooldown"] = str(exploration_cooldown)
	settings["robot.use_shape_cast"] = str(use_shape_cast)
	settings["robot.enable_frontier_navigation"] = str(enable_frontier_navigation)
	settings["robot.enable_visit_guidance"] = str(enable_visit_guidance)
	settings["robot.guidance_decision_interval"] = str(guidance_decision_interval)
	settings["robot.guidance_scan_distance"] = str(guidance_scan_distance)
	settings["robot.guidance_body_half_width"] = str(guidance_body_half_width)
	settings["robot.guidance_floor_margin"] = str(guidance_floor_margin)
	settings["robot.guidance_turn_deadzone_degrees"] = str(guidance_turn_deadzone_degrees)
	settings["robot.enable_hybrid_navigation"] = str(enable_hybrid_navigation)
	settings["robot.hybrid_scan_interval"] = str(hybrid_scan_interval)
	settings["robot.hybrid_min_local_seconds"] = str(hybrid_min_local_seconds)
	settings["robot.hybrid_min_frontier_seconds"] = str(hybrid_min_frontier_seconds)
	settings["robot.hybrid_enter_local_cells"] = str(hybrid_enter_local_cells)
	settings["robot.hybrid_exit_local_cells"] = str(hybrid_exit_local_cells)
	settings["robot.hybrid_local_stagnation_seconds"] = str(hybrid_local_stagnation_seconds)
	settings["robot.enable_goal_recovery"] = str(enable_goal_recovery)
	settings["robot.enable_reexplore"] = str(enable_reexplore)
	settings["robot.reexplore_no_goal_seconds"] = str(reexplore_no_goal_seconds)
	settings["robot.reexplore_evaluation_seconds"] = str(reexplore_evaluation_seconds)
	settings["robot.reexplore_window_seconds"] = str(reexplore_window_seconds)
	settings["robot.enable_exploration_completion"] = str(enable_exploration_completion)
	settings["robot.completion_max_new_cells"] = str(completion_max_new_cells)
	settings["robot.completion_required_low_windows"] = str(completion_required_low_windows)
	settings["robot.deferred_completion_min_coverage"] = str(deferred_completion_min_coverage)
	settings["robot.enable_strategy_evaluation"] = str(enable_strategy_evaluation)
	settings["robot.enable_context_evaluation"] = str(enable_context_evaluation)
	settings["robot.context_window_seconds"] = str(context_window_seconds)
	settings["robot.context_min_sample_seconds"] = str(context_min_sample_seconds)
	settings["planner.scan_interval"] = str(frontier_planner.scan_interval)
	settings["planner.scan_range"] = str(frontier_planner.scan_range)
	settings["planner.scan_ray_count"] = str(frontier_planner.scan_ray_count)
	settings["planner.scan_height"] = str(frontier_planner.scan_height)
	settings["planner.scan_step"] = str(frontier_planner.scan_step)
	settings["planner.plan_interval"] = str(frontier_planner.plan_interval)
	settings["planner.map_cell_size"] = str(frontier_planner.map_cell_size)
	settings["planner.floor_half_extent"] = str(frontier_planner.floor_half_extent)
	settings["planner.robot_clearance"] = str(frontier_planner.robot_clearance)
	settings["planner.waypoint_arrival_radius"] = str(frontier_planner.waypoint_arrival_radius)
	settings["planner.recovery_window_seconds"] = str(frontier_planner.recovery_window_seconds)
	settings["planner.recovery_min_movement"] = str(frontier_planner.recovery_min_movement)
	settings["planner.recovery_exclusion_seconds"] = str(frontier_planner.recovery_exclusion_seconds)
	settings["planner.enable_failure_memory"] = str(frontier_planner.enable_failure_memory)
	settings["planner.recovery_max_exclusion_seconds"] = str(frontier_planner.recovery_max_exclusion_seconds)
	settings["planner.enable_edge_memory"] = str(frontier_planner.enable_edge_memory)
	settings["planner.edge_failure_penalty"] = str(frontier_planner.edge_failure_penalty)
	settings["planner.edge_max_penalty"] = str(frontier_planner.edge_max_penalty)
	settings["planner.edge_max_reroutes_per_goal"] = str(frontier_planner.edge_max_reroutes_per_goal)
	settings["planner.enable_edge_blocking"] = str(frontier_planner.enable_edge_blocking)
	settings["planner.edge_block_seconds"] = str(frontier_planner.edge_block_seconds)
	settings["planner.enable_adaptive_edge_blocking"] = str(frontier_planner.enable_adaptive_edge_blocking)
	settings["planner.adaptive_edge_block_max_seconds"] = str(frontier_planner.adaptive_edge_block_max_seconds)
	settings["planner.enable_edge_deferral"] = str(frontier_planner.enable_edge_deferral)
	settings["planner.edge_deferral_failure_limit"] = str(frontier_planner.edge_deferral_failure_limit)
	settings["planner.enable_success_memory"] = str(frontier_planner.enable_success_memory)
	settings["planner.enable_success_cost_recovery"] = str(frontier_planner.enable_success_cost_recovery)
	settings["planner.edge_success_recovery_credit"] = str(frontier_planner.edge_success_recovery_credit)
	settings["planner.enable_exploration_diagnostics"] = str(frontier_planner.enable_exploration_diagnostics)
	return JSON.stringify(settings)


func memory_merge_buckets(a: Dictionary, b: Dictionary) -> Dictionary:
	# Parallel Welford merge. Never modify either input dictionary.
	var n_a: int = int(a.get("valid_samples", 0))
	var n_b: int = int(b.get("valid_samples", 0))
	var n: int = n_a + n_b
	var mean_a: float = float(a.get("mean", 0.0))
	var mean_b: float = float(b.get("mean", 0.0))
	var difference: float = mean_b - mean_a
	var merged: Dictionary = {"samples": int(a.get("samples", 0)) + int(b.get("samples", 0)),
		"valid_samples": n, "mean": 0.0, "m2": 0.0}
	if n > 0:
		merged["mean"] = mean_a + difference * float(n_b) / float(n)
		merged["m2"] = float(a.get("m2", 0.0)) + float(b.get("m2", 0.0)) + difference * difference * float(n_a) * float(n_b) / float(n)
	for key in STRATEGY_KEYS:
		if key == "time_s" or key == "distance_m" or key == "avoidance_s":
			merged[key] = float(a.get(key, 0.0)) + float(b.get(key, 0.0))
		else:
			merged[key] = int(a.get(key, 0)) + int(b.get(key, 0))
	return merged


func memory_number_valid(value: Variant, integer_only: bool = false) -> bool:
	if typeof(value) != TYPE_INT and typeof(value) != TYPE_FLOAT:
		return false
	var number: float = float(value)
	return is_finite(number) and number >= 0.0 and number <= 1000000000000.0 and (not integer_only or number == floor(number))


func memory_bucket_valid(bucket: Variant) -> bool:
	if not bucket is Dictionary:
		return false
	for key in ["samples", "valid_samples", "mean", "m2"]:
		if not memory_number_valid(bucket.get(key), key == "samples" or key == "valid_samples"):
			return false
	if int(bucket["samples"]) <= 0 or int(bucket["valid_samples"]) > int(bucket["samples"]):
		return false
	if int(bucket["valid_samples"]) == 0 and (float(bucket["mean"]) != 0.0 or float(bucket["m2"]) != 0.0):
		return false
	for key in STRATEGY_KEYS:
		if not memory_number_valid(bucket.get(key), key != "time_s" and key != "distance_m" and key != "avoidance_s"):
			return false
	return float(bucket["time_s"]) > 0.0 and float(bucket["avoidance_s"]) <= float(bucket["time_s"]) + 0.000001


func memory_initialize(experiment_name: String, mode_label: String, timestamp: String) -> void:
	memory_environment = experiment_name
	memory_run_id = "%s_%d_%d" % [timestamp, OS.get_process_id(), Time.get_ticks_usec()]
	memory_settings = memory_settings_signature()
	memory_summary_path = "user://memory_summary_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	var write_directory: String = policy_memory_directory()
	var directory_path: String = ProjectSettings.globalize_path(write_directory)
	var error: Error = DirAccess.make_dir_recursive_absolute(directory_path)
	if error != OK and not DirAccess.dir_exists_absolute(directory_path):
		push_warning("[Baseline12.5] 記憶フォルダを作成できません。今回の経験だけで判断します")
		return
	memory_load_directory(MEMORY_DIRECTORY)
	if trials_enabled or policy_experiment_active:
		memory_load_directory(TRIAL_MEMORY_DIRECTORY)
	memory_write_summary()
	print("[Baseline12.5] 経験読込: %d実験 | 同一環境限定:%s | 保存先:%s" % [memory_loaded_runs, str(memory_same_environment_only), directory_path])


func memory_load_directory(directory_name: String) -> void:
	var directory: DirAccess = DirAccess.open(directory_name)
	if directory == null:
		push_warning("[Baseline12.5] 記憶フォルダを開けません: " + directory_name)
		return
	var names: PackedStringArray = directory.get_files()
	names.sort()
	for filename in names:
		if filename.begins_with("run_") and filename.ends_with(".json"):
			memory_load_run(filename, directory_name)


func memory_load_run(filename: String, directory_name: String) -> void:
	var file: FileAccess = FileAccess.open(directory_name.path_join(filename), FileAccess.READ)
	if file == null:
		push_warning("[Baseline12.5] 読込失敗: " + filename)
		return
	if file.get_length() > 1048576:
		file.close()
		push_warning("[Baseline12.5] サイズ上限超過: " + filename)
		return
	var parsed: Variant = JSON.parse_string(file.get_as_text())
	file.close()
	if not parsed is Dictionary:
		push_warning("[Baseline12.5] JSON不正: " + filename)
		return
	var data: Dictionary = parsed
	if data.get("schema", "") != MEMORY_SCHEMA or data.get("settings", "") != memory_settings:
		print("[Baseline12.5] 設定/形式が異なるため除外: ", filename)
		return
	# Active trials and old rule-driven observations are intentionally pooled
	# only in the active experiment. Do not import active-policy runs in OFF mode.
	if directory_name == TRIAL_MEMORY_DIRECTORY:
		if data.get("acquisition_policy", "") != TRIAL_POLICY or data.get("trial_settings", "") != trial_settings_signature():
			print("[Baseline12.6] 試行設定が異なるため除外: ", filename)
			return
	elif data.has("acquisition_policy"):
		push_warning("[Baseline12.6] 通常記憶フォルダ内の試行記録を除外: " + filename)
		return
	if data.has("selection_policy"):
		push_warning("[Baseline12.7] 比較実験の記録を学習元から除外: " + filename)
		return
	var run_id: String = str(data.get("run_id", ""))
	var environment_name: String = str(data.get("environment", ""))
	if run_id.is_empty() or environment_name.is_empty() or filename != "run_" + run_id + ".json" or memory_loaded_ids.has(run_id) or run_id == memory_run_id:
		push_warning("[Baseline12.5] 実験ID不正/重複: " + filename)
		return
	if memory_same_environment_only and environment_name != memory_environment:
		return
	if str(data.get("completion_reason", "")) not in ["LOW_PROGRESS_AND_NO_MAP_TARGETS", "LOW_PROGRESS_WITH_DEFERRED"]:
		push_warning("[Baseline12.5] 完了記録ではない: " + filename)
		return
	var stored: Variant = data.get("buckets")
	if not stored is Dictionary or stored.is_empty() or stored.size() > 36:
		push_warning("[Baseline12.5] 評価データ不正: " + filename)
		return
	# Validate the entire record before merging any part of it.
	var episode_total: int = 0
	for key in stored.keys():
		var parts: PackedStringArray = str(key).split("|")
		if parts.size() != 3 or parts[0] not in CONTEXT_STAGES or parts[1] not in CONTEXT_NEAR or parts[2] not in STRATEGY_NAMES or not memory_bucket_valid(stored[key]):
			push_warning("[Baseline12.5] 評価区分不正: " + filename)
			return
		episode_total += int(stored[key]["samples"])
	if not memory_number_valid(data.get("episode_count"), true) or episode_total != int(data["episode_count"]):
		push_warning("[Baseline12.5] 区間数不一致: " + filename)
		return
	for key in stored.keys():
		memory_prior_buckets[key] = memory_merge_buckets(memory_prior_buckets.get(key, {}), stored[key])
		if int(stored[key]["valid_samples"]) > 0:
			memory_prior_runs_by_bucket[key] = int(memory_prior_runs_by_bucket.get(key, 0)) + 1
			if enable_policy_observation and policy_experiment_active:
				if not obs_prior_environments.has(key):
					obs_prior_environments[key] = {}
				obs_prior_environments[key][environment_name] = true
	memory_loaded_ids[run_id] = true
	memory_loaded_runs += 1
	print("[Baseline12.5] 読込: %s | %s | %d区間" % [run_id, environment_name, episode_total])


func memory_save_completed_run() -> void:
	if memory_saved or context_buckets.is_empty():
		return
	if memory_interrupted:
		print("[Baseline12.5] 中断を含む実験のため記憶保存を省略")
		return
	var data: Dictionary = {"schema": MEMORY_SCHEMA, "run_id": memory_run_id,
		"environment": memory_environment, "settings": memory_settings,
		"completion_reason": completion_reason, "elapsed_s": grid_elapsed,
		"episode_count": context_episode_count, "buckets": context_buckets}
	var write_directory: String = policy_memory_directory()
	if trials_enabled:
		data["acquisition_policy"] = TRIAL_POLICY
		data["trial_settings"] = trial_settings_signature()
		data["trial_count"] = trial_count
		data["trial_valid_count"] = trial_valid_count
		data["trial_total_seconds"] = trial_total_seconds
		data["trial_total_new_cells"] = trial_total_new
	if policy_experiment_active:
		var source_ids: Array = memory_loaded_ids.keys()
		source_ids.sort()
		data["selection_policy"] = POLICY_NAME
		data["policy_settings"] = policy_settings_signature()
		data["prior_run_ids"] = source_ids
		data["policy_logging_ready"] = policy_logging_ready
		data["policy_decision_count"] = policy_decision_count
		data["policy_comparison_count"] = policy_comparison_count
		data["policy_prefer_count"] = policy_prefer_count
		data["policy_hold_count"] = policy_hold_count
		data["policy_valid_count"] = policy_valid_count
		data["policy_total_seconds"] = policy_total_seconds
		data["policy_total_new_cells"] = policy_total_new
		if enable_policy_observation:
			data["observation_schema"] = "policy_observation_v1"
			data["observation_logging_ready"] = obs_state_csv != null and obs_follow_csv != null
			data["observation_state_rows"] = obs_state_rows
			data["observation_followup_rows"] = obs_follow_rows
			data["observation_full_horizon_rows"] = obs_complete_rows
			if dec9_active():
				data["decision_schema"] = DEC9_SCHEMA
				data["active_decision_enabled"] = enable_active_decision_learning
				data["active_decision_count"] = decision_trial_count
				data["active_decision_target_runs"] = decision_trial_target_runs
				data["active_decision_max_per_run"] = decision_trial_max_per_run
				data["decision_observations"] = dec9_records
				data["quality_schema"] = "hold_quality_v1"
				data["quality_enabled"] = enable_experience_quality
				data["quality_max_safety_runs_per_environment"] = quality_max_safety_runs_per_environment
				data["decision_quality"] = quality_results
				data["decision_prior_run_ids"] = dec9_loaded_ids.keys()
				data["decision_shadow_rows"] = dec9_rows
				data["decision_shadow_recommendations"] = dec9_recommendations
	var target: String = write_directory.path_join("run_" + memory_run_id + ".json")
	var temporary: String = target + ".tmp"
	if FileAccess.file_exists(target):
		push_warning("[Baseline12.5] 同じ実験IDが存在するため上書きしません")
		return
	var file: FileAccess = FileAccess.open(temporary, FileAccess.WRITE)
	if file == null:
		push_warning("[Baseline12.5] 記憶保存失敗")
		return
	file.store_string(JSON.stringify(data, "\t", true, true))
	file.flush()
	var error: Error = file.get_error()
	file.close()
	if error != OK:
		push_warning("[Baseline12.5] 記憶書込失敗")
		return
	error = DirAccess.rename_absolute(ProjectSettings.globalize_path(temporary), ProjectSettings.globalize_path(target))
	if error != OK:
		push_warning("[Baseline12.5] 記憶ファイル確定失敗")
		return
	memory_saved = true
	print("[Baseline12.5] 経験保存: %s | %d区間 | 今回分のみ" % [ProjectSettings.globalize_path(target), context_episode_count])


func memory_write_summary() -> void:
	var file: FileAccess = FileAccess.open(memory_summary_path, FileAccess.WRITE)
	if file == null:
		push_warning("[Baseline12.5] 記憶集計CSVを作成できません")
		return
	file.store_csv_line(PackedStringArray(["elapsed_s", "stage", "near_bin", "mode", "loaded_runs",
		"prior_runs_with_valid_samples", "prior_samples", "prior_valid_samples", "current_samples", "current_valid_samples",
		"combined_samples", "combined_valid_samples", "prior_mean", "current_mean", "combined_mean", "combined_std",
		"combined_time_s", "combined_distance_m", "combined_new_cells"]))
	for stage in CONTEXT_STAGES:
		for near_bin in CONTEXT_NEAR:
			for mode_name in STRATEGY_NAMES:
				var key: String = "%s|%s|%s" % [stage, near_bin, mode_name]
				var prior: Dictionary = memory_prior_buckets.get(key, {})
				var current: Dictionary = context_buckets.get(key, {})
				var combined: Dictionary = memory_merge_buckets(prior, current)
				var n: int = int(combined["valid_samples"])
				file.store_csv_line(PackedStringArray(["%.6f" % grid_elapsed, stage, near_bin, mode_name, str(memory_loaded_runs),
					str(memory_prior_runs_by_bucket.get(key, 0)), str(prior.get("samples", 0)), str(prior.get("valid_samples", 0)),
					str(current.get("samples", 0)), str(current.get("valid_samples", 0)), str(combined["samples"]), str(n),
					"%.6f" % float(prior["mean"]) if int(prior.get("valid_samples", 0)) > 0 else "",
					"%.6f" % float(current["mean"]) if int(current.get("valid_samples", 0)) > 0 else "",
					"%.6f" % float(combined["mean"]) if n > 0 else "",
					"%.6f" % sqrt(maxf(0.0, float(combined["m2"]) / float(n - 1))) if n >= 2 else "",
					"%.6f" % float(combined["time_s"]), "%.6f" % float(combined["distance_m"]), str(combined["new_cells"])]))
	file.flush()
	file.close()


# ===== Baseline 12.6: controlled acquisition, not greedy policy selection =====
func trial_settings_signature() -> String:
	return JSON.stringify({"duration_s": str(trial_duration_seconds), "warmup_s": str(trial_warmup_seconds),
		"cooldown_s": str(trial_cooldown_seconds), "max_per_run": str(trial_max_per_run),
		"target_valid_samples": str(trial_target_valid_samples), "same_environment_only": str(memory_same_environment_only)})


func trial_initialize(experiment_name: String, mode_label: String, timestamp: String) -> void:
	var path_name: String = "user://active_trials_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	trial_csv = FileAccess.open(path_name, FileAccess.WRITE)
	if trial_csv == null:
		push_warning("[Baseline12.6] 試行CSVを作成できないため試行OFF")
		trials_enabled = false
		return
	var header: PackedStringArray = PackedStringArray(["trial_id", "context_episode_id", "start_s", "end_s", "end_reason",
		"stage", "near_bin", "start_visited", "start_near_unvisited", "start_diagnostic_state",
		"start_reachable_unvisited", "start_frontier_available", "previous_mode", "trial_mode",
		"previous_valid_samples", "trial_valid_samples_before", "trial_prior_valid_samples", "memory_loaded_runs",
		"planned_duration_s", "valid_sample", "end_visited"])
	header.append_array(PackedStringArray(STRATEGY_KEYS))
	header.append_array(PackedStringArray(["new_cells_per_s", "new_cells_per_m", "avoidance_fraction", "trial_total_s"]))
	trial_csv.store_csv_line(header)
	trial_csv.flush()
	trial_next_allowed_at = maxf(0.0, trial_warmup_seconds)
	print("[Baseline12.6] 能動試行 ON | 最大:%d回 | 時間:%.1fs | 間隔:%.1fs | 目標有効区間:%d" % [trial_max_per_run, trial_duration_seconds, trial_cooldown_seconds, trial_target_valid_samples])
	print("能動試行CSV保存先: ", ProjectSettings.globalize_path(path_name))


func trial_navigation(delta: float) -> Vector2:
	# This is called ONLY inside the normal safety-cleared hybrid branch.
	if not trial_running:
		trial_try_start()
	if not trial_running:
		return update_hybrid_navigation(delta)
	# Keep the selected high-level strategy for a bounded interval, not the
	# physical controls. Normal avoidance and goal recovery still run outside.
	hybrid_mode_elapsed += delta
	hybrid_scan_timer -= delta
	if hybrid_scan_timer <= 0.0:
		hybrid_scan_timer = maxf(hybrid_scan_interval, 0.1)
		hybrid_near_unvisited = count_safe_nearby_unvisited_cells()
	if hybrid_mode == 0:
		hybrid_local_frames += 1
		return update_visit_guidance(delta)
	hybrid_frontier_frames += 1
	var controls: Vector2 = frontier_planner.tick(delta)
	# End the forced interval if the planner no longer has a usable goal/path.
	# Let normal recovery / REEXPLORE logic take over on the next safe frame.
	if frontier_planner.goal_cell == FrontierPlanner.NO_GOAL or frontier_planner.path.size() < 2:
		if not frontier_planner.recovery_replan_pending:
			trial_end_requested = "NO_PLAN"
	return controls


func trial_try_start() -> void:
	# Only at an existing context boundary; never split an ordinary sample.
	if policy_running or (policy_experiment_active and grid_elapsed + 0.000001 < policy_next_allowed_at):
		return
	if not context_episode.is_empty() or trial_count >= maxi(0, trial_max_per_run) or grid_elapsed + 0.000001 < trial_next_allowed_at:
		return
	if hybrid_mode != 0 and hybrid_mode != 1:
		return # REEXPLORE / COMPLETE are not overridden.
	if not is_on_floor() or avoiding or escape_turn_timer > 0.0 or exploration_turn_timer > 0.0 or frontier_planner.recovery_replan_pending:
		return
	var minimum_dwell: float = hybrid_min_local_seconds if hybrid_mode == 0 else hybrid_min_frontier_seconds
	if hybrid_mode_elapsed + 0.000001 < minimum_dwell:
		return
	var summary: Dictionary = frontier_planner.build_exploration_diagnostics()["summary"]
	if str(summary["state"]) != "TARGETS_AVAILABLE" or int(summary["reachable_unvisited"]) + int(summary["frontier_available"]) <= 0:
		return
	var near_count: int = count_safe_nearby_unvisited_cells()
	var alternative: int = 1 - hybrid_mode
	if alternative == 0:
		# Do not abandon an unfinished planned goal to collect a LOCAL sample.
		var goal: Vector2i = frontier_planner.goal_cell
		if near_count <= 0 or (goal != FrontierPlanner.NO_GOAL and int(grid_visit_counts.get(goal, 0)) <= 0):
			return
	var visited: int = context_visited_count()
	var stage: String = context_stage(visited)
	var near_bin: String = context_near_bin(near_count)
	var previous_key: String = "%s|%s|%s" % [stage, near_bin, STRATEGY_NAMES[hybrid_mode]]
	var trial_key: String = "%s|%s|%s" % [stage, near_bin, STRATEGY_NAMES[alternative]]
	if trial_attempted_keys.has(trial_key):
		return
	var previous: Dictionary = policy_evidence(previous_key)
	var evidence: Dictionary = policy_evidence(trial_key)
	var n: int = int(evidence["valid_samples"])
	var previous_n: int = int(previous["valid_samples"])
	# No greedy reward comparison: try a strictly under-sampled alternative.
	if n >= maxi(1, trial_target_valid_samples) or n >= previous_n:
		return
	var duration: float = minf(clampf(trial_duration_seconds, 5.0, 30.0), maxf(context_window_seconds, 5.0))
	if duration + 0.000001 < context_min_sample_seconds:
		return
	trial_count += 1
	trial_attempted_keys[trial_key] = true
	trial_running = true
	trial_end_requested = ""
	trial_info = {"start_s": grid_elapsed, "stage": stage, "near_bin": near_bin, "start_visited": visited,
		"near": near_count, "diagnostic": summary["state"], "reachable": summary["reachable_unvisited"],
		"frontier": summary["frontier_available"], "previous_mode": hybrid_mode, "mode": alternative,
		"previous_n": previous_n, "n": n, "prior_n": int(memory_prior_buckets.get(trial_key, {}).get("valid_samples", 0)),
		"duration": duration, "episode_id": context_episode_count + 1}
	hybrid_near_unvisited = near_count
	switch_hybrid_mode(alternative)
	print("[Baseline12.6] 試行開始 #%d | %.3fs | %s %s | %s → %s | 経験:%d vs %d | 最大%.1fs" % [trial_count, grid_elapsed, stage, near_bin, STRATEGY_NAMES[int(trial_info["previous_mode"])], STRATEGY_NAMES[alternative], previous_n, n, duration])


func trial_after_frame() -> void:
	if not trial_running:
		return
	# Time is AUTO physics time, including avoidance; no unbounded trial.
	if escape_turn_timer > 0.0:
		trial_finish("PHYSICAL_RECOVERY")
	elif frontier_planner.recovery_replan_pending:
		trial_finish("RECOVERY_PENDING")
	elif not trial_end_requested.is_empty():
		trial_finish(trial_end_requested)
	elif grid_elapsed - float(trial_info["start_s"]) + 0.000001 >= float(trial_info["duration"]):
		trial_finish("TIME_LIMIT")


func trial_finish(reason: String) -> void:
	if not trial_running:
		return
	var seconds: float = float(context_stats.get("time_s", 0.0))
	var new_cells: int = int(context_stats.get("new_cells", 0))
	var valid: bool = seconds > 0.0 and seconds + 0.000001 >= context_min_sample_seconds
	trial_total_seconds += seconds
	trial_total_new += new_cells
	if valid:
		trial_valid_count += 1
	if trial_csv != null:
		var row: PackedStringArray = PackedStringArray([str(trial_count), str(trial_info["episode_id"]),
			"%.6f" % float(trial_info["start_s"]), "%.6f" % grid_elapsed, reason,
			str(trial_info["stage"]), str(trial_info["near_bin"]), str(trial_info["start_visited"]), str(trial_info["near"]),
			str(trial_info["diagnostic"]), str(trial_info["reachable"]), str(trial_info["frontier"]),
			STRATEGY_NAMES[int(trial_info["previous_mode"])], STRATEGY_NAMES[int(trial_info["mode"])],
			str(trial_info["previous_n"]), str(trial_info["n"]), str(trial_info["prior_n"]), str(memory_loaded_runs),
			"%.6f" % float(trial_info["duration"]), str(int(valid)), str(context_visited_count())])
		for key in STRATEGY_KEYS:
			row.append("%.6f" % float(context_stats.get(key, 0.0)) if key == "time_s" or key == "distance_m" or key == "avoidance_s" else str(int(context_stats.get(key, 0))))
		row.append_array(PackedStringArray([strategy_ratio(float(new_cells), seconds),
			strategy_ratio(float(new_cells), float(context_stats.get("distance_m", 0.0))),
			strategy_ratio(float(context_stats.get("avoidance_s", 0.0)), seconds), "%.6f" % trial_total_seconds]))
		trial_csv.store_csv_line(row)
		trial_csv.flush()
	# Do not reset the planner or interrupt avoidance here. The trial mode
	# becomes the current normal mode; standard transitions regain authority.
	context_close_episode("ACTIVE_TRIAL_" + reason)
	trial_running = false
	trial_end_requested = ""
	trial_info.clear()
	trial_next_allowed_at = grid_elapsed + maxf(10.0, trial_cooldown_seconds)
	if policy_experiment_active:
		policy_next_allowed_at = maxf(policy_next_allowed_at, trial_next_allowed_at)
	print("[Baseline12.6] 試行終了 #%d | %s | %.3fs | 新規:%d | 有効:%s | 試行累積:%.3fs" % [trial_count, reason, seconds, new_cells, str(valid), trial_total_seconds])


# ===== Baseline 12.7: pre-transition policy arbitration =====
func policy_memory_directory() -> String:
	if policy_experiment_active:
		if enable_policy_observation and enable_decision_memory:
			return DEC12_DIRECTORY
		return OBS_MEMORY_DIRECTORY if enable_policy_observation else POLICY_MEMORY_DIRECTORY
	return TRIAL_MEMORY_DIRECTORY if trials_enabled else MEMORY_DIRECTORY


func policy_evidence(key: String) -> Dictionary:
	var prior: Dictionary = memory_prior_buckets.get(key, {})
	if policy_experiment_active and policy_freeze_memory:
		return memory_merge_buckets(prior, {})
	return memory_merge_buckets(prior, context_buckets.get(key, {}))


func policy_settings_signature() -> String:
	return JSON.stringify({"learned_enabled": enable_learned_strategy_selection,
		"freeze_memory": policy_freeze_memory, "trials_enabled": trials_enabled,
		"hold_s": policy_hold_seconds, "warmup_s": policy_warmup_seconds,
		"cooldown_s": policy_cooldown_seconds, "max_holds": policy_max_per_run,
		"min_valid_samples": shadow_min_valid_samples, "min_relative_gain": shadow_min_relative_gain,
		"min_absolute_gain": shadow_min_absolute_gain, "trial_settings": trial_settings_signature()})


func policy_initialize(experiment_name: String, mode_label: String, timestamp: String) -> void:
	var decision_path: String = "user://policy_decisions_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	var hold_path: String = "user://policy_interventions_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	policy_decision_csv = FileAccess.open(decision_path, FileAccess.WRITE)
	policy_hold_csv = FileAccess.open(hold_path, FileAccess.WRITE)
	if policy_decision_csv == null or policy_hold_csv == null:
		push_warning("[Baseline12.7] CSV作成失敗: 活用を無効化（記憶は比較実験用に分離）")
		return
	policy_decision_csv.store_csv_line(PackedStringArray(["decision_id", "elapsed_s", "stage", "near_bin", "visited", "near_unvisited",
		"diagnostic_state", "reachable_unvisited", "frontier_available", "incumbent_mode", "rule_proposal", "executed_choice",
		"incumbent_prior_n", "incumbent_current_n", "incumbent_used_n", "incumbent_mean", "incumbent_std",
		"proposal_prior_n", "proposal_current_n", "proposal_used_n", "proposal_mean", "proposal_std",
		"gain", "required_gain", "compared", "prefer_incumbent", "reason", "hold_id", "memory_loaded_runs", "freeze_memory", "learned_enabled"]))
	policy_decision_csv.flush()
	var header: PackedStringArray = PackedStringArray(["hold_id", "decision_id", "context_episode_id", "start_s", "end_s", "end_reason",
		"stage", "near_bin", "start_visited", "end_visited", "retained_mode", "rule_proposal", "planned_duration_s", "valid_sample"])
	header.append_array(PackedStringArray(STRATEGY_KEYS))
	header.append_array(PackedStringArray(["new_cells_per_s", "new_cells_per_m", "avoidance_fraction", "hold_total_s"]))
	policy_hold_csv.store_csv_line(header)
	policy_hold_csv.flush()
	policy_logging_ready = true
	policy_next_allowed_at = maxf(0.0, policy_warmup_seconds)
	print("[Baseline12.7] 比較実験 ON | 活用:%s | 固定記憶:%s | 最大:%d回 | 継続:%.1fs" % [str(enable_learned_strategy_selection), str(policy_freeze_memory), policy_max_per_run, policy_hold_seconds])
	print("戦略選択CSV保存先: ", ProjectSettings.globalize_path(decision_path))
	print("活用区間CSV保存先: ", ProjectSettings.globalize_path(hold_path))


func policy_std(bucket: Dictionary) -> String:
	var n: int = int(bucket.get("valid_samples", 0))
	return "%.6f" % sqrt(maxf(0.0, float(bucket.get("m2", 0.0)) / float(n - 1))) if n >= 2 else ""


func policy_allow_transition(proposed: int, supplied_summary: Dictionary = {}) -> bool:
	# True means the ordinary rule proceeds unchanged. Never called on a
	# completion or a no-target REEXPLORE entry. The incumbent is retained,
	# so no unfinished goal is cancelled and no forced planner reset occurs.
	if not policy_experiment_active or not policy_logging_ready or context_episode_csv == null:
		return true
	var incumbent: int = hybrid_mode
	if incumbent < 0 or incumbent >= 3 or proposed < 0 or proposed >= 3 or incumbent == proposed:
		return true
	var summary: Dictionary = supplied_summary
	if summary.is_empty():
		summary = frontier_planner.build_exploration_diagnostics()["summary"]
	var near_count: int = count_safe_nearby_unvisited_cells()
	var visited: int = context_visited_count()
	var stage: String = context_stage(visited)
	var near_bin: String = context_near_bin(near_count)
	var has_targets: bool = str(summary["state"]) == "TARGETS_AVAILABLE" and int(summary["reachable_unvisited"]) + int(summary["frontier_available"]) > 0
	# Retain LOCAL only if a nearby safe unvisited cell exists; FRONTIER
	# requires targets. REEXPLORE continues its own completion checks.
	var incumbent_eligible: bool = has_targets and (incumbent != 0 or near_count > 0)
	var proposed_eligible: bool = has_targets and (proposed != 0 or near_count > 0)
	var safe_now: bool = is_on_floor() and not avoiding and escape_turn_timer <= 0.0 and exploration_turn_timer <= 0.0 and not frontier_planner.recovery_replan_pending
	if policy_running:
		if safe_now and incumbent_eligible and proposed == int(policy_info["proposal"]) and grid_elapsed - float(policy_info["start_s"]) + 0.000001 < float(policy_info["duration"]):
			return false
		policy_finish("TRANSITION_RELEASE")
		return true
	var incumbent_key: String = "%s|%s|%s" % [stage, near_bin, STRATEGY_NAMES[incumbent]]
	var proposed_key: String = "%s|%s|%s" % [stage, near_bin, STRATEGY_NAMES[proposed]]
	var attempted_key: String = incumbent_key + ">" + STRATEGY_NAMES[proposed]
	var incumbent_evidence: Dictionary = policy_evidence(incumbent_key)
	var proposed_evidence: Dictionary = policy_evidence(proposed_key)
	var decision_current_counts: Dictionary = {
		incumbent_key: int(context_buckets.get(incumbent_key, {}).get("valid_samples", 0)),
		proposed_key: int(context_buckets.get(proposed_key, {}).get("valid_samples", 0))}
	var incumbent_n: int = int(incumbent_evidence["valid_samples"])
	var proposed_n: int = int(proposed_evidence["valid_samples"])
	var incumbent_mean: float = float(incumbent_evidence["mean"])
	var proposed_mean: float = float(proposed_evidence["mean"])
	var gain: float = incumbent_mean - proposed_mean
	var required_gain: float = maxf(maxf(0.0, shadow_min_absolute_gain), maxf(0.0, shadow_min_relative_gain) * proposed_mean)
	var duration: float = minf(clampf(policy_hold_seconds, 5.0, 30.0), maxf(context_window_seconds, 5.0))
	var reason: String = ""
	var compared: bool = false
	var prefer_incumbent: bool = false
	var apply_hold: bool = false
	if trial_running:
		reason = "ACTIVE_TRIAL"
	elif not safe_now:
		reason = "SAFETY_OR_RECOVERY"
	elif not incumbent_eligible or not proposed_eligible:
		reason = "STRATEGY_NOT_ELIGIBLE"
	elif incumbent_n < maxi(1, shadow_min_valid_samples) or proposed_n < maxi(1, shadow_min_valid_samples):
		reason = "INSUFFICIENT_EVIDENCE"
	else:
		compared = true
		prefer_incumbent = gain > 0.000000001 and gain + 0.000000001 >= required_gain
		if not prefer_incumbent:
			reason = "RULE_BEST_OR_GAIN_TOO_SMALL"
		elif not enable_learned_strategy_selection:
			reason = "CONTROL_ONLY"
		elif policy_hold_count >= maxi(0, policy_max_per_run):
			reason = "RUN_LIMIT"
		elif grid_elapsed + 0.000001 < maxf(policy_next_allowed_at, trial_next_allowed_at):
			reason = "WARMUP_OR_COOLDOWN"
		elif policy_attempted_keys.has(attempted_key):
			reason = "ALREADY_TRIED"
		elif duration + 0.000001 < context_min_sample_seconds:
			reason = "DURATION_TOO_SHORT"
		else:
			reason = "RETAIN_BY_EXPERIENCE"
			apply_hold = true
	# Acquisition is independent of legacy exploitation, but shares its safety and budget gates.
	if enable_active_decision_learning and dec9_csv != null and decision_trial_csv != null and policy_freeze_memory and not trials_enabled and not trial_running and safe_now and incumbent_eligible and proposed_eligible and not wd_used and obs_state_csv != null and obs_follow_csv != null and grid_elapsed >= maxf(30.0, maxf(policy_next_allowed_at, trial_next_allowed_at)) and decision_trial_count < decision_trial_max_per_run and policy_hold_count < policy_max_per_run and not policy_attempted_keys.has(attempted_key) and duration >= context_min_sample_seconds:
		var recent: int = 0
		for event in grid_events:
			if grid_elapsed - float(event["time"]) <= 30.0 and bool(event["is_new"]):
				recent += 1
		var state: Dictionary = {"stage": stage, "near": near_bin, "progress": dec9_progress(recent, minf(grid_elapsed, minf(30.0, grid_window_seconds))), "incumbent": STRATEGY_NAMES[incumbent], "proposal": STRATEGY_NAMES[proposed]}
		var key: String = dec9_key(state, 30, "KEEP")
		var kn: int = int(quality_evidence(key).get("runs", 0))
		var sn: int = int(quality_evidence(dec9_key(state, 30, "SWITCH")).get("runs", 0))
		var retry_blocked: bool = enable_experience_quality and kn < sn and quality_safety_runs(key, memory_environment) >= quality_max_safety_runs_per_environment
		if state["progress"] != "WARMUP" and not decision_trial_keys.has(key) and mini(kn, sn) < decision_trial_target_runs and kn != sn and not retry_blocked:
			apply_hold = kn < sn
			reason = "ACTIVE_DECISION_KEEP" if apply_hold else "ACTIVE_DECISION_SWITCH"
			decision_trial_count += 1
			decision_trial_keys[key] = true
			policy_attempted_keys[attempted_key] = true
			policy_next_allowed_at = grid_elapsed + maxf(10.0, policy_cooldown_seconds)
			trial_next_allowed_at = maxf(trial_next_allowed_at, policy_next_allowed_at)
			decision_trial_csv.store_csv_line(PackedStringArray([str(decision_trial_count), str(policy_decision_count + 1), "%.6f" % grid_elapsed, key, str(kn), str(sn), reason]))
			decision_trial_csv.flush()
	policy_decision_count += 1
	if compared:
		policy_comparison_count += 1
	if prefer_incumbent:
		policy_prefer_count += 1
	if apply_hold:
		# Close only the preceding ordinary sample. Decision values above
		# use only closed episodes; no reward from the new hold leaks in.
		context_close_episode("POLICY_BOUNDARY")
		policy_hold_count += 1
		policy_attempted_keys[attempted_key] = true
		policy_running = true
		policy_info = {"start_s": grid_elapsed, "duration": duration, "mode": incumbent, "proposal": proposed,
			"stage": stage, "near_bin": near_bin, "start_visited": visited, "decision_id": policy_decision_count,
			"episode_id": context_episode_count + 1, "active_decision": reason == "ACTIVE_DECISION_KEEP"}
	var row: PackedStringArray = PackedStringArray([str(policy_decision_count), "%.6f" % grid_elapsed, stage, near_bin, str(visited), str(near_count),
		str(summary["state"]), str(summary["reachable_unvisited"]), str(summary["frontier_available"]),
		STRATEGY_NAMES[incumbent], STRATEGY_NAMES[proposed], STRATEGY_NAMES[incumbent if apply_hold else proposed]])
	# Log the counts at the decision, before the optional boundary close.
	for item in [incumbent_key, proposed_key]:
		var key: String = str(item)
		var bucket: Dictionary = incumbent_evidence if key == incumbent_key else proposed_evidence
		var prior_n: int = int(memory_prior_buckets.get(key, {}).get("valid_samples", 0))
		var current_n: int = int(decision_current_counts[key])
		row.append_array(PackedStringArray([str(prior_n), str(current_n), str(bucket["valid_samples"]),
			"%.6f" % float(bucket["mean"]) if int(bucket["valid_samples"]) > 0 else "", policy_std(bucket)]))
	row.append_array(PackedStringArray(["%.6f" % gain if compared else "", "%.6f" % required_gain if compared else "",
		str(int(compared)), str(int(prefer_incumbent)), reason, str(policy_hold_count) if apply_hold else "",
		str(memory_loaded_runs), str(int(policy_freeze_memory)), str(int(enable_learned_strategy_selection))]))
	policy_decision_csv.store_csv_line(row)
	policy_decision_csv.flush()
	obs_record_decision(summary, incumbent_key, proposed_key, decision_current_counts, row, apply_hold)
	print("[Baseline12.7] 判断 #%d | %.3fs | %s %s | %s → %s | 選択:%s | %s" % [policy_decision_count, grid_elapsed,
		stage, near_bin, STRATEGY_NAMES[incumbent], STRATEGY_NAMES[proposed], STRATEGY_NAMES[incumbent if apply_hold else proposed], reason])
	return not apply_hold


func policy_after_frame() -> void:
	if not policy_running:
		return
	if policy_info.get("active_decision", false) and avoiding:
		policy_finish("SAFETY_RELEASE")
	elif escape_turn_timer > 0.0:
		policy_finish("PHYSICAL_RECOVERY")
	elif frontier_planner.recovery_replan_pending:
		policy_finish("RECOVERY_PENDING")
	elif grid_elapsed - float(policy_info["start_s"]) + 0.000001 >= float(policy_info["duration"]):
		policy_finish("TIME_LIMIT")


func policy_finish(reason: String) -> void:
	if not policy_running:
		return
	var seconds: float = float(context_stats.get("time_s", 0.0))
	var new_cells: int = int(context_stats.get("new_cells", 0))
	var valid: bool = seconds > 0.0 and seconds + 0.000001 >= context_min_sample_seconds
	var decision_id: int = int(policy_info["decision_id"])
	if dec9_states.has(decision_id):
		var quality: Dictionary = dec9_states[decision_id].duplicate()
		quality["planned_s"] = float(policy_info["duration"])
		quality["actual_s"] = seconds
		quality["end_reason"] = reason
		quality["valid_sample"] = valid
		quality["classification"] = quality_class(quality, quality)
		quality["time_fraction"] = clampf(seconds / maxf(0.000001, float(quality["planned_s"])), 0.0, 1.0)
		quality_results[str(decision_id)] = quality
	policy_total_seconds += seconds
	policy_total_new += new_cells
	if valid:
		policy_valid_count += 1
	if policy_hold_csv != null:
		var row: PackedStringArray = PackedStringArray([str(policy_hold_count), str(policy_info["decision_id"]), str(policy_info["episode_id"]) if seconds > 0.0 else "",
			"%.6f" % float(policy_info["start_s"]), "%.6f" % grid_elapsed, reason, str(policy_info["stage"]), str(policy_info["near_bin"]),
			str(policy_info["start_visited"]), str(context_visited_count()), STRATEGY_NAMES[int(policy_info["mode"])],
			STRATEGY_NAMES[int(policy_info["proposal"])], "%.6f" % float(policy_info["duration"]), str(int(valid))])
		for key in STRATEGY_KEYS:
			row.append("%.6f" % float(context_stats.get(key, 0.0)) if key == "time_s" or key == "distance_m" or key == "avoidance_s" else str(int(context_stats.get(key, 0))))
		row.append_array(PackedStringArray([strategy_ratio(float(new_cells), seconds), strategy_ratio(float(new_cells), float(context_stats.get("distance_m", 0.0))),
			strategy_ratio(float(context_stats.get("avoidance_s", 0.0)), seconds), "%.6f" % policy_total_seconds]))
		policy_hold_csv.store_csv_line(row)
		policy_hold_csv.flush()
	obs_add_anchor("HOLD_END", int(policy_info["decision_id"]), policy_hold_count,
		STRATEGY_NAMES[int(policy_info["mode"])], STRATEGY_NAMES[int(policy_info["proposal"])], reason)
	context_close_episode("POLICY_HOLD_" + reason)
	policy_running = false
	policy_info.clear()
	policy_next_allowed_at = grid_elapsed + maxf(10.0, policy_cooldown_seconds)
	trial_next_allowed_at = maxf(trial_next_allowed_at, policy_next_allowed_at)
	print("[Baseline12.7] 活用終了 #%d | %s | %.3fs | 新規:%d | 有効:%s" % [policy_hold_count, reason, seconds, new_cells, str(valid)])


# Baseline 12.8: independent telemetry. Counts are snapshots of existing
# cumulative metrics; overlapping horizons are observations, not rewards.
func obs_initialize(experiment_name: String, mode_label: String, timestamp: String) -> void:
	var state_path: String = "user://policy_state_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	var follow_path: String = "user://policy_followup_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	obs_state_csv = FileAccess.open(state_path, FileAccess.WRITE)
	obs_follow_csv = FileAccess.open(follow_path, FileAccess.WRITE)
	if obs_state_csv == null or obs_follow_csv == null:
		push_warning("[Baseline12.8] 観測CSV作成失敗: 観測のみ無効")
		if obs_state_csv != null:
			obs_state_csv.close()
			obs_state_csv = null
		if obs_follow_csv != null:
			obs_follow_csv.close()
			obs_follow_csv = null
		return
	# First 31 columns are exactly the existing decision row.
	var header: PackedStringArray = PackedStringArray(["decision_id", "elapsed_s", "stage", "near_bin", "visited", "near_unvisited",
		"diagnostic_state", "reachable_unvisited", "frontier_available", "incumbent_mode", "rule_proposal", "executed_choice",
		"incumbent_prior_n", "incumbent_current_n", "incumbent_used_n", "incumbent_mean", "incumbent_std",
		"proposal_prior_n", "proposal_current_n", "proposal_used_n", "proposal_mean", "proposal_std",
		"gain", "required_gain", "compared", "prefer_incumbent", "reason", "hold_id", "memory_loaded_runs", "freeze_memory", "learned_enabled"])
	for key in OBS_MAP_KEYS:
		header.append("map_" + key)
	header.append_array(PackedStringArray(["blocked_edges", "excluded_goals", "deferred_edges", "active_goal", "path_size",
		"recovery_pending", "avoiding", "recent_window_observed_s", "recent_new", "recent_revisits", "recent_goal_stalls",
		"x", "z", "incumbent_prior_valid_runs", "incumbent_prior_environments", "incumbent_used_run_count",
		"proposal_prior_valid_runs", "proposal_prior_environments", "proposal_used_run_count"]))
	obs_state_csv.store_csv_line(header)
	obs_state_csv.flush()
	var follow_header: PackedStringArray = PackedStringArray(["anchor", "decision_id", "hold_id", "incumbent_mode", "rule_proposal", "anchor_reason",
		"start_s", "horizon_s", "end_s", "observed_s", "full_horizon", "end_reason", "start_visited", "end_visited", "end_mode",
		"later_decisions", "later_holds", "later_trials"])
	follow_header.append_array(PackedStringArray(STRATEGY_KEYS))
	follow_header.append_array(PackedStringArray(["new_cells_per_s", "new_cells_per_m", "avoidance_fraction"]))
	for mode_name in STRATEGY_NAMES:
		follow_header.append("seconds_" + mode_name.to_lower())
	obs_follow_csv.store_csv_line(follow_header)
	obs_follow_csv.flush()
	print("[Baseline12.8] 観測CSV: ", ProjectSettings.globalize_path(state_path))
	print("[Baseline12.8] 追跡CSV: ", ProjectSettings.globalize_path(follow_path))


func obs_record_decision(summary: Dictionary, incumbent_key: String, proposed_key: String, decision_current_counts: Dictionary,
		decision_row: PackedStringArray, apply_hold: bool) -> void:
	if obs_state_csv == null or obs_follow_csv == null:
		return
	var row: PackedStringArray = decision_row.duplicate()
	for key in OBS_MAP_KEYS:
		row.append(str(summary.get(key, "")))
	var recent_new: int = 0
	var recent_revisits: int = 0
	for event in grid_events:
		if grid_elapsed - float(event["time"]) <= 30.0:
			if bool(event["is_new"]):
				recent_new += 1
			else:
				recent_revisits += 1
	var recent_stalls: int = 0
	for event_time in context_recent_stalls:
		if grid_elapsed - event_time <= 30.0:
			recent_stalls += 1
	row.append_array(PackedStringArray([str(frontier_planner.edge_blocked_until.size()), str(frontier_planner.goal_excluded_until.size()),
		str(frontier_planner.deferred_edges.size()), str(int(frontier_planner.goal_cell != FrontierPlanner.NO_GOAL)), str(frontier_planner.path.size()),
		str(int(frontier_planner.recovery_replan_pending)), str(int(avoiding)), "%.6f" % minf(grid_elapsed, minf(30.0, grid_window_seconds)),
		str(recent_new), str(recent_revisits), str(recent_stalls), "%.6f" % global_position.x, "%.6f" % global_position.z]))
	for key in [incumbent_key, proposed_key]:
		var prior_runs: int = int(memory_prior_runs_by_bucket.get(key, 0))
		var environments: Dictionary = obs_prior_environments.get(key, {})
		var used_runs: int = prior_runs + int(not policy_freeze_memory and int(decision_current_counts.get(key, 0)) > 0)
		row.append_array(PackedStringArray([str(prior_runs), str(environments.size()), str(used_runs)]))
	obs_state_csv.store_csv_line(row)
	obs_state_csv.flush()
	obs_state_rows += 1
	if dec9_active():
		dec9_record_state(decision_row, recent_new, minf(grid_elapsed, minf(30.0, grid_window_seconds)), summary)
	obs_add_anchor("DECISION", policy_decision_count, policy_hold_count if apply_hold else 0,
		decision_row[9], decision_row[10], decision_row[26])


func obs_snapshot() -> Dictionary:
	var totals: Dictionary = {}
	var mode_seconds: Array[float] = []
	for key in STRATEGY_KEYS:
		totals[key] = 0.0 if key in ["time_s", "distance_m", "avoidance_s"] else 0
	for stats in strategy_totals:
		for key in STRATEGY_KEYS:
			totals[key] += stats[key]
		mode_seconds.append(float(stats["time_s"]))
	return {"time": grid_elapsed, "visited": context_visited_count(), "totals": totals, "mode_seconds": mode_seconds,
		"decisions": policy_decision_count, "holds": policy_hold_count, "trials": trial_count}


func obs_add_anchor(anchor: String, decision_id: int, hold_id: int, incumbent: String, proposal: String, reason: String) -> void:
	if obs_follow_csv == null:
		return
	var snapshot: Dictionary = obs_snapshot()
	for horizon in OBS_HORIZONS:
		obs_pending.append({"anchor": anchor, "decision_id": decision_id, "hold_id": hold_id,
			"incumbent": incumbent, "proposal": proposal, "reason": reason, "horizon": horizon, "start": snapshot})


func obs_update(stop_reason: String = "") -> void:
	if obs_follow_csv == null or obs_pending.is_empty():
		return
	var ending: Dictionary = {}
	var remaining: Array[Dictionary] = []
	for item in obs_pending:
		var start: Dictionary = item["start"]
		var full: bool = grid_elapsed - float(start["time"]) + 0.000001 >= float(item["horizon"])
		if not full and stop_reason.is_empty():
			remaining.append(item)
			continue
		if ending.is_empty():
			ending = obs_snapshot()
		obs_write_followup(item, ending, full, "HORIZON" if full else stop_reason)
	obs_pending = remaining


func obs_write_followup(item: Dictionary, ending: Dictionary, full: bool, reason: String) -> void:
	var start: Dictionary = item["start"]
	var elapsed: float = float(ending["time"]) - float(start["time"])
	var row: PackedStringArray = PackedStringArray([str(item["anchor"]), str(item["decision_id"]), str(item["hold_id"]), str(item["incumbent"]),
		str(item["proposal"]), str(item["reason"]), "%.6f" % float(start["time"]), str(item["horizon"]), "%.6f" % float(ending["time"]),
		"%.6f" % elapsed, str(int(full)), reason, str(start["visited"]), str(ending["visited"]), hybrid_mode_name(),
		str(int(ending["decisions"]) - int(start["decisions"])), str(int(ending["holds"]) - int(start["holds"])), str(int(ending["trials"]) - int(start["trials"]))])
	var differences: Dictionary = {}
	for key in STRATEGY_KEYS:
		differences[key] = ending["totals"][key] - start["totals"][key]
		row.append("%.6f" % float(differences[key]) if key in ["time_s", "distance_m", "avoidance_s"] else str(int(differences[key])))
	var new_cells: float = float(differences["new_cells"])
	row.append_array(PackedStringArray([strategy_ratio(new_cells, elapsed), strategy_ratio(new_cells, float(differences["distance_m"])),
		strategy_ratio(float(differences["avoidance_s"]), elapsed)]))
	for mode_id in range(STRATEGY_NAMES.size()):
		row.append("%.6f" % (float(ending["mode_seconds"][mode_id]) - float(start["mode_seconds"][mode_id])))
	obs_follow_csv.store_csv_line(row)
	obs_follow_csv.flush()
	obs_follow_rows += 1
	if dec9_active():
		dec9_record_outcome(item, differences, elapsed, full, ending)
	if full:
		obs_complete_rows += 1


# ===== Baseline 12.9: observed transition outcomes, no policy feedback =====
func dec9_active() -> bool:
	return policy_experiment_active and enable_policy_observation and enable_decision_memory


func dec9_progress(recent_new: int, observed: float) -> String:
	if observed + 0.000001 < 30.0:
		return "WARMUP"
	if recent_new == 0:
		return "STAGNANT"
	return "LOW_PROGRESS" if recent_new <= 2 else "PROGRESSING"


func dec9_key(state: Dictionary, horizon: int, action: String) -> String:
	return "%s|%s|%s|%s>%s|%d|%s" % [state["stage"], state["near"], state["progress"], state["incumbent"], state["proposal"], horizon, action]


func dec9_initialize(experiment_name: String, mode_label: String, timestamp: String) -> void:
	var path: String = "user://decision_shadow_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp]
	dec9_csv = FileAccess.open(path, FileAccess.WRITE)
	if dec9_csv == null:
		push_warning("[Baseline12.9] decision shadow CSV open failed")
		return
	dec9_csv.store_csv_line(PackedStringArray(["decision_id", "elapsed_s", "stage", "near_bin", "progress", "incumbent", "proposal", "executed_action", "legacy_reason", "horizon_s", "loaded_runs", "keep_samples", "keep_runs", "keep_environments", "keep_mean_cells", "keep_run_std", "switch_samples", "switch_runs", "switch_environments", "switch_mean_cells", "switch_run_std", "keep_minus_switch", "required_gap", "shadow_action", "reason"]))
	dec9_csv.flush()
	quality_csv = FileAccess.open("user://decision_quality_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp], FileAccess.WRITE)
	if quality_csv != null:
		quality_csv.store_csv_line(PackedStringArray(["decision_id", "elapsed_s", "context_key", "raw_keep_runs", "complete_keep_runs", "switch_outcome_runs", "same_env_safety_runs", "retry_blocked", "quality_enabled", "executed_action", "reason"]))
		quality_csv.flush()
	for folder in [DEC12_DIRECTORY, DEC9_DIRECTORY, DEC11_DIRECTORY]:
		var directory: DirAccess = DirAccess.open(folder)
		if directory == null:
			continue
		var names: PackedStringArray = directory.get_files()
		names.sort()
		for filename in names:
			if filename.begins_with("run_") and filename.ends_with(".json"):
				dec9_load_run(folder.path_join(filename), filename)
	decision_trial_csv = FileAccess.open("user://decision_trials_%s_%s_%s.csv" % [experiment_name, mode_label, timestamp], FileAccess.WRITE)
	if decision_trial_csv != null:
		decision_trial_csv.store_csv_line(PackedStringArray(["trial_id", "decision_id", "elapsed_s", "context_key", "keep_runs", "switch_runs", "action_reason"]))
		decision_trial_csv.flush()
	print("[Baseline12.9] Decision memory loaded: ", dec9_loaded_ids.size(), " runs (shadow only)")


func dec9_load_run(path: String, filename: String) -> void:
	var file: FileAccess = FileAccess.open(path, FileAccess.READ)
	if file == null:
		return
	if file.get_length() > 4194304:
		file.close()
		return
	var parsed: Variant = JSON.parse_string(file.get_as_text())
	file.close()
	if not parsed is Dictionary:
		return
	var data: Dictionary = parsed
	if data.get("decision_schema", "") != DEC9_SCHEMA or data.get("settings", "") != memory_settings or data.get("selection_policy", "") != POLICY_NAME:
		return
	if data.get("completion_reason", "") not in ["LOW_PROGRESS_AND_NO_MAP_TARGETS", "LOW_PROGRESS_WITH_DEFERRED"]:
		return
	var run_id: String = str(data.get("run_id", ""))
	var environment: String = str(data.get("environment", ""))
	if run_id.is_empty() or environment.is_empty() or filename != "run_" + run_id + ".json" or dec9_loaded_ids.has(run_id) or run_id == memory_run_id:
		return
	if memory_same_environment_only and environment != memory_environment:
		return
	# Both actions must be compared under matching base settings and a frozen
	# strategy-memory snapshot. learned_enabled is the experimental treatment.
	var old_config: Variant = JSON.parse_string(str(data.get("policy_settings", "")))
	var new_config: Variant = JSON.parse_string(policy_settings_signature())
	if not old_config is Dictionary or not new_config is Dictionary or not policy_freeze_memory:
		return
	old_config.erase("learned_enabled")
	new_config.erase("learned_enabled")
	if old_config != new_config:
		return
	var old_ids: Variant = data.get("prior_run_ids", [])
	var new_ids: Array = memory_loaded_ids.keys()
	new_ids.sort()
	if not old_ids is Array or old_ids != new_ids:
		return
	var records: Variant = data.get("decision_observations")
	if not records is Array or records.size() > 10000:
		return
	var local_buckets: Dictionary = {}
	var qualified_buckets: Dictionary = {}
	var safety_keys: Dictionary = {}
	var quality_data: Variant = data.get("decision_quality", {}) if data.get("quality_schema", "") == "hold_quality_v1" else {}
	if not quality_data is Dictionary:
		quality_data = {}
	var seen: Dictionary = {}
	for item in records:
		if not item is Dictionary:
			return
		var r: Dictionary = item
		if not dec9_valid_record(r):
			return
		var unique: String = "%s|%s" % [str(int(r["decision_id"])), str(int(r["horizon"]))]
		if seen.has(unique):
			return
		seen[unique] = true
		var key: String = dec9_key(r, int(r["horizon"]), str(r["action"]))
		if not local_buckets.has(key):
			local_buckets[key] = {"sum": 0.0, "n": 0}
		local_buckets[key]["sum"] += float(r["new_cells"])
		local_buckets[key]["n"] += 1
		var quality: Variant = quality_data.get(str(int(r["decision_id"])), {})
		var classification: String = quality_class(quality, r)
		if r["action"] == "SWITCH" or classification == "COMPLETE":
			if not qualified_buckets.has(key):
				qualified_buckets[key] = {"sum": 0.0, "n": 0}
			qualified_buckets[key]["sum"] += float(r["new_cells"])
			qualified_buckets[key]["n"] += 1
	# Safety experience is independent of whether a follow-up horizon completed.
	for id in quality_data:
		var item: Variant = quality_data[id]
		if item is Dictionary and quality_context_valid(item) and quality_class(item, item) == "SAFETY_INTERRUPTED":
			safety_keys[dec9_key(item, 30, "KEEP")] = true
	for key in safety_keys:
		var env_key: String = key + "|" + environment
		quality_safety[env_key] = int(quality_safety.get(env_key, 0)) + 1
	quality_merge(quality_prior, qualified_buckets, environment)
	quality_merge(dec9_prior, local_buckets, environment)
	dec9_loaded_ids[run_id] = true


func quality_merge(target: Dictionary, local_buckets: Dictionary, environment: String) -> void:
	# Equal weight per run, not per overlapping observation.
	for key in local_buckets:
		if not target.has(key):
			target[key] = {"samples": 0, "runs": 0, "mean": 0.0, "m2": 0.0, "environments": {}}
		var bucket: Dictionary = target[key]
		var n: int = int(local_buckets[key]["n"])
		var value: float = float(local_buckets[key]["sum"]) / float(n)
		bucket["samples"] += n
		bucket["runs"] += 1
		var delta: float = value - float(bucket["mean"])
		bucket["mean"] += delta / float(bucket["runs"])
		bucket["m2"] += delta * (value - float(bucket["mean"]))
		bucket["environments"][environment] = true


func quality_context_valid(r: Dictionary) -> bool:
	return r.get("stage", "") in CONTEXT_STAGES and r.get("near", "") in CONTEXT_NEAR and r.get("progress", "") in ["STAGNANT", "LOW_PROGRESS", "PROGRESSING"] and r.get("incumbent", "") in STRATEGY_NAMES and r.get("proposal", "") in STRATEGY_NAMES and r["incumbent"] != r["proposal"] and r.get("action", "") == "KEEP" and r.get("reason", "") in ["ACTIVE_DECISION_KEEP", "RETAIN_BY_EXPERIENCE"] and memory_number_valid(r.get("decision_id"), true)


func quality_class(item: Variant, state: Dictionary) -> String:
	if not item is Dictionary or item.is_empty():
		return "UNKNOWN"
	if not quality_context_valid(item):
		return "INVALID"
	for field in ["decision_id", "stage", "near", "progress", "incumbent", "proposal", "action", "reason"]:
		if item.get(field) != state.get(field):
			return "INVALID"
	if not memory_number_valid(item.get("actual_s")) or not memory_number_valid(item.get("planned_s")) or float(item["planned_s"]) <= 0.0 or float(item["actual_s"]) > float(item["planned_s"]) + 0.05 or not item.get("valid_sample") is bool:
		return "INVALID"
	if item.get("end_reason", "") in ["SAFETY_RELEASE", "PHYSICAL_RECOVERY", "RECOVERY_PENDING", "WATCHDOG_RECOVERY", "WATCHDOG_STOP"]:
		return "SAFETY_INTERRUPTED"
	if item.get("end_reason", "") == "TIME_LIMIT" and item["valid_sample"] and float(item["actual_s"]) + 0.05 >= float(item["planned_s"]):
		return "COMPLETE"
	return "PARTIAL"


func quality_evidence(key: String) -> Dictionary:
	return quality_prior.get(key, {}) if enable_experience_quality else dec9_prior.get(key, {})


func quality_safety_runs(key: String, environment: String) -> int:
	return int(quality_safety.get(key + "|" + environment, 0))


func dec9_valid_record(r: Dictionary) -> bool:
	if r.get("stage", "") not in CONTEXT_STAGES or r.get("near", "") not in CONTEXT_NEAR or r.get("progress", "") not in ["STAGNANT", "LOW_PROGRESS", "PROGRESSING"]:
		return false
	if r.get("incumbent", "") not in STRATEGY_NAMES or r.get("proposal", "") not in STRATEGY_NAMES or r["incumbent"] == r["proposal"]:
		return false
	if r.get("action", "") not in ["KEEP", "SWITCH"] or r.get("reason", "") not in DEC9_REASONS:
		return false
	if (r["action"] == "KEEP") != (r["reason"] in ["RETAIN_BY_EXPERIENCE", "ACTIVE_DECISION_KEEP"]):
		return false
	for key in ["decision_id", "horizon", "new_cells", "later_decisions", "later_holds", "later_trials"]:
		if not memory_number_valid(r.get(key), true):
			return false
	if int(r["decision_id"]) < 1 or int(r["horizon"]) not in OBS_HORIZONS or int(r["new_cells"]) > 400:
		return false
	if not memory_number_valid(r.get("observed_s")) or absf(float(r["observed_s"]) - float(r["horizon"])) > 0.05:
		return false
	return true


func dec9_record_state(row: PackedStringArray, recent_new: int, observed: float, summary: Dictionary) -> void:
	if dec9_csv == null:
		return
	var state: Dictionary = {"decision_id": int(row[0]), "stage": row[2], "near": row[3], "progress": dec9_progress(recent_new, observed),
		"incumbent": row[9], "proposal": row[10], "action": "KEEP" if row[11] == row[9] else "SWITCH", "reason": row[26],
		"recent_new": recent_new, "reachable_unvisited": int(summary.get("reachable_unvisited", 0)),
		"blocked_edges": frontier_planner.edge_blocked_until.size(), "excluded_goals": frontier_planner.goal_excluded_until.size()}
	dec9_states[int(row[0])] = state
	for horizon in OBS_HORIZONS:
		dec9_shadow(state, horizon)


func dec9_std(bucket: Dictionary) -> float:
	var n: int = int(bucket.get("runs", 0))
	return sqrt(maxf(0.0, float(bucket.get("m2", 0.0)) / float(n - 1))) if n >= 2 else 0.0


func dec9_shadow(state: Dictionary, horizon: int) -> void:
	var keep: Dictionary = quality_evidence(dec9_key(state, horizon, "KEEP"))
	var switch_bucket: Dictionary = quality_evidence(dec9_key(state, horizon, "SWITCH"))
	if horizon == 30 and quality_csv != null:
		var key: String = dec9_key(state, 30, "KEEP")
		var raw: int = int(dec9_prior.get(key, {}).get("runs", 0))
		var complete: int = int(quality_prior.get(key, {}).get("runs", 0))
		var switched: int = int(quality_prior.get(dec9_key(state, 30, "SWITCH"), {}).get("runs", 0))
		var safety: int = quality_safety_runs(key, memory_environment)
		quality_csv.store_csv_line(PackedStringArray([str(state["decision_id"]), "%.6f" % grid_elapsed, key, str(raw), str(complete), str(switched), str(safety), str(int(enable_experience_quality and complete < switched and complete < decision_trial_target_runs and safety >= quality_max_safety_runs_per_environment)), str(int(enable_experience_quality)), str(state["action"]), str(state["reason"])]))
		quality_csv.flush()
	var row: PackedStringArray = PackedStringArray([str(state["decision_id"]), "%.6f" % grid_elapsed, str(state["stage"]), str(state["near"]), str(state["progress"]), str(state["incumbent"]), str(state["proposal"]), str(state["action"]), str(state["reason"]), str(horizon), str(dec9_loaded_ids.size())])
	for bucket in [keep, switch_bucket]:
		var n: int = int(bucket.get("runs", 0))
		var environments: Dictionary = bucket.get("environments", {})
		row.append_array(PackedStringArray([str(bucket.get("samples", 0)), str(n), str(environments.size()), "%.6f" % float(bucket["mean"]) if n > 0 else "", "%.6f" % dec9_std(bucket) if n >= 2 else ""]))
	var kn: int = int(keep.get("runs", 0))
	var sn: int = int(switch_bucket.get("runs", 0))
	var ke: Dictionary = keep.get("environments", {})
	var se: Dictionary = switch_bucket.get("environments", {})
	var gap: float = float(keep.get("mean", 0.0)) - float(switch_bucket.get("mean", 0.0))
	var required: float = 0.0
	var recommendation: String = "LEGACY"
	var reason: String = "INSUFFICIENT_RUNS"
	if state["reason"] not in DEC9_REASONS or state["progress"] == "WARMUP":
		reason = "CONSTRAINED_OR_WARMUP"
	elif kn >= maxi(2, decision_min_runs) and sn >= maxi(2, decision_min_runs):
		if ke.size() < maxi(1, decision_min_environments) or se.size() < maxi(1, decision_min_environments):
			reason = "INSUFFICIENT_ENVIRONMENTS"
		else:
			# Conservative descriptive screen, not a confidence interval or test.
			required = maxf(decision_min_gain_cells, sqrt(pow(dec9_std(keep), 2.0) / float(kn) + pow(dec9_std(switch_bucket), 2.0) / float(sn)))
			reason = "GAP_TOO_SMALL"
			if absf(gap) > required:
				recommendation = "KEEP" if gap > 0.0 else "SWITCH"
				reason = "DESCRIPTIVE_PREFERENCE"
				dec9_recommendations += 1
	row.append_array(PackedStringArray(["%.6f" % gap if kn > 0 and sn > 0 else "", "%.6f" % required if reason in ["GAP_TOO_SMALL", "DESCRIPTIVE_PREFERENCE"] else "", recommendation, reason]))
	dec9_csv.store_csv_line(row)
	dec9_csv.flush()
	dec9_rows += 1


func dec9_record_outcome(item: Dictionary, differences: Dictionary, elapsed: float, full: bool, ending: Dictionary) -> void:
	# HOLD_END is descriptive only: never duplicate it as a decision reward.
	if not full or item["anchor"] != "DECISION" or not dec9_states.has(int(item["decision_id"])):
		return
	var state: Dictionary = dec9_states[int(item["decision_id"])].duplicate()
	var start: Dictionary = item["start"]
	state["horizon"] = int(item["horizon"])
	state["observed_s"] = elapsed
	state["new_cells"] = int(differences["new_cells"])
	state["later_decisions"] = int(ending["decisions"]) - int(start["decisions"])
	state["later_holds"] = int(ending["holds"]) - int(start["holds"])
	state["later_trials"] = int(ending["trials"]) - int(start["trials"])
	if dec9_valid_record(state):
		dec9_records.append(state)


# Independent monitor: never overrides the existing forward safety checks.
func wd_reset_window() -> void:
	wd_time = 0.0
	wd_avoid = 0.0
	wd_extent = 0.0
	wd_origin = global_position


func wd_tick(delta: float, safety_frame: bool) -> void:
	if not enable_avoidance_watchdog or not enable_hybrid_navigation or wd_stopped:
		return
	wd_time += delta
	if safety_frame:
		wd_avoid += delta
	var offset: Vector3 = global_position - wd_origin
	offset.y = 0.0
	wd_extent = maxf(wd_extent, offset.length())
	if wd_time < maxf(1.0, watchdog_window_seconds):
		return
	var fraction: float = wd_avoid / wd_time
	var stalled: bool = fraction >= watchdog_min_avoidance_fraction and wd_extent <= watchdog_max_displacement
	if not stalled:
		# Only meaningful displacement clears the retry budget.
		if wd_extent > maxf(0.5, watchdog_max_displacement):
			wd_attempts = 0
		wd_reset_window()
		return
	wd_used = true
	# Do not train on a run whose behaviour was changed by this watchdog.
	memory_interrupted = true
	var summary: Dictionary = frontier_planner.build_exploration_diagnostics()["summary"]
	var gate: String = completion_gate(summary)
	var event: Dictionary = {"elapsed_s": grid_elapsed, "avoidance_fraction": fraction,
		"max_displacement_m": wd_extent, "attempt": wd_attempts,
		"completion_gate": gate, "position": [global_position.x, global_position.y, global_position.z],
		"front_m": get_shape_front_distance(front_shape_sensor) if use_shape_cast else get_sensor_distance(front_sensor),
		"left_m": get_sensor_distance(left_sensor), "right_m": get_sensor_distance(right_sensor),
		"ground_detected": ground_sensor.is_colliding(), "previous_direction": avoid_direction}
	if wd_attempts >= maxi(0, watchdog_max_attempts):
		# A map gate alone is NOT the full low-progress completion proof.
		# Stop separately; never label a watchdog abort as COMPLETE.
		event["action"] = "SAFE_STOP"
		wd_events.append(event)
		wd_stopped = true
		velocity = Vector3.ZERO
		if policy_running:
			policy_finish("WATCHDOG_STOP")
		if trial_running:
			trial_finish("WATCHDOG_STOP")
		if context_evaluation_active:
			context_close_episode("WATCHDOG_STOP")
		obs_update("WATCHDOG_STOP")
		print_grid_report()
		wd_save("SAFE_STOP")
		print("[Baseline12.10] SAFE_STOP | gate: ", gate)
		return
	wd_attempts += 1
	if policy_running:
		policy_finish("WATCHDOG_RECOVERY")
	if trial_running:
		trial_finish("WATCHDOG_RECOVERY")
	# First try the clearer side, then alternate from the previous attempt.
	var direction: float = 1.0 if float(event["left_m"]) >= float(event["right_m"]) else -1.0
	if wd_attempts > 1:
		direction = -float(wd_events.back().get("direction", direction))
	avoiding = true
	avoid_direction = direction
	clear_time = 0.0
	escape_turn_timer = maxf(0.1, watchdog_turn_seconds)
	guidance_turning = false
	frontier_planner.pause_navigation_for_avoidance()
	event["action"] = "RECOVERY_TURN"
	event["direction"] = direction
	event["attempt"] = wd_attempts
	wd_events.append(event)
	wd_save("RECOVERY_IN_PROGRESS")
	print("[Baseline12.10] RECOVERY_TURN #", wd_attempts, " | gate: ", gate)
	wd_reset_window()


func wd_save(status: String) -> void:
	if wd_path.is_empty():
		return
	var data: Dictionary = {"schema": "avoidance_watchdog_v1", "status": status,
		"environment": get_experiment_name(), "elapsed_s": grid_elapsed,
		"normal_completion": hybrid_mode == 3, "learning_excluded": true,
		"events": wd_events, "diagnostics": frontier_planner.build_exploration_diagnostics()["summary"]}
	var file: FileAccess = FileAccess.open(wd_path, FileAccess.WRITE)
	if file == null:
		push_warning("[Baseline12.10] watchdog report write failed")
		return
	file.store_string(JSON.stringify(data, "\t"))
	file.flush()
	file.close()
