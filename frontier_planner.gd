extends Node
class_name FrontierPlanner

# Baseline 05: 2D occupancy map + frontier goals + AStarGrid2D
# Map coordinates share the same 1m grid as robot.gd (x,z -> Vector2i).
# 0 = unknown (not stored), 1 = known free, 2 = occupied.
const UNKNOWN: int = 0
const FREE: int = 1
const OCCUPIED: int = 2
const NO_GOAL: Vector2i = Vector2i(999, 999)
const CARDINAL: Array[Vector2i] = [
	Vector2i(1, 0), Vector2i(-1, 0),
	Vector2i(0, 1), Vector2i(0, -1)
]

@export var scan_interval: float = 0.5
@export var scan_range: float = 4.5
@export_range(8, 72, 1) var scan_ray_count: int = 24
@export var scan_height: float = 0.25
@export var scan_step: float = 0.25
@export var plan_interval: float = 1.5
@export var map_cell_size: float = 1.0
@export var floor_half_extent: float = 10.0
@export var robot_clearance: float = 0.75
@export var waypoint_arrival_radius: float = 0.30

@onready var robot: CharacterBody3D = get_parent() as CharacterBody3D

var occupancy: Dictionary = {}
var scan_timer: float = 0.0
var plan_timer: float = 0.0
var last_path_cell: Vector2i = NO_GOAL
var goal_cell: Vector2i = NO_GOAL
var goal_is_frontier: bool = false
var path: Array[Vector2i] = []
var goals_selected: int = 0
var replans: int = 0
var fallback_frames: int = 0
var known_free_count: int = 0
var known_occupied_count: int = 0
var frontier_count: int = 0

# Baseline 07: progress feedback (goal exclusion, not occupancy).
@export var recovery_window_seconds: float = 5.0
@export var recovery_min_movement: float = 0.1
@export var recovery_exclusion_seconds: float = 30.0
# Baseline 08: remember goal failures within a single run.
@export var enable_failure_memory: bool = true
@export var recovery_max_exclusion_seconds: float = 240.0
var goal_failure_counts: Dictionary = {}
var repeated_goal_failures: int = 0
var recovery_clock: float = 0.0
var recovery_goal: Vector2i = NO_GOAL
var recovery_elapsed: float = 0.0
var recovery_distance: float = 0.0
var goal_excluded_until: Dictionary = {}
var goal_recoveries: int = 0
var recovery_replan_pending: bool = false

# Baseline 09: directed transitions, not occupied cells.
@export var enable_edge_memory: bool = true
@export var edge_failure_penalty: float = 8.0
@export var edge_max_penalty: float = 48.0
# Baseline 09.1: limit accepted recovery reroutes per active goal.
# -1 reproduces Baseline 09; 0 disables recovery reroutes.
@export_range(-1, 20, 1) var edge_max_reroutes_per_goal: int = 2
var goal_reroute_attempts: int = 0
var edge_retry_limit_hits: int = 0
const NO_EDGE: Vector4i = Vector4i(999, 999, 999, 999)
var edge_failure_counts: Dictionary = {}
var edge_failures: int = 0
var repeated_edge_failures: int = 0
var edge_reroutes: int = 0
var edge_fallback_exclusions: int = 0
var last_attempt_edge: Vector4i = NO_EDGE
var last_attempt_goal: Vector2i = NO_GOAL
var pending_failed_edge: Vector4i = NO_EDGE
var pending_exclusion_seconds: float = 0.0

# Baseline 09.2: temporarily remove a directed transition from planned paths.
# This is not a physical wall and does not change occupancy or safety control.
@export var enable_edge_blocking: bool = true
@export_range(1.0, 600.0, 1.0) var edge_block_seconds: float = 60.0
var edge_blocked_until: Dictionary = {}
var edge_block_events: int = 0
var edge_block_expirations: int = 0
var use_directed_graph: bool = false

# Baseline 12: adapt directed edge cooldown from consecutive failures.
# Successful planned crossings reset the streak, never cancel an active block.
@export var enable_adaptive_edge_blocking: bool = true
@export_range(1.0, 600.0, 1.0) var adaptive_edge_block_max_seconds: float = 240.0
var adaptive_edge_failure_streaks: Dictionary = {}
var adaptive_edge_last_block_seconds: Dictionary = {}
var adaptive_edge_block_events: int = 0
var adaptive_edge_extended_blocks: int = 0
var adaptive_edge_success_resets: int = 0
var adaptive_edge_last_duration: float = 0.0
var adaptive_edge_peak_duration: float = 0.0

# Baseline 12.1: mission-scoped directed edge deferral, not occupancy.
@export var enable_edge_deferral: bool = true
@export_range(2, 20, 1) var edge_deferral_failure_limit: int = 4
var deferred_edges: Dictionary = {}
var edge_deferral_events: int = 0
var edge_deferral_releases: int = 0

# Baseline 10: observe actual crossings independently of navigation costs.
@export var enable_success_memory: bool = true
var edge_success_counts: Dictionary = {}
var edge_planned_success_counts: Dictionary = {}
var edge_success_after_failure_counts: Dictionary = {}
var edge_successes: int = 0
var edge_planned_successes: int = 0
var edge_successes_after_failure: int = 0
var edge_noncardinal_skips: int = 0

# Baseline 10.1: only planned crossings AFTER a recorded failure earn credit.
# Cumulative credit is independent of raw failure counts and temporary blocks.
@export var enable_success_cost_recovery: bool = true
@export_range(0.0, 48.0, 0.5) var edge_success_recovery_credit: float = 4.0
var edge_planned_success_after_failure_counts: Dictionary = {}
var edge_planned_successes_after_failure: int = 0
var edge_cost_recovery_events: int = 0
var edge_cost_recovered_edges: Dictionary = {}

# Baseline 11: read-only exploration diagnosis, never used for control.
@export var enable_exploration_diagnostics: bool = true

class ExperienceGrid:
	extends AStarGrid2D
	var failures: Dictionary = {}
	var planned_successes_after_failure: Dictionary = {}
	var recovery_credit: float = 0.0
	var penalty: float = 8.0
	var cap: float = 48.0

	func _compute_cost(from_id: Vector2i, to_id: Vector2i) -> float:
		var key: Vector4i = Vector4i(from_id.x, from_id.y, to_id.x, to_id.y)
		var effective_penalty: float = maxf(0.0, float(failures.get(key, 0)) * penalty - float(planned_successes_after_failure.get(key, 0)) * recovery_credit)
		return 1.0 + minf(effective_penalty, cap)

# AStarGrid2D cannot disconnect an individual directed neighbor pair.
# Use a directed graph only while temporary blocks exist; otherwise preserve
# the original 09.1 grid search (including its tie-breaking behavior).
class DirectedExperienceGraph:
	extends AStar2D
	var failures: Dictionary = {}
	var planned_successes_after_failure: Dictionary = {}
	var recovery_credit: float = 0.0
	var penalty: float = 8.0
	var cap: float = 48.0

	func _compute_cost(from_id: int, to_id: int) -> float:
		var a: Vector2i = Vector2i(get_point_position(from_id))
		var b: Vector2i = Vector2i(get_point_position(to_id))
		var key: Vector4i = Vector4i(a.x, a.y, b.x, b.y)
		var effective_penalty: float = maxf(0.0, float(failures.get(key, 0)) * penalty - float(planned_successes_after_failure.get(key, 0)) * recovery_credit)
		return 1.0 + minf(effective_penalty, cap)

	func _estimate_cost(from_id: int, to_id: int) -> float:
		var d: Vector2 = get_point_position(to_id) - get_point_position(from_id)
		return absf(d.x) + absf(d.y)

var directed_graph: DirectedExperienceGraph = DirectedExperienceGraph.new()
var astar: AStarGrid2D = AStarGrid2D.new()
var experience_grid: ExperienceGrid = ExperienceGrid.new()


func _ready() -> void:
	if enable_edge_memory:
		experience_grid.failures = edge_failure_counts
		experience_grid.penalty = maxf(edge_failure_penalty, 0.0)
		experience_grid.cap = maxf(edge_max_penalty, 0.0)
		astar = experience_grid
		directed_graph.failures = edge_failure_counts
		directed_graph.penalty = experience_grid.penalty
		directed_graph.cap = experience_grid.cap
		# Both search engines use the same live dictionaries and credit.
		experience_grid.planned_successes_after_failure = edge_planned_success_after_failure_counts
		directed_graph.planned_successes_after_failure = edge_planned_success_after_failure_counts
		var credit: float = maxf(edge_success_recovery_credit, 0.0) if is_success_cost_recovery_active() else 0.0
		experience_grid.recovery_credit = credit
		directed_graph.recovery_credit = credit
	astar.jumping_enabled = false
	astar.region = Rect2i(-10, -10, 20, 20)
	astar.cell_size = Vector2.ONE
	astar.diagonal_mode = AStarGrid2D.DIAGONAL_MODE_NEVER
	astar.update()


func reset_navigation() -> void:
	# Full navigation reset; avoidance uses pause_navigation_for_avoidance().
	goal_reroute_attempts = 0
	recovery_replan_pending = false
	pending_failed_edge = NO_EDGE
	pending_exclusion_seconds = 0.0
	last_attempt_edge = NO_EDGE
	last_attempt_goal = NO_GOAL
	reset_goal_recovery_monitor()
	goal_cell = NO_GOAL
	path.clear()
	plan_timer = 0.0
	last_path_cell = NO_GOAL


func observe(delta: float) -> void:
	if robot == null:
		return
	scan_timer -= delta
	if scan_timer <= 0.0:
		scan_timer = maxf(scan_interval, 0.1)
		scan_environment()


func tick(delta: float) -> Vector2:
	# Returns Vector2(forward_input, turn_input); Robot keeps final authority.
	if robot == null:
		return Vector2(1.0, 0.0)

	var current: Vector2i = world_to_cell(robot.global_position)
	if is_inside_floor(current):
		occupancy[current] = FREE

	plan_timer -= delta
	var needs_plan: bool = plan_timer <= 0.0
	if goal_cell != NO_GOAL and (not is_navigable(goal_cell)):
		needs_plan = true
	if current != last_path_cell:
		needs_plan = true
	if needs_plan:
		select_plan(current)

	if path.size() < 2:
		last_attempt_edge = NO_EDGE
		last_attempt_goal = NO_GOAL
		# No reachable known-free frontier: fall back to baseline obstacle avoidance.
		fallback_frames += 1
		return Vector2(1.0, 0.0)

	var waypoint: Vector3 = cell_to_world(path[1])
	var delta_position: Vector3 = waypoint - robot.global_position
	delta_position.y = 0.0
	var distance: float = delta_position.length()
	if distance <= waypoint_arrival_radius:
		select_plan(current)
		if path.size() < 2:
			last_attempt_edge = NO_EDGE
			last_attempt_goal = NO_GOAL
			return Vector2.ZERO
		waypoint = cell_to_world(path[1])
		delta_position = waypoint - robot.global_position
		delta_position.y = 0.0
		distance = delta_position.length()

	# Retain the intended transition even when safety avoidance clears path.
	if enable_edge_memory:
		last_attempt_edge = NO_EDGE
		last_attempt_goal = NO_GOAL
		if path[0] == current and is_cardinal_edge(current, path[1]):
			last_attempt_edge = make_edge(current, path[1])
			last_attempt_goal = goal_cell

	if distance < 0.01:
		return Vector2.ZERO

	var desired: Vector3 = delta_position.normalized()
	var forward: Vector3 = -robot.global_transform.basis.z
	forward.y = 0.0
	forward = forward.normalized()
	var heading_error: float = atan2(forward.cross(desired).y, forward.dot(desired))

	if absf(heading_error) > deg_to_rad(13.0):
		var turn_step: float = maxf(0.0001, float(robot.get("turn_speed")) * delta)
		return Vector2(0.0, clampf(heading_error / turn_step, -1.0, 1.0))

	# Slow down approaching a waypoint and steer gently while advancing.
	var forward_input: float = clampf(distance / 1.25, 0.18, 1.0)
	var steering: float = clampf(heading_error / 0.7, -0.4, 0.4)
	return Vector2(forward_input, steering)


func scan_environment() -> void:
	# Simulated planar lidar: observe only collision Layer 2 (obstacles).
	# The floor bounds are known a priori for this 20m test arena.
	var space: PhysicsDirectSpaceState3D = robot.get_world_3d().direct_space_state
	var origin: Vector3 = robot.global_position + Vector3.UP * scan_height
	var excluded: Array[RID] = [robot.get_rid()]
	var forward: Vector3 = -robot.global_transform.basis.z
	forward.y = 0.0
	forward = forward.normalized()
	for index in range(maxi(scan_ray_count, 8)):
		var angle: float = TAU * float(index) / float(maxi(scan_ray_count, 8))
		var direction: Vector3 = forward.rotated(Vector3.UP, angle)
		var target: Vector3 = origin + direction * scan_range
		var query: PhysicsRayQueryParameters3D = PhysicsRayQueryParameters3D.create(
			origin, target, 2, excluded
		)
		var hit: Dictionary = space.intersect_ray(query)
		var reachable_distance: float = scan_range
		if not hit.is_empty():
			var hit_position: Vector3 = hit["position"]
			reachable_distance = origin.distance_to(hit_position)
			var blocked_cell: Vector2i = world_to_cell(hit_position)
			if is_inside_floor(blocked_cell):
				occupancy[blocked_cell] = OCCUPIED

		# Avoid marking the obstacle surface itself as a free cell.
		var free_limit: float = maxf(0.0, reachable_distance - 0.30)
		var length_along: float = 0.0
		while length_along < free_limit:
			var sampled: Vector2i = world_to_cell(origin + direction * length_along)
			if is_inside_floor(sampled):
				if int(occupancy.get(sampled, UNKNOWN)) == UNKNOWN:
					occupancy[sampled] = FREE
			length_along += maxf(scan_step, 0.1)

	var robot_cell: Vector2i = world_to_cell(robot.global_position)
	if is_inside_floor(robot_cell):
		occupancy[robot_cell] = FREE

	known_free_count = 0
	known_occupied_count = 0
	for cell_key in occupancy.keys():
		var state: int = int(occupancy[cell_key])
		if state == FREE:
			known_free_count += 1
		elif state == OCCUPIED:
			known_occupied_count += 1


func select_plan(current: Vector2i) -> void:
	recovery_replan_pending = false
	plan_timer = maxf(plan_interval, 0.2)
	last_path_cell = current
	replans += 1
	if not is_inside_floor(current):
		reset_navigation()
		return

	# Unknown, occupied, obstacle-adjacent, and unsafe edge cells are solid.
	# Rebuild AFTER mapping, since astar.update() clears all solid flags.
	astar.update()
	for x in range(-10, 10):
		for z in range(-10, 10):
			var cell: Vector2i = Vector2i(x, z)
			astar.set_point_solid(cell, not is_navigable(cell))
	astar.set_point_solid(current, false)
	use_directed_graph = enable_edge_memory and enable_edge_blocking and (not edge_blocked_until.is_empty() or (is_edge_deferral_active() and not deferred_edges.is_empty()))
	if use_directed_graph:
		rebuild_directed_graph()

	# A stalled transition was penalized. Try a different route to the same
	# goal first. If the weighted best path still uses the failed transition,
	# fall back to Baseline 08's temporary goal exclusion.
	if enable_edge_memory and pending_failed_edge != NO_EDGE:
		var failed_edge: Vector4i = pending_failed_edge
		var exclusion_seconds: float = pending_exclusion_seconds
		pending_failed_edge = NO_EDGE
		pending_exclusion_seconds = 0.0
		if goal_cell != NO_GOAL and is_goal_still_useful(goal_cell) and not is_goal_excluded(goal_cell):
			var limit_reached: bool = edge_max_reroutes_per_goal >= 0 and goal_reroute_attempts >= edge_max_reroutes_per_goal
			if not limit_reached:
				var alternative: Array[Vector2i] = get_navigation_path(current, goal_cell)
				if alternative.size() >= 2 and not path_contains_edge(alternative, failed_edge):
					path = alternative
					edge_reroutes += 1
					goal_reroute_attempts += 1
					print("[%s] 別経路 #%d | 目標:%s | 次:%s | 経路:%dマス | コスト:%.1f | 今回再挑戦:%d/%d" % [
						get_edge_baseline_label(), edge_reroutes, str(goal_cell), str(path[1]), path.size() - 1, get_path_cost(path),
						goal_reroute_attempts, edge_max_reroutes_per_goal
					])
					return
			goal_excluded_until[goal_cell] = recovery_clock + exclusion_seconds
			edge_fallback_exclusions += 1
			if limit_reached:
				edge_retry_limit_hits += 1
				print("[%s] 再挑戦上限 #%d | 目標:%s | 再挑戦:%d/%d | %.1f秒除外" % [
					get_edge_baseline_label(), edge_retry_limit_hits, str(goal_cell), goal_reroute_attempts, edge_max_reroutes_per_goal, exclusion_seconds
				])
			else:
				print("[%s] 別経路なし（または高コスト） | 目標:%s | %.1f秒除外" % [get_edge_baseline_label(), str(goal_cell), exclusion_seconds])
		goal_cell = NO_GOAL
		goal_reroute_attempts = 0
		path.clear()

	# Preserve an existing reachable goal until it ceases to be useful.
	if goal_cell != NO_GOAL and is_navigable(goal_cell) and not is_goal_excluded(goal_cell):
		var old_path: Array[Vector2i] = get_navigation_path(current, goal_cell)
		if old_path.size() >= 2 and is_goal_still_useful(goal_cell):
			path = old_path
			return

	var chosen_goal: Vector2i = NO_GOAL
	var chosen_path: Array[Vector2i] = []
	var chosen_score: float = -INF
	var selected_is_frontier: bool = false
	frontier_count = 0

	# First pass: reachable frontiers (known free beside unknown).
	# Second pass if needed: reachable known-free but unvisited cells.
	for pass_index in range(2):
		for x in range(-10, 10):
			for z in range(-10, 10):
				var candidate: Vector2i = Vector2i(x, z)
				if candidate == current or not is_navigable(candidate) or is_goal_excluded(candidate):
					continue
				var unknown_neighbors: int = count_unknown_neighbors(candidate)
				if pass_index == 0 and unknown_neighbors <= 0:
					continue
				if pass_index == 1 and robot_has_visited(candidate):
					continue
				var candidate_path: Array[Vector2i] = get_navigation_path(current, candidate)
				if candidate_path.size() < 2:
					continue
				if pass_index == 0:
					frontier_count += 1
				var visits: int = get_visit_count(candidate)
				var score: float = float(unknown_neighbors) * 1.5
				score -= get_path_cost(candidate_path) * 0.28
				score -= float(visits) * 0.35
				if score > chosen_score:
					chosen_score = score
					chosen_goal = candidate
					chosen_path = candidate_path
					selected_is_frontier = (pass_index == 0)
		if chosen_goal != NO_GOAL:
			break

	if chosen_goal == NO_GOAL:
		goal_reroute_attempts = 0
		goal_cell = NO_GOAL
		path.clear()
		return

	if goal_cell != chosen_goal:
		goal_reroute_attempts = 0
		goals_selected += 1
		print("[Frontier] 目標%d: %s | 経路 %d マス | %s" % [
			goals_selected, str(chosen_goal), chosen_path.size() - 1,
			"未知との境界" if selected_is_frontier else "未訪問の既知領域"
		])
	goal_cell = chosen_goal
	goal_is_frontier = selected_is_frontier
	path = chosen_path


func is_goal_still_useful(cell: Vector2i) -> bool:
	# 通行可能かつ未訪問なら目標を維持する
	return is_navigable(cell) and not robot_has_visited(cell)


func robot_has_visited(cell: Vector2i) -> bool:
	var dictionary: Dictionary = robot.get("grid_visit_counts")
	return int(dictionary.get(cell, 0)) > 0


func get_visit_count(cell: Vector2i) -> int:
	var dictionary: Dictionary = robot.get("grid_visit_counts")
	return int(dictionary.get(cell, 0))


func count_unknown_neighbors(cell: Vector2i) -> int:
	var count: int = 0
	for offset in CARDINAL:
		var neighbor: Vector2i = cell + offset
		if is_safe_center(neighbor) and int(occupancy.get(neighbor, UNKNOWN)) == UNKNOWN:
			count += 1
	return count


func is_navigable(cell: Vector2i) -> bool:
	if not is_safe_center(cell):
		return false
	if int(occupancy.get(cell, UNKNOWN)) != FREE:
		return false
	# Inflate occupied cells by one grid cell so the 1.3m-wide body fits.
	for offset_x in range(-1, 2):
		for offset_z in range(-1, 2):
			var nearby: Vector2i = cell + Vector2i(offset_x, offset_z)
			if int(occupancy.get(nearby, UNKNOWN)) == OCCUPIED:
				return false
	return true


func is_inside_floor(cell: Vector2i) -> bool:
	return cell.x >= -10 and cell.x < 10 and cell.y >= -10 and cell.y < 10


func is_safe_center(cell: Vector2i) -> bool:
	if not is_inside_floor(cell):
		return false
	var center: Vector3 = cell_to_world(cell)
	return (
		absf(center.x) < floor_half_extent - robot_clearance
		and absf(center.z) < floor_half_extent - robot_clearance
	)


func world_to_cell(point: Vector3) -> Vector2i:
	var scale: float = maxf(map_cell_size, 0.1)
	return Vector2i(floori(point.x / scale), floori(point.z / scale))


func cell_to_world(cell: Vector2i) -> Vector3:
	return Vector3(
		(float(cell.x) + 0.5) * map_cell_size,
		robot.global_position.y,
		(float(cell.y) + 0.5) * map_cell_size
	)


func status_text() -> String:
	return "[Baseline05] 既知空き:%d 障害:%d 境界候補:%d 目標:%d 再計画:%d" % [
		known_free_count, known_occupied_count, frontier_count,
		goals_selected, replans
	]
func pause_navigation_for_avoidance() -> void:
	# 目標は維持し、現在の経路だけ破棄する
	path.clear()
	plan_timer = 0.0
	last_path_cell = NO_GOAL


# Directed edge helpers. Reverse direction has its own independent key.
func make_edge(from_cell: Vector2i, to_cell: Vector2i) -> Vector4i:
	return Vector4i(from_cell.x, from_cell.y, to_cell.x, to_cell.y)


func is_cardinal_edge(from_cell: Vector2i, to_cell: Vector2i) -> bool:
	var offset: Vector2i = to_cell - from_cell
	return absi(offset.x) + absi(offset.y) == 1


func is_success_cost_recovery_active() -> bool:
	# Same prerequisites as Robot.is_success_memory_active().
	return (robot != null and bool(robot.get("enable_hybrid_navigation"))
		and bool(robot.get("enable_goal_recovery")) and enable_failure_memory
		and enable_edge_memory and enable_edge_blocking and enable_success_memory
		and enable_success_cost_recovery)


func is_adaptive_edge_blocking_active() -> bool:
	return enable_adaptive_edge_blocking and is_success_cost_recovery_active()


func is_edge_deferral_active() -> bool:
	return enable_edge_deferral and is_adaptive_edge_blocking_active() and enable_exploration_diagnostics


func is_edge_deferred(edge: Vector4i) -> bool:
	return is_edge_deferral_active() and deferred_edges.has(edge)


func is_edge_unavailable(edge: Vector4i) -> bool:
	return is_edge_blocked(edge) or is_edge_deferred(edge)


func consider_edge_deferral(edge: Vector4i) -> void:
	if not is_edge_deferral_active() or deferred_edges.has(edge):
		return
	var streak: int = int(adaptive_edge_failure_streaks.get(edge, 0))
	# Conservative: even a non-planned actual crossing is evidence of passability.
	if streak < edge_deferral_failure_limit or int(edge_success_counts.get(edge, 0)) > 0:
		return
	deferred_edges[edge] = true
	edge_deferral_events += 1
	print("[Baseline12.1] 方向保留 #%d | %s → %s | 連続失敗:%d | 通過成功:0" % [
		edge_deferral_events, str(Vector2i(edge.x, edge.y)), str(Vector2i(edge.z, edge.w)), streak
	])


func adaptive_block_duration(edge: Vector4i) -> float:
	var base: float = maxf(edge_block_seconds, 0.1)
	if not is_adaptive_edge_blocking_active():
		return base
	var streak: int = int(adaptive_edge_failure_streaks.get(edge, 0)) + 1
	adaptive_edge_failure_streaks[edge] = streak
	# Bound the exponent and never allow the cap to shorten the base duration.
	var duration: float = minf(base * pow(2.0, float(mini(streak - 1, 20))), maxf(base, adaptive_edge_block_max_seconds))
	adaptive_edge_last_block_seconds[edge] = duration
	adaptive_edge_block_events += 1
	if duration > base:
		adaptive_edge_extended_blocks += 1
	adaptive_edge_last_duration = duration
	adaptive_edge_peak_duration = maxf(adaptive_edge_peak_duration, duration)
	print("[Baseline12] 適応禁止 #%d | %s → %s | 連続失敗:%d | 基準:%.1f秒 | 適用:%.1f秒" % [
		adaptive_edge_block_events, str(Vector2i(edge.x, edge.y)), str(Vector2i(edge.z, edge.w)), streak, base, duration
	])
	return duration


func adaptive_edge_block_status_text() -> String:
	return "[Baseline12] 適応禁止:%d 延長:%d 成功リセット:%d 最終禁止:%.1f秒 最大禁止:%.1f秒" % [
		adaptive_edge_block_events, adaptive_edge_extended_blocks, adaptive_edge_success_resets,
		adaptive_edge_last_duration, adaptive_edge_peak_duration
	]


# Observe actual cell crossings. The caller supplies positions around move_and_slide.
# Keep all autonomous crossings separate from the subset matching a planned edge.
func record_edge_success(before: Vector3, after: Vector3, planned_edge: Vector4i) -> void:
	if not enable_success_memory:
		return
	var a: Vector2i = world_to_cell(before)
	var b: Vector2i = world_to_cell(after)
	if a == b or not is_inside_floor(a) or not is_inside_floor(b):
		return
	if not is_cardinal_edge(a, b):
		edge_noncardinal_skips += 1
		return
	var edge: Vector4i = make_edge(a, b)
	edge_successes += 1
	edge_success_counts[edge] = int(edge_success_counts.get(edge, 0)) + 1
	# Local/reexplore can cross a deferred direction; retain the original
	# cooldown and cumulative failures, but withdraw mission deferral.
	if is_edge_deferred(edge):
		deferred_edges.erase(edge)
		edge_deferral_releases += 1
		print("[Baseline12.1] 方向保留解除 #%d | %s → %s | 実通過確認" % [edge_deferral_releases, str(a), str(b)])
	if edge == planned_edge:
		edge_planned_successes += 1
		edge_planned_success_counts[edge] = int(edge_planned_success_counts.get(edge, 0)) + 1
		if is_adaptive_edge_blocking_active() and int(adaptive_edge_failure_streaks.get(edge, 0)) > 0:
			var old_streak: int = int(adaptive_edge_failure_streaks[edge])
			adaptive_edge_failure_streaks.erase(edge)
			adaptive_edge_success_resets += 1
			print("[Baseline12] 成功リセット #%d | %s → %s | 連続失敗:%d → 0 | 次回初回禁止:%.1f秒" % [
				adaptive_edge_success_resets, str(a), str(b), old_streak, maxf(edge_block_seconds, 0.1)
			])
	if int(edge_failure_counts.get(edge, 0)) > 0:
		edge_successes_after_failure += 1
		var previous: int = int(edge_success_after_failure_counts.get(edge, 0))
		edge_success_after_failure_counts[edge] = previous + 1
		if edge == planned_edge:
			var old_cost: float = experience_grid._compute_cost(a, b)
			edge_planned_successes_after_failure += 1
			edge_planned_success_after_failure_counts[edge] = int(edge_planned_success_after_failure_counts.get(edge, 0)) + 1
			var new_cost: float = experience_grid._compute_cost(a, b)
			if is_success_cost_recovery_active() and new_cost < old_cost:
				edge_cost_recovery_events += 1
				edge_cost_recovered_edges[edge] = true
				print("[Baseline10.1] 経路評価回復 #%d | %s → %s | 失敗:%d | 失敗後計画成功:%d | コスト:%.1f → %.1f" % [
					edge_cost_recovery_events, str(a), str(b), int(edge_failure_counts[edge]),
					int(edge_planned_success_after_failure_counts[edge]), old_cost, new_cost
				])
		if previous == 0:
			print("[Baseline10] 失敗後の通過成功 | %s → %s | 過去失敗:%d | 累積成功:%d" % [
				str(a), str(b), int(edge_failure_counts[edge]), int(edge_success_counts[edge])
			])


func success_memory_status_text() -> String:
	return "[Baseline10] 通過成功:%d 記憶成功方向:%d 計画一致成功:%d 失敗後成功:%d 回復方向:%d 非4近傍除外:%d" % [
		edge_successes, edge_success_counts.size(), edge_planned_successes,
		edge_successes_after_failure, edge_success_after_failure_counts.size(), edge_noncardinal_skips
	]


func get_discounted_edge_count() -> int:
	if not is_success_cost_recovery_active():
		return 0
	var count: int = 0
	for key in edge_failure_counts.keys():
		var edge: Vector4i = key
		var original_cost: float = 1.0 + minf(float(edge_failure_counts[edge]) * experience_grid.penalty, experience_grid.cap)
		if experience_grid._compute_cost(Vector2i(edge.x, edge.y), Vector2i(edge.z, edge.w)) < original_cost:
			count += 1
	return count


func success_cost_recovery_status_text() -> String:
	return "[Baseline10.1] 失敗後計画成功:%d 評価回復:%d 回復方向累積:%d 現在補正方向:%d" % [
		edge_planned_successes_after_failure, edge_cost_recovery_events,
		edge_cost_recovered_edges.size(), get_discounted_edge_count()
	]


# Latest snapshot of all observed successes and failures, including failure-only edges.
func save_edge_experience_snapshot(file_path: String, elapsed: float) -> void:
	var output: FileAccess = FileAccess.open(file_path, FileAccess.WRITE)
	if output == null:
		push_warning("Baseline10: edge experience CSV could not be written: " + file_path)
		return
	output.store_csv_line(PackedStringArray([
		"elapsed_s", "from_x", "from_z", "to_x", "to_z", "success_count",
		"planned_success_count", "failure_count", "success_after_failure_count", "blocked_now",
		"planned_success_after_failure_count", "failure_only_cost", "effective_edge_cost",
		"adaptive_failure_streak", "adaptive_last_block_seconds", "block_remaining_seconds", "deferred_now"
	]))
	var all_edges: Dictionary = edge_success_counts.duplicate()
	for failed_edge in edge_failure_counts.keys():
		all_edges[failed_edge] = true
	for key in all_edges.keys():
		var edge: Vector4i = key
		output.store_csv_line(PackedStringArray([
			"%.1f" % elapsed, str(edge.x), str(edge.y), str(edge.z), str(edge.w),
			str(edge_success_counts.get(edge, 0)), str(edge_planned_success_counts.get(edge, 0)),
			str(edge_failure_counts.get(edge, 0)), str(edge_success_after_failure_counts.get(edge, 0)),
			"1" if is_edge_blocked(edge) else "0",
			str(edge_planned_success_after_failure_counts.get(edge, 0)),
			"%.4f" % (1.0 + minf(float(edge_failure_counts.get(edge, 0)) * experience_grid.penalty, experience_grid.cap)),
			"%.4f" % experience_grid._compute_cost(Vector2i(edge.x, edge.y), Vector2i(edge.z, edge.w)),
			str(adaptive_edge_failure_streaks.get(edge, 0)),
			"%.3f" % float(adaptive_edge_last_block_seconds.get(edge, 0.0)),
			"%.3f" % maxf(0.0, float(edge_blocked_until.get(edge, recovery_clock)) - recovery_clock),
			str(int(is_edge_deferred(edge)))
		]))
	output.close()


func path_contains_edge(candidate_path: Array[Vector2i], edge: Vector4i) -> bool:
	for i in range(1, candidate_path.size()):
		if make_edge(candidate_path[i - 1], candidate_path[i]) == edge:
			return true
	return false


func is_edge_blocked(edge: Vector4i) -> bool:
	return enable_edge_memory and enable_edge_blocking and float(edge_blocked_until.get(edge, -1.0)) > recovery_clock


func graph_point_id(cell: Vector2i) -> int:
	# Called only for cells inside the existing 20x20 arena.
	return (cell.x + 10) * 20 + cell.y + 10


func rebuild_directed_graph() -> void:
	directed_graph.clear()
	# Reuse exactly the solid-cell mask of the existing grid planner.
	for x in range(-10, 10):
		for z in range(-10, 10):
			var cell: Vector2i = Vector2i(x, z)
			if not astar.is_point_solid(cell):
				directed_graph.add_point(graph_point_id(cell), Vector2(cell))
	for x in range(-10, 10):
		for z in range(-10, 10):
			var cell: Vector2i = Vector2i(x, z)
			var from_id: int = graph_point_id(cell)
			if not directed_graph.has_point(from_id):
				continue
			for offset in CARDINAL:
				var neighbor: Vector2i = cell + offset
				if not is_inside_floor(neighbor):
					continue
				var to_id: int = graph_point_id(neighbor)
				if directed_graph.has_point(to_id) and not is_edge_unavailable(make_edge(cell, neighbor)):
					directed_graph.connect_points(from_id, to_id, false)


func get_navigation_path(from_cell: Vector2i, to_cell: Vector2i) -> Array[Vector2i]:
	if not use_directed_graph:
		return astar.get_id_path(from_cell, to_cell)
	var result: Array[Vector2i] = []
	if not is_inside_floor(from_cell) or not is_inside_floor(to_cell):
		return result
	var from_id: int = graph_point_id(from_cell)
	var to_id: int = graph_point_id(to_cell)
	if not directed_graph.has_point(from_id) or not directed_graph.has_point(to_id):
		return result
	for point_id in directed_graph.get_id_path(from_id, to_id):
		result.append(Vector2i(directed_graph.get_point_position(point_id)))
	# Defensive invariant: never return a blocked edge, even in goal reselection.
	for i in range(1, result.size()):
		if is_edge_unavailable(make_edge(result[i - 1], result[i])):
			push_error("Baseline09.2: blocked edge in planned route")
			result.clear()
			return result
	return result


func get_path_cost(candidate_path: Array[Vector2i]) -> float:
	if not enable_edge_memory:
		return float(maxi(candidate_path.size() - 1, 0))
	var cost: float = 0.0
	for i in range(1, candidate_path.size()):
		cost += experience_grid._compute_cost(candidate_path[i - 1], candidate_path[i])
	return cost


# Called once per physics frame by Robot, including safety avoidance.
func update_goal_recovery(delta: float, active: bool, moved: float) -> void:
	recovery_clock += delta
	for blocked_key in edge_blocked_until.keys():
		if float(edge_blocked_until[blocked_key]) <= recovery_clock:
			edge_blocked_until.erase(blocked_key)
			edge_block_expirations += 1
			print("[Baseline09.2] 経路禁止解除 #%d | %s → %s" % [
				edge_block_expirations, str(Vector2i(blocked_key.x, blocked_key.y)), str(Vector2i(blocked_key.z, blocked_key.w))
			])
	for cell in goal_excluded_until.keys():
		if not is_goal_excluded(cell):
			goal_excluded_until.erase(cell)

	if not active or goal_cell == NO_GOAL or world_to_cell(robot.global_position) == goal_cell or (enable_edge_memory and pending_failed_edge != NO_EDGE):
		reset_goal_recovery_monitor()
		return

	if recovery_goal != goal_cell:
		reset_goal_recovery_monitor()
		recovery_goal = goal_cell
		return

	recovery_elapsed += delta
	recovery_distance += moved
	if recovery_elapsed < maxf(recovery_window_seconds, 0.1):
		return

	if recovery_distance < maxf(recovery_min_movement, 0.0):
		var failed_goal: Vector2i = goal_cell
		var failure_count: int = int(goal_failure_counts.get(failed_goal, 0)) + 1
		goal_failure_counts[failed_goal] = failure_count
		if failure_count > 1:
			repeated_goal_failures += 1
		var exclusion_seconds: float = get_failure_exclusion_seconds(failure_count)
		goal_recoveries += 1
		if enable_edge_memory:
			var current: Vector2i = world_to_cell(robot.global_position)
			# Do not assign blame to an old transition from a different cell/goal.
			if last_attempt_edge != NO_EDGE and last_attempt_goal == failed_goal and Vector2i(last_attempt_edge.x, last_attempt_edge.y) == current:
				var edge: Vector4i = last_attempt_edge
				var count: int = int(edge_failure_counts.get(edge, 0)) + 1
				edge_failure_counts[edge] = count
				edge_failures += 1
				if enable_edge_blocking:
					var block_duration: float = adaptive_block_duration(edge)
					consider_edge_deferral(edge)
					edge_blocked_until[edge] = recovery_clock + block_duration
					edge_block_events += 1
					print("[Baseline09.2] 経路一時禁止 #%d | %s → %s | %.1f秒 | 禁止中:%d" % [
						edge_block_events, str(current), str(Vector2i(edge.z, edge.w)), block_duration, edge_blocked_until.size()
					])
				if count > 1:
					repeated_edge_failures += 1
				print("[%s] 経路停滞 #%d | 目標:%s | %s → %s | 同一方向失敗:%d | コスト:%.1f" % [
					get_edge_baseline_label(), goal_recoveries, str(failed_goal), str(current), str(Vector2i(edge.z, edge.w)), count,
					experience_grid._compute_cost(current, Vector2i(edge.z, edge.w))
				])
				# Keep the goal until planning can safely resume, even during avoidance.
				pending_failed_edge = edge
				pending_exclusion_seconds = exclusion_seconds
				pause_navigation_for_avoidance()
				reset_goal_recovery_monitor()
				recovery_replan_pending = true
				return
			edge_fallback_exclusions += 1
			print("[%s] 経路特定不可 | 目標:%s | %.1f秒除外" % [get_edge_baseline_label(), str(failed_goal), exclusion_seconds])
		goal_excluded_until[failed_goal] = recovery_clock + exclusion_seconds
		if enable_failure_memory:
			print("[Baseline08] 目標停滞 #%d | 目標:%s | 同一目標失敗:%d回 | %.2f秒 / %.3fm | %.1f秒除外" % [
				goal_recoveries, str(failed_goal), failure_count, recovery_elapsed,
				recovery_distance, exclusion_seconds
			])
		else:
			print("[Baseline07] 目標停滞 #%d | 目標:%s | %.2f秒 / %.3fm | %.1f秒除外" % [
				goal_recoveries, str(failed_goal), recovery_elapsed,
				recovery_distance, exclusion_seconds
			])
		reset_navigation()
		# Keep FRONTIER until a new plan has actually been attempted.
		recovery_replan_pending = true
	else:
		# Non-overlapping observation windows for the same goal.
		recovery_elapsed = 0.0
		recovery_distance = 0.0


# Baseline 08 goal backoff remains the fallback in Baseline 09.
func get_failure_exclusion_seconds(failure_count: int) -> float:
	var base: float = maxf(recovery_exclusion_seconds, 0.1)
	if not enable_failure_memory:
		return base
	var cap: float = maxf(recovery_max_exclusion_seconds, base)
	var duration: float = base
	for i in range(maxi(failure_count - 1, 0)):
		duration = minf(duration * 2.0, cap)
		if duration >= cap:
			break
	return duration


func reset_goal_recovery_monitor() -> void:
	recovery_goal = NO_GOAL
	recovery_elapsed = 0.0
	recovery_distance = 0.0


func is_goal_excluded(cell: Vector2i) -> bool:
	return float(goal_excluded_until.get(cell, -1.0)) > recovery_clock


func get_edge_baseline_label() -> String:
	if enable_edge_memory and enable_edge_blocking:
		return "Baseline09.2"
	return "Baseline09" if edge_max_reroutes_per_goal < 0 else "Baseline09.1"


func recovery_status_text() -> String:
	if enable_edge_memory:
		var status: String = "[%s] 目標停滞:%d 記憶目標:%d 再失敗:%d 除外中:%d 経路失敗:%d 記憶方向:%d 経路再失敗:%d 別経路:%d 目標除外:%d 今回再挑戦:%d/%d 上限到達:%d 監視:%.2f秒 / %.3fm 再選択待ち:%s" % [
			get_edge_baseline_label(), goal_recoveries, goal_failure_counts.size(), repeated_goal_failures, goal_excluded_until.size(),
			edge_failures, edge_failure_counts.size(), repeated_edge_failures, edge_reroutes, edge_fallback_exclusions,
			goal_reroute_attempts, edge_max_reroutes_per_goal, edge_retry_limit_hits, recovery_elapsed, recovery_distance, str(recovery_replan_pending)
		]
		if enable_edge_blocking:
			status += " 禁止中方向:%d 禁止累積:%d 禁止解除:%d" % [
				edge_blocked_until.size(), edge_block_events, edge_block_expirations
			]
		return status
	if enable_failure_memory:
		return "[Baseline08] 目標失敗:%d 記憶目標:%d 再失敗:%d 除外中:%d 監視:%.2f秒 / %.3fm 再選択待ち:%s" % [
			goal_recoveries, goal_failure_counts.size(), repeated_goal_failures,
			goal_excluded_until.size(), recovery_elapsed, recovery_distance,
			str(recovery_replan_pending)
		]
	return "[Baseline07] 目標失敗:%d 除外中:%d 監視:%.2f秒 / %.3fm 再選択待ち:%s" % [
		goal_recoveries, goal_excluded_until.size(), recovery_elapsed,
		recovery_distance, str(recovery_replan_pending)
	]


# Baseline 11: two flood fills over a fresh, independent map snapshot.
# The current cell is allowed as a source even if unsafe, matching select_plan.
# No AStar objects, timers, goals, occupancy, or memory are mutated here.
func diagnostic_reachable(current: Vector2i, navigable: Dictionary, honor_blocks: bool, honor_deferred: bool = false) -> Dictionary:
	var reached: Dictionary = {}
	if not is_inside_floor(current):
		return reached
	var queue: Array[Vector2i] = [current]
	reached[current] = true
	var head: int = 0
	while head < queue.size():
		var cell: Vector2i = queue[head]
		head += 1
		for offset in CARDINAL:
			var next_cell: Vector2i = cell + offset
			if reached.has(next_cell) or not navigable.has(next_cell):
				continue
			var edge: Vector4i = make_edge(cell, next_cell)
			if (honor_blocks and is_edge_blocked(edge)) or (honor_deferred and is_edge_deferred(edge)):
				continue
			reached[next_cell] = true
			queue.append(next_cell)
	return reached


func build_exploration_diagnostics() -> Dictionary:
	var summary: Dictionary = {
		"state": "OUTSIDE_MAP", "visited": 0, "unknown": 0, "occupied": 0,
		"unsafe_floor": 0, "unsafe_clearance": 0, "disconnected": 0,
		"edge_blocked": 0, "goal_excluded": 0, "reachable_unvisited": 0,
		"current_unvisited": 0, "frontier_available": 0,
		"frontier_without_temporary": 0, "reachable_map_cells": 0,
		"reachable_map_visited": 0, "deferred": 0,
		"reachable_after_deferral_cells": 0, "reachable_after_deferral_visited": 0,
		"frontier_after_deferral": 0
	}
	var current: Vector2i = world_to_cell(robot.global_position)
	var navigable: Dictionary = {}
	for x in range(-10, 10):
		for z in range(-10, 10):
			var cell: Vector2i = Vector2i(x, z)
			if is_navigable(cell):
				navigable[cell] = true
	var reachable_base: Dictionary = diagnostic_reachable(current, navigable, false)
	var reachable_after_deferral: Dictionary = reachable_base
	if is_edge_deferral_active() and not deferred_edges.is_empty():
		reachable_after_deferral = diagnostic_reachable(current, navigable, false, true)
	var reachable_now: Dictionary = diagnostic_reachable(current, navigable, true, true)
	var rows: Array[PackedStringArray] = []
	var potential_unvisited: int = 0
	for x in range(-10, 10):
		for z in range(-10, 10):
			var cell: Vector2i = Vector2i(x, z)
			var state: int = int(occupancy.get(cell, UNKNOWN))
			var visits: int = get_visit_count(cell)
			var can_navigate: bool = navigable.has(cell)
			var base_reach: bool = reachable_base.has(cell)
			var after_deferral_reach: bool = reachable_after_deferral.has(cell)
			var now_reach: bool = reachable_now.has(cell)
			var excluded: bool = is_goal_excluded(cell)
			var is_frontier: bool = can_navigate and count_unknown_neighbors(cell) > 0
			# The source exception is not itself an eligible goal.
			if can_navigate and base_reach:
				summary["reachable_map_cells"] += 1
				if visits > 0:
					summary["reachable_map_visited"] += 1
			if can_navigate and after_deferral_reach:
				summary["reachable_after_deferral_cells"] += 1
				if visits > 0:
					summary["reachable_after_deferral_visited"] += 1
				elif cell != current:
					potential_unvisited += 1
			if is_frontier and cell != current and base_reach:
				summary["frontier_without_temporary"] += 1
				if after_deferral_reach:
					summary["frontier_after_deferral"] += 1
				if now_reach and not excluded:
					summary["frontier_available"] += 1
			# Exclusive categories: visited first; then map/safety; then reachability.
			var category: String = ""
			if visits > 0:
				category = "visited"
			elif state == UNKNOWN:
				category = "unknown"
			elif state == OCCUPIED:
				category = "occupied"
			elif not is_safe_center(cell):
				category = "unsafe_floor"
			elif not can_navigate:
				category = "unsafe_clearance"
			elif cell == current:
				category = "current_unvisited"
			elif not base_reach:
				category = "disconnected"
			elif not after_deferral_reach:
				category = "deferred"
			elif not now_reach:
				category = "edge_blocked"
			elif excluded:
				category = "goal_excluded"
			else:
				category = "reachable_unvisited"
			summary[category] += 1
			rows.append(PackedStringArray([
				str(x), str(z), str(state), str(visits), str(int(can_navigate)),
				str(int(base_reach)), str(int(now_reach)), str(int(excluded)),
				str(int(is_frontier)), category.to_upper(), str(int(after_deferral_reach))
			]))
	if is_inside_floor(current):
		if int(summary["frontier_available"]) + int(summary["reachable_unvisited"]) > 0:
			summary["state"] = "TARGETS_AVAILABLE"
		elif int(summary["frontier_after_deferral"]) + potential_unvisited > 0:
			summary["state"] = "TEMPORARILY_RESTRICTED"
		else:
			summary["state"] = "NO_CURRENT_MAP_TARGET"
	return {"summary": summary, "rows": rows}


func exploration_diagnostic_status(summary: Dictionary) -> String:
	return "[Baseline11] 状態:%s | 訪問:%d 未知:%d 障害:%d 床端制限:%d 障害近接制限:%d 経路なし:%d 経路一時禁止:%d 目標一時除外:%d 到達候補:%d 現在未訪問:%d | 境界候補:%d (制限なし:%d) | 地図上到達可能の訪問:%d/%d" % [
		summary["state"], summary["visited"], summary["unknown"], summary["occupied"],
		summary["unsafe_floor"], summary["unsafe_clearance"], summary["disconnected"],
		summary["edge_blocked"], summary["goal_excluded"], summary["reachable_unvisited"],
		summary["current_unvisited"], summary["frontier_available"], summary["frontier_without_temporary"],
		summary["reachable_map_visited"], summary["reachable_map_cells"]
	]


func save_exploration_diagnostic_snapshot(file_path: String, elapsed: float, rows: Array) -> void:
	var output: FileAccess = FileAccess.open(file_path, FileAccess.WRITE)
	if output == null:
		push_warning("Baseline11: diagnostic CSV could not be written: " + file_path)
		return
	output.store_csv_line(PackedStringArray([
		"elapsed_s", "x", "z", "occupancy", "visit_count", "navigable",
		"reachable_without_temporary_edges", "reachable_now", "goal_excluded",
		"frontier", "category", "reachable_without_temporary_with_deferral"
	]))
	for row in rows:
		var line: PackedStringArray = PackedStringArray(["%.1f" % elapsed])
		line.append_array(row)
		output.store_csv_line(line)
	output.close()
