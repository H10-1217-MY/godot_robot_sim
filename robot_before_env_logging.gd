extends CharacterBody3D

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

# 0=LOCAL, 1=FRONTIER
var hybrid_mode: int = 0
var hybrid_mode_elapsed: float = 0.0
var hybrid_scan_timer: float = 0.0
var hybrid_switches: int = 0
var hybrid_local_frames: int = 0
var hybrid_frontier_frames: int = 0
var hybrid_near_unvisited: int = 0
var hybrid_local_stagnation_elapsed: float = 0.0


func update_hybrid_navigation(delta: float) -> Vector2:
	hybrid_mode_elapsed += delta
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
			):
				switch_hybrid_mode(0)

	if hybrid_mode == 0:
		hybrid_local_frames += 1
		return update_visit_guidance(delta)
	hybrid_frontier_frames += 1
	return frontier_planner.tick(delta)


func switch_hybrid_mode(next_mode: int) -> void:
	if next_mode == hybrid_mode:
		return
	hybrid_mode = next_mode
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
		"LOCAL" if hybrid_mode == 0 else "FRONTIER",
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
		auto_mode = not auto_mode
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
		hybrid_mode_elapsed = 0.0
		hybrid_scan_timer = 0.0
		hybrid_local_stagnation_elapsed = 0.0
		if enable_frontier_navigation or enable_hybrid_navigation:
			frontier_planner.reset_navigation()
		if auto_mode:
			print("自動運転 ON")
		else:
			print("自動運転 OFF")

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
					var hybrid_controls: Vector2 = update_hybrid_navigation(delta)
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

	move_and_slide()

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
		update_grid_tracking(delta)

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
			"LOCAL" if hybrid_mode == 0 else "FRONTIER",
			hybrid_near_unvisited, hybrid_switches,
			hybrid_local_frames, hybrid_frontier_frames
		])
		print(frontier_planner.status_text())
	elif enable_frontier_navigation:
		print(frontier_planner.status_text())
	elif enable_visit_guidance:
		print("[Baseline04] 誘導判定:%d 旋回:%d 障害物回避:%d 床端回避:%d" % [
			guidance_decisions, guidance_turns,
			obstacle_avoidances, edge_avoidances
		])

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
			str(hybrid_frontier_frames)
		]))

		csv_file.flush()


# 直近30秒の探索停滞が2回連続で観測されたら方向を変える
func check_exploration_stagnation(new_rate: float, new_cells: int) -> void:
	if not enable_exploration_recovery or not auto_mode:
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
	elif enable_frontier_navigation:
		mode_label = "baseline05_frontier_shape" if use_shape_cast else "baseline05_frontier_ray"
	elif enable_visit_guidance:
		mode_label = "baseline04_visit_shape" if use_shape_cast else "baseline04_visit_ray"
	elif enable_exploration_recovery:
		mode_label = "baseline02_shape" if use_shape_cast else "baseline02"
	elif use_shape_cast:
		mode_label = "baseline03_shape"
	var csv_path: String = "user://exploration_%s_%s.csv" % [mode_label, timestamp]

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
		"hybrid_frontier_frames"
	]))

	csv_file.flush()

	print("CSV保存先: ", ProjectSettings.globalize_path(csv_path))
