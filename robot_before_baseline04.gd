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
@export var enable_exploration_recovery: bool = true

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
@export var use_shape_cast: bool = false
@export var sensor_comparison_logs: bool = true
var sensor_comparison_timer: float = 0.0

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
				if not ground_detected:
					avoid_direction = -1.0
					print("床の端を検知 → 右旋回")
				elif left_distance >= right_distance:
					avoid_direction = 1.0
					print("障害物検知 → 左旋回")
				else:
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
			str(exploration_recovery_count)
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
	% [
		grid_elapsed,
		new_rate,
		new_cells,
		str(low_progress)
	]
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

	if use_shape_cast:
		mode_label = "baseline03_shape"
	elif enable_exploration_recovery:
		mode_label = "baseline02"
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
		"exploration_recoveries"
	]))

	csv_file.flush()

	print("CSV保存先: ", ProjectSettings.globalize_path(csv_path))
