Baseline 06 (Godot 4)

1. robot.gdをバックアップ: cp robot.gd robot_baseline05_backup.gd
2. robot_baseline06.gdの内容を既存のrobot.gdへコピーする。
3. frontier_planner.gdは現在のものを維持する。
   以下のメソッドが存在することを確認する（なければ追加する）。

func pause_navigation_for_avoidance() -> void:
    path.clear()
    plan_timer = 0.0
    last_path_cell = NO_GOAL

   また、目標維持のため以前変更した以下の関数を維持する。

func is_goal_still_useful(cell: Vector2i) -> bool:
    return is_navigable(cell) and not robot_has_visited(cell)

4. frontier_path_view_baseline06.gdを既存のfrontier_path_view.gdへ反映する。
5. Robotのインスペクター:
   Enable Hybrid Navigation=ON
   Enable Frontier Navigation=OFF（ハイブリッド側がPlannerを呼ぶ）
   Enable Visit Guidance=OFF（ハイブリッド側がLOCAL制御を呼ぶ）
   Enable Exploration Recovery=OFF
   Use Shape Cast=ON
   Sensor Comparison Logs=OFF
6. 自動運転ONで30～60秒実行し、[Hybrid06] LOCAL/FRONTIER切り替えを確認。
7. CSV: exploration_baseline06_hybrid_shape_<timestamp>.csv
8. 200秒テスト後:
   uv run --with pandas --with matplotlib python compare_baseline04_05_06.py

注: 基本の衝突回避制御と床端判定は05から保持する。
このセットはGodotエディタ上で未実行。GDScriptの構文/ノードパスを確認すること。
