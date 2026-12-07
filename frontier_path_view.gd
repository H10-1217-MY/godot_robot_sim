extends MeshInstance3D
## Baseline 05 visual debug overlay. Attach to MeshInstance3D under Main,
## alongside Robot (NOT as a child of Robot).
## Reads FrontierPlanner.goal_cell and path without changing navigation logic.

@export var enabled: bool = true
@export var draw_path: bool = true
@export var draw_goal: bool = true
@export var draw_waypoints: bool = true
@export var floor_y: float = 0.16
@export_range(0.03, 0.50, 0.01) var path_width: float = 0.11
@export_range(0.1, 1.0, 0.05) var goal_radius: float = 0.40
@export var refresh_interval: float = 0.12

@onready var robot: CharacterBody3D = $"../Robot" as CharacterBody3D
@onready var planner: FrontierPlanner = $"../Robot/FrontierPlanner" as FrontierPlanner

var immediate: ImmediateMesh = ImmediateMesh.new()
var material: StandardMaterial3D = StandardMaterial3D.new()
var refresh_timer: float = 0.0

const PATH_COLOR: Color = Color(0.05, 0.85, 1.0, 1.0)
const WAYPOINT_COLOR: Color = Color(0.2, 0.45, 1.0, 1.0)
const GOAL_COLOR: Color = Color(1.0, 0.60, 0.08, 1.0)


func _ready() -> void:
	mesh = immediate
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.vertex_color_use_as_albedo = true
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	# Lines/disks are geometry on the floor, visible from above.
	material.no_depth_test = false
	if robot == null or planner == null:
		push_error("FrontierPathView: Robot または FrontierPlanner が見つかりません")
		set_process(false)


func _process(delta: float) -> void:
	refresh_timer -= delta
	if refresh_timer > 0.0:
		return
	refresh_timer = maxf(refresh_interval, 0.03)
	update_visualization()


func update_visualization() -> void:
	immediate.clear_surfaces()
	if not enabled or robot == null or planner == null:
		return
	# In hybrid mode, display A* only while FRONTIER is active.
	if not bool(robot.get("auto_mode")):
		return
	if bool(robot.get("enable_hybrid_navigation")):
		if int(robot.get("hybrid_mode")) != 1:
			return
	elif not bool(robot.get("enable_frontier_navigation")):
		return

	var route: Array[Vector2i] = planner.path
	var goal: Vector2i = planner.goal_cell
	var has_goal: bool = goal != FrontierPlanner.NO_GOAL
	if route.is_empty() and not has_goal:
		return

	immediate.surface_begin(Mesh.PRIMITIVE_TRIANGLES, material)

	if draw_path and route.size() >= 2:
		# Show the actual first steering vector from the robot to the next waypoint.
		var start: Vector3 = robot.global_position
		start.y = floor_y
		var first: Vector3 = planner.cell_to_world(route[1])
		first.y = floor_y
		draw_ribbon(start, first, path_width, PATH_COLOR)

		for index in range(1, route.size() - 1):
			var from_point: Vector3 = planner.cell_to_world(route[index])
			var to_point: Vector3 = planner.cell_to_world(route[index + 1])
			from_point.y = floor_y
			to_point.y = floor_y
			draw_ribbon(from_point, to_point, path_width, PATH_COLOR)

		if draw_waypoints:
			for index in range(1, route.size() - 1):
				var point: Vector3 = planner.cell_to_world(route[index])
				point.y = floor_y + 0.02
				draw_disc(point, 0.17, WAYPOINT_COLOR)

	if draw_goal and has_goal:
		var goal_point: Vector3 = planner.cell_to_world(goal)
		goal_point.y = floor_y + 0.04
		draw_disc(goal_point, goal_radius, GOAL_COLOR)

	immediate.surface_end()


func draw_ribbon(start: Vector3, finish: Vector3, width: float, color: Color) -> void:
	var along: Vector3 = finish - start
	along.y = 0.0
	if along.length_squared() < 0.0001:
		return
	var side: Vector3 = Vector3(-along.z, 0.0, along.x).normalized() * width * 0.5
	var a: Vector3 = start + side
	var b: Vector3 = start - side
	var c: Vector3 = finish + side
	var d: Vector3 = finish - side
	add_triangle(a, b, c, color)
	add_triangle(c, b, d, color)


func draw_disc(center: Vector3, radius: float, color: Color) -> void:
	const SEGMENTS: int = 18
	for index in range(SEGMENTS):
		var angle_a: float = TAU * float(index) / float(SEGMENTS)
		var angle_b: float = TAU * float(index + 1) / float(SEGMENTS)
		var point_a: Vector3 = center + Vector3(cos(angle_a) * radius, 0.0, sin(angle_a) * radius)
		var point_b: Vector3 = center + Vector3(cos(angle_b) * radius, 0.0, sin(angle_b) * radius)
		add_triangle(center, point_a, point_b, color)


func add_triangle(a: Vector3, b: Vector3, c: Vector3, color: Color) -> void:
	# MeshInstance3D lives under Main, but transform can be non-identity.
	immediate.surface_set_color(color)
	immediate.surface_add_vertex(to_local(a))
	immediate.surface_set_color(color)
	immediate.surface_add_vertex(to_local(b))
	immediate.surface_set_color(color)
	immediate.surface_add_vertex(to_local(c))
