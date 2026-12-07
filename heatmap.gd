extends MultiMeshInstance3D

# ========================================
# ヒートマップ設定
# ========================================

# 床のグリッド数
@export var grid_width: int = 20
@export var grid_depth: int = 20

# 1マスのサイズ
@export var cell_size: float = 1.0

# グリッドの開始座標
@export var min_cell_x: int = -10
@export var min_cell_z: int = -10


func _ready() -> void:

	# マスの形状
	var tile_mesh: BoxMesh = BoxMesh.new()

	tile_mesh.size = Vector3(
		cell_size * 0.96,
		0.02,
		cell_size * 0.96
	)

	# マテリアル
	var material: StandardMaterial3D = StandardMaterial3D.new()

	material.vertex_color_use_as_albedo = true
	material.albedo_color = Color.WHITE

	# ライトに左右されず色を表示
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED

	tile_mesh.material = material

	# MultiMesh生成
	var mm: MultiMesh = MultiMesh.new()

	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.use_colors = true
	mm.mesh = tile_mesh

	mm.instance_count = grid_width * grid_depth

	# 各マスを配置
	for z in range(grid_depth):
		for x in range(grid_width):

			var index: int = z * grid_width + x

			var world_x: float = (
				float(min_cell_x + x) + 0.5
			) * cell_size

			var world_z: float = (
				float(min_cell_z + z) + 0.5
			) * cell_size

			var tile_position: Vector3 = Vector3(
				world_x,
				0.02,
				world_z
			)

			var tile_transform: Transform3D = Transform3D(
				Basis.IDENTITY,
				tile_position
			)

			mm.set_instance_transform(index, tile_transform)

			# 最初はグレー
			mm.set_instance_color(
				index,
				Color(0.72, 0.74, 0.77)
			)

	multimesh = mm


# ========================================
# 訪問回数から色を変更
# ========================================

func set_cell_visits(cell: Vector2i, visits: int) -> void:

	# グリッド内の座標に変換
	var x: int = cell.x - min_cell_x
	var z: int = cell.y - min_cell_z

	# グリッドの外なら無視
	if x < 0 or x >= grid_width:
		return

	if z < 0 or z >= grid_depth:
		return

	var index: int = z * grid_width + x

	var color: Color

	if visits == 0:
		color = Color(0.72, 0.74, 0.77)

	elif visits == 1:
		color = Color(0.1, 0.6, 1.0)

	elif visits <= 3:
		color = Color(0.2, 0.8, 0.3)

	elif visits <= 6:
		color = Color(1.0, 0.8, 0.1)

	else:
		color = Color(1.0, 0.15, 0.1)

	# 対象のマスの色を変更
	multimesh.set_instance_color(index, color)
