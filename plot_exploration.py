from pathlib import Path

import pandas as pd
import matplotlib.pyplot as plt


# ========================================
# CSV読み込み
# ========================================

data_dir = (
    Path.home()
    / ".local/share/godot/app_userdata/robot_sim"
)

# 最新のCSVを取得
csv_files = list(data_dir.glob("exploration_*.csv"))

if not csv_files:
    raise FileNotFoundError("探索ログが見つかりません")

csv_path = max(csv_files, key=lambda p: p.stat().st_mtime)

print(f"読み込み: {csv_path}")

df = pd.read_csv(csv_path)

# 割合をパーセントに変換
df["coverage_percent"] = df["coverage_rate"] * 100
df["new_percent"] = df["new_rate_30s"] * 100


# ========================================
# グラフ1：累積探索率
# ========================================

plt.figure(figsize=(10, 5))

plt.plot(
    df["elapsed_s"],
    df["coverage_percent"],
    marker="o",
    label="Coverage"
)

plt.xlabel("Time (s)")
plt.ylabel("Coverage (%)")
plt.title("Exploration Coverage Over Time")

plt.ylim(0, 100)
plt.grid(True)
plt.legend()

plt.tight_layout()

plt.savefig(
    data_dir / "coverage.png",
    dpi=150
)


# ========================================
# グラフ2：直近30秒の新規探索率
# ========================================

plt.figure(figsize=(10, 5))

plt.plot(
    df["elapsed_s"],
    df["new_percent"],
    marker="o",
    label="New Cell Rate (30s)"
)

plt.xlabel("Time (s)")
plt.ylabel("New Cell Rate (%)")
plt.title("New Exploration Rate Over Time")

plt.ylim(0, 100)
plt.grid(True)
plt.legend()

plt.tight_layout()

plt.savefig(
    data_dir / "new_exploration_rate.png",
    dpi=150
)

plt.show()