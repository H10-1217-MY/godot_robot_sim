
from pathlib import Path
import pandas as pd
import matplotlib.pyplot as plt

# ========================================
# GodotのCSV保存先
# ========================================

DATA_DIR = (
    Path.home()
    / ".local/share/godot/app_userdata/robot_sim"
)

# ========================================
# CSVファイルを探す
# ========================================

def find_latest(patterns):
    files = []

    for pattern in patterns:
        files.extend(DATA_DIR.glob(pattern))

    if not files:
        raise FileNotFoundError(
            f"CSVが見つかりません: {patterns}\n"
            f"検索先: {DATA_DIR}"
        )

    return max(files, key=lambda p: p.stat().st_mtime)


# Baseline 01
try:
    csv01 = find_latest(["exploration_baseline01_*.csv"])
except FileNotFoundError:
    csv01 = find_latest(["exploration_20*.csv"])

# Baseline 02
csv02 = find_latest(["exploration_baseline02_*.csv"])

print("Baseline 01:", csv01)
print("Baseline 02:", csv02)


# ========================================
# データ読み込み
# ========================================

def load_data(path):
    df = pd.read_csv(path)

    required = [
        "elapsed_s",
        "coverage_rate",
        "new_rate_30s"
    ]

    for col in required:
        df[col] = pd.to_numeric(df[col], errors="coerce")

    return (
        df.dropna(subset=required)
        .sort_values("elapsed_s")
    )


df01 = load_data(csv01)
df02 = load_data(csv02)

# 共通の計測時間まで比較
end_time = min(
    df01["elapsed_s"].max(),
    df02["elapsed_s"].max()
)

df01 = df01[df01["elapsed_s"] <= end_time]
df02 = df02[df02["elapsed_s"] <= end_time]

if df01.empty or df02.empty:
    raise ValueError("比較可能なデータがありません")


# ========================================
# 比較結果を表示
# ========================================

coverage01 = df01["coverage_rate"].iloc[-1] * 100
coverage02 = df02["coverage_rate"].iloc[-1] * 100

print("\n===== 比較結果 =====")
print(f"比較時間: {end_time:.1f} 秒")
print(f"Baseline 01: {coverage01:.2f}%")
print(f"Baseline 02: {coverage02:.2f}%")
print(f"探索率の差: {coverage02 - coverage01:+.2f} ポイント")

if "exploration_recoveries" in df02.columns:
    print(
        "探索停滞対策の発動回数:",
        int(df02["exploration_recoveries"].iloc[-1])
    )


# ========================================
# グラフ作成
# ========================================

def plot_comparison(column, title, filename):

    plt.figure(figsize=(10, 5))

    plt.plot(
        df01["elapsed_s"],
        df01[column] * 100,
        label="Baseline 01"
    )

    plt.plot(
        df02["elapsed_s"],
        df02[column] * 100,
        label="Baseline 02"
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Rate (%)")
    plt.title(title)
    plt.ylim(0, 100)
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

    output = DATA_DIR / filename
    plt.savefig(output, dpi=150)

    print("保存:", output)


# 累積探索率
plot_comparison(
    "coverage_rate",
    "Exploration Coverage Comparison",
    "baseline_coverage.png"
)

# 新規探索率
plot_comparison(
    "new_rate_30s",
    "New Exploration Rate Comparison",
    "baseline_new_rate.png"
)

plt.show()
PY