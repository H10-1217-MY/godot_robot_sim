"""Compare Godot Baseline04 visit guidance vs Baseline05 frontier/A* exploration."""
from pathlib import Path
import argparse
import pandas as pd
import matplotlib.pyplot as plt

DEFAULT_DIR = Path.home() / ".local/share/godot/app_userdata/robot_sim"


def newest(folder: Path, prefix: str) -> Path:
    matches = list(folder.glob(f"exploration_{prefix}_*.csv"))
    if not matches:
        raise FileNotFoundError(f"CSVが見つかりません: {folder}/exploration_{prefix}_*.csv")
    return max(matches, key=lambda f: f.stat().st_mtime)


def read(path: Path) -> pd.DataFrame:
    data = pd.read_csv(path)
    cols = ["elapsed_s", "coverage_rate", "visited_cells", "new_rate_30s"]
    for col in cols:
        if col not in data.columns:
            raise ValueError(f"{path}: 列がありません: {col}")
        data[col] = pd.to_numeric(data[col], errors="coerce")
    return data.dropna(subset=cols).sort_values("elapsed_s")


def run() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--data-dir", type=Path, default=DEFAULT_DIR)
    parser.add_argument("--baseline04", type=Path, default=None)
    parser.add_argument("--baseline05", type=Path, default=None)
    parser.add_argument("--seconds", type=float, default=200.0)
    args = parser.parse_args()

    p04 = args.baseline04 or newest(args.data_dir, "baseline04_visit_shape")
    p05 = args.baseline05 or newest(args.data_dir, "baseline05_frontier_shape")
    a = read(p04)
    b = read(p05)
    end = min(args.seconds, a.elapsed_s.max(), b.elapsed_s.max())
    if end <= 0:
        raise ValueError("有効な比較時間がありません")
    if end < args.seconds:
        print(f"注意: 実験時間が不足しています。両者の最終時刻に合わせて {end:.1f}秒で比較します。")
    a = a[a.elapsed_s <= end]
    b = b[b.elapsed_s <= end]
    if a.empty or b.empty:
        raise ValueError("比較できる行がありません")

    # Report actual sample times as well as common upper bound.
    aa, bb = a.iloc[-1], b.iloc[-1]
    print("Baseline 04:", p04)
    print("Baseline 05:", p05)
    print(f"比較時間: {end:.1f}秒")
    print(f"Baseline 04: {aa['coverage_rate'] * 100:.2f}% / {int(aa['visited_cells'])}マス (t={aa['elapsed_s']:.1f}s)")
    print(f"Baseline 05: {bb['coverage_rate'] * 100:.2f}% / {int(bb['visited_cells'])}マス (t={bb['elapsed_s']:.1f}s)")
    print(f"差 (05-04): {(bb['coverage_rate'] - aa['coverage_rate']) * 100:+.2f}ポイント")
    for col, label in [
        ("frontier_known_free", "既知の空きマス"),
        ("frontier_known_occupied", "既知の障害物マス"),
        ("frontier_candidates", "フロンティア候補"),
        ("frontier_goals_selected", "選択した目標の累計"),
        ("frontier_replans", "経路再計画の累計"),
        ("frontier_fallback_frames", "フォールバックフレームの累計"),
        ("obstacle_avoidances", "障害物回避回数"),
        ("edge_avoidances", "床端回避回数"),
        ("physical_stuck_recoveries", "物理的脱出回数"),
    ]:
        if col in b.columns:
            print(f"Baseline 05 {label}: {int(bb[col])}")

    for key, title, filename in [
        ("coverage_rate", "Exploration coverage: Baseline 04 vs 05", "baseline04_05_coverage.png"),
        ("new_rate_30s", "New-cell ratio (30s window): Baseline 04 vs 05", "baseline04_05_new_rate.png"),
    ]:
        fig, ax = plt.subplots(figsize=(10, 5))
        ax.plot(a.elapsed_s, a[key] * 100, label="Baseline 04 / Visit guidance")
        ax.plot(b.elapsed_s, b[key] * 100, label="Baseline 05 / Frontier + A*")
        ax.set(xlabel="Time (s)", ylabel="Rate (%)", title=title, ylim=(0, 100))
        ax.grid(True)
        ax.legend()
        fig.tight_layout()
        dest = args.data_dir / filename
        fig.savefig(dest, dpi=150)
        print("保存:", dest)
    plt.show()


if __name__ == "__main__":
    run()
