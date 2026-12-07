"""Godot baseline03 ShapeCast vs baseline04 visit-guidance comparison."""
from pathlib import Path
import argparse
import pandas as pd
import matplotlib.pyplot as plt

DEFAULT_DIR = Path.home() / '.local/share/godot/app_userdata/robot_sim'

def latest_csv(data_dir: Path, prefix: str) -> Path:
    candidates = list(data_dir.glob(f'exploration_{prefix}_*.csv'))
    if not candidates:
        raise FileNotFoundError(f'CSV not found: {data_dir}/exploration_{prefix}_*.csv')
    return max(candidates, key=lambda path: path.stat().st_mtime)

def read_csv(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    required = ['elapsed_s', 'coverage_rate', 'new_rate_30s', 'visited_cells']
    missing = [column for column in required if column not in df.columns]
    if missing:
        raise ValueError(f'{path.name}: missing columns {missing}')
    for column in required:
        df[column] = pd.to_numeric(df[column], errors='coerce')
    df = df.dropna(subset=required).sort_values('elapsed_s')
    return df

def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--data-dir', type=Path, default=DEFAULT_DIR)
    parser.add_argument('--baseline03', type=Path)
    parser.add_argument('--baseline04', type=Path)
    parser.add_argument('--seconds', type=float, default=200.0)
    args = parser.parse_args()
    csv03 = args.baseline03 or latest_csv(args.data_dir, 'baseline03_shape')
    csv04 = args.baseline04 or latest_csv(args.data_dir, 'baseline04_visit_shape')
    df03 = read_csv(csv03)
    df04 = read_csv(csv04)
    time_limit = min(args.seconds, df03.elapsed_s.max(), df04.elapsed_s.max())
    a = df03[df03.elapsed_s <= time_limit]
    b = df04[df04.elapsed_s <= time_limit]
    if a.empty or b.empty:
        raise ValueError('No rows in common interval')
    print('Baseline 03:', csv03)
    print('Baseline 04:', csv04)
    print(f'比較時間: {time_limit:.1f}秒（両方のCSVにある時刻まで）')
    print(f'Baseline 03: {a.coverage_rate.iloc[-1] * 100:.2f}% / {int(a.visited_cells.iloc[-1])}マス')
    print(f'Baseline 04: {b.coverage_rate.iloc[-1] * 100:.2f}% / {int(b.visited_cells.iloc[-1])}マス')
    print(f'差: {(b.coverage_rate.iloc[-1] - a.coverage_rate.iloc[-1]) * 100:+.2f}ポイント')
    for column, name in [
        ('guidance_decisions', '誘導判定回数'),
        ('guidance_turns', '訪問履歴による旋回回数'),
        ('obstacle_avoidances', '障害物回避回数'),
        ('edge_avoidances', '床端回避回数'),
        ('physical_stuck_recoveries', '物理的行き詰まり脱出回数'),
    ]:
        if column in b.columns:
            print(f'{name}: {int(b[column].iloc[-1])}')
    for column, filename, title in [
        ('coverage_rate', 'baseline03_04_coverage.png', 'Coverage: ShapeCast vs Visit guidance'),
        ('new_rate_30s', 'baseline03_04_new_rate.png', 'New-cell rate (30s window)'),
    ]:
        plt.figure(figsize=(10, 5))
        plt.plot(a.elapsed_s, a[column] * 100, label='Baseline 03 / ShapeCast')
        plt.plot(b.elapsed_s, b[column] * 100, label='Baseline 04 / Visit guidance + ShapeCast')
        plt.xlabel('Time (s)')
        plt.ylabel('Rate (%)')
        plt.title(title)
        plt.ylim(0, 100)
        plt.grid(True)
        plt.legend()
        plt.tight_layout()
        output = args.data_dir / filename
        plt.savefig(output, dpi=150)
        print('保存:', output)
    plt.show()

if __name__ == '__main__':
    main()
