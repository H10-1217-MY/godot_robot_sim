"""Compare 200-second Baseline 06 original vs delayed LOCAL->FRONTIER run."""
from pathlib import Path
import argparse
import pandas as pd
import matplotlib.pyplot as plt

ROOT = Path.home() / '.local/share/godot/app_userdata/robot_sim'


def select(folder: Path, pattern: str, seconds: float, exclude_delay: bool = False) -> Path:
    valid = []
    for f in folder.glob(pattern):
        if exclude_delay and 'delay' in f.name:
            continue
        try:
            d = pd.read_csv(f)
            t = pd.to_numeric(d['elapsed_s'], errors='coerce').max()
            if pd.notna(t) and t >= seconds:
                valid.append(f)
        except (KeyError, OSError, ValueError, pd.errors.ParserError):
            continue
    if not valid:
        raise FileNotFoundError(f'{seconds:g}秒以上のCSVがありません: {pattern}')
    return max(valid, key=lambda f: f.stat().st_mtime)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--data-dir', type=Path, default=ROOT)
    p.add_argument('--seconds', type=float, default=200)
    p.add_argument('--original', type=Path, help='元のBaseline06 CSVを明示指定')
    p.add_argument('--delayed', type=Path, help='連続判定版CSVを明示指定')
    args = p.parse_args()
    original = args.original or select(args.data_dir, 'exploration_baseline06_hybrid_shape_*.csv', args.seconds, True)
    delayed = args.delayed or select(args.data_dir, 'exploration_baseline06_hybrid_shape_delay25_*.csv', args.seconds)
    runs = [('Baseline 06 / original', original), ('Baseline 06 / delay 2.5s', delayed)]
    series = []
    for label, f in runs:
        d = pd.read_csv(f)
        d['elapsed_s'] = pd.to_numeric(d['elapsed_s'], errors='coerce')
        d = d[d.elapsed_s <= args.seconds].sort_values('elapsed_s')
        for col in ['coverage_rate', 'new_rate_30s', 'visited_cells']:
            d[col] = pd.to_numeric(d[col], errors='coerce')
        d = d.dropna(subset=['elapsed_s', 'coverage_rate', 'new_rate_30s'])
        if d.empty:
            raise ValueError(f'比較データがありません: {f}')
        row = d.iloc[-1]
        if row.elapsed_s < args.seconds:
            raise ValueError(f'{label} に {args.seconds:g}秒時点の行がありません')
        switches = int(row.hybrid_switches) if 'hybrid_switches' in d.columns else '不明'
        print(f'{label}: 探索率 {row.coverage_rate*100:.2f}% / {int(row.visited_cells)}マス / 切替 {switches} 回')
        print(' ', f)
        series.append((label, d))
    for col, title, dest in [
        ('coverage_rate', 'Coverage: Baseline 06 original vs delay', 'baseline06_delay_coverage.png'),
        ('new_rate_30s', 'New-cell rate: Baseline 06 original vs delay', 'baseline06_delay_new_rate.png'),
    ]:
        fig, ax = plt.subplots(figsize=(10, 5))
        for label, d in series:
            ax.plot(d.elapsed_s, d[col] * 100, label=label)
        ax.set(xlabel='Elapsed time (s)', ylabel='Rate (%)', ylim=(0, 100), title=title)
        ax.grid(True)
        ax.legend()
        fig.tight_layout()
        out = args.data_dir / dest
        fig.savefig(out, dpi=150)
        print('保存:', out)
    fig, ax = plt.subplots(figsize=(10, 3))
    for label, d in series:
        if 'hybrid_mode' in d.columns:
            ax.step(d.elapsed_s, pd.to_numeric(d.hybrid_mode, errors='coerce'), where='post', label=label)
    ax.set(xlabel='Elapsed time (s)', ylabel='Mode', ylim=(-0.2, 1.2), yticks=[0, 1], yticklabels=['LOCAL', 'FRONTIER'], title='Mode changes')
    ax.legend()
    ax.grid(True)
    fig.tight_layout()
    out = args.data_dir / 'baseline06_delay_mode.png'
    fig.savefig(out, dpi=150)
    print('保存:', out)
    plt.show()

if __name__ == '__main__':
    main()
