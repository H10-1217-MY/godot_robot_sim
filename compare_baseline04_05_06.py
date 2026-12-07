"""Compare latest Godot Baseline 04 / 05 / 06 CSV runs at a common duration."""
from pathlib import Path
import argparse
import pandas as pd
import matplotlib.pyplot as plt

DATA_DIR = Path.home() / '.local/share/godot/app_userdata/robot_sim'
LABELS = {
    '04': ('baseline04_visit_shape', 'Baseline 04 / Local visit'),
    '05': ('baseline05_frontier_shape', 'Baseline 05 / Frontier A*'),
    '06': ('baseline06_hybrid_shape', 'Baseline 06 / Hybrid'),
}


def latest(folder, prefix, min_seconds=200):
    matches = list(folder.glob(f'exploration_{prefix}_*.csv'))

    if not matches:
        raise FileNotFoundError(
            f'CSVがありません: {folder}/exploration_{prefix}_*.csv'
        )

    valid_files = []

    for file in matches:
        try:
            df = pd.read_csv(file)

            if 'elapsed_s' not in df.columns:
                continue

            max_time = pd.to_numeric(
                df['elapsed_s'],
                errors='coerce'
            ).max()

            if max_time >= min_seconds:
                valid_files.append(file)

        except (OSError, pd.errors.ParserError, ValueError):
            continue

    if not valid_files:
        raise FileNotFoundError(
            f'{prefix}: {min_seconds}秒以上のCSVがありません'
        )

    return max(valid_files, key=lambda p: p.stat().st_mtime)

def load_csv(path):
    df = pd.read_csv(path)
    mandatory = ['elapsed_s', 'coverage_rate', 'visited_cells', 'new_rate_30s']
    for col in mandatory:
        if col not in df.columns:
            raise ValueError(f'{path} に {col} がありません')
        df[col] = pd.to_numeric(df[col], errors='coerce')
    return df.dropna(subset=mandatory).sort_values('elapsed_s')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--data-dir', type=Path, default=DATA_DIR)
    p.add_argument('--seconds', type=float, default=200)
    p.add_argument('--baseline04', type=Path)
    p.add_argument('--baseline05', type=Path)
    p.add_argument('--baseline06', type=Path)
    args = p.parse_args()
    if args.seconds <= 0:
        p.error('--seconds は正の数を指定してください')
    data = {}
    for key, (prefix, label) in LABELS.items():
        specific = getattr(args, 'baseline' + key)
        f = specific or latest(args.data_dir, prefix, args.seconds)
        data[key] = (label, f, load_csv(f))
    cutoff = min([args.seconds] + [df.elapsed_s.max() for _, _, df in data.values()])
    if cutoff < args.seconds:
        print(f'注意: 最短実験が{cutoff:.1f}秒のため、200秒までの比較にはなりません')
    print(f'===== 比較結果（共通上限 {cutoff:.1f} 秒） =====')
    for key, (label, file, df) in data.items():
        part = df[df.elapsed_s <= cutoff]
        if part.empty:
            raise ValueError(f'{label}: 比較可能なレコードがありません')
        last = part.iloc[-1]
        print(f'{label}: {last.coverage_rate*100:.2f}% / {int(last.visited_cells)}マス (t={last.elapsed_s:.1f}s)')
        print(f'  {file}')
        if key == '06':
            for col in ['hybrid_switches', 'guidance_turns', 'frontier_goals_selected', 'frontier_replans', 'physical_stuck_recoveries']:
                if col in last.index:
                    print(f'  {col}: {int(last[col])}')
    for metric, title, output in [
        ('coverage_rate', 'Coverage: Baseline 04 vs 05 vs 06', 'baseline04_05_06_coverage.png'),
        ('new_rate_30s', 'New cell ratio: Baseline 04 vs 05 vs 06', 'baseline04_05_06_new_rate.png'),
    ]:
        fig, ax = plt.subplots(figsize=(10, 5))
        for _, (label, _, df) in data.items():
            part = df[df.elapsed_s <= cutoff]
            ax.plot(part.elapsed_s, 100 * part[metric], label=label)
        ax.set(xlabel='Elapsed time (s)', ylabel='Rate (%)', title=title, ylim=(0, 100))
        ax.legend()
        ax.grid(True)
        fig.tight_layout()
        dest = args.data_dir / output
        fig.savefig(dest, dpi=150)
        print('保存:', dest)
    # Hybrid mode timeline: 0 local, 1 frontier
    hybrid_df = data['06'][2]
    hybrid_df = hybrid_df[hybrid_df.elapsed_s <= cutoff]
    if 'hybrid_mode' in hybrid_df.columns:
        fig, ax = plt.subplots(figsize=(10, 2.5))
        ax.step(hybrid_df.elapsed_s, hybrid_df.hybrid_mode, where='post')
        ax.set(xlabel='Elapsed time (s)', ylabel='Mode', yticks=[0, 1], yticklabels=['LOCAL', 'FRONTIER'], ylim=(-0.2, 1.2), title='Baseline 06 mode changes')
        ax.grid(True)
        fig.tight_layout()
        dest = args.data_dir / 'baseline06_mode.png'
        fig.savefig(dest, dpi=150)
        print('保存:', dest)
    plt.show()


if __name__ == '__main__':
    main()
