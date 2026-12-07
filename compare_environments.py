"""Compare 200-second Godot Baseline06 runs across three scene environments."""
from pathlib import Path
import argparse
import pandas as pd
import matplotlib.pyplot as plt

DEFAULT_DIR = Path.home() / '.local/share/godot/app_userdata/robot_sim'
ENVIRONMENTS = {
    'env_01_standard': 'Standard',
    'env_02_obstacles': 'Obstacles',
    'env_03_deadend': 'Dead end',
}
MODE = 'baseline06_hybrid_shape_delay25'

def select_file(folder, env, seconds):
    pattern = f'exploration_{env}_{MODE}_*.csv'
    candidates = []
    for p in folder.glob(pattern):
        try:
            df = pd.read_csv(p)
            t = pd.to_numeric(df['elapsed_s'], errors='coerce').max()
            if pd.notna(t) and t >= seconds:
                candidates.append((p.stat().st_mtime, p, df))
        except (OSError, KeyError, ValueError, pd.errors.ParserError):
            continue
    if not candidates:
        raise FileNotFoundError(f'{seconds}秒以上のCSVがありません: {folder / pattern}')
    _, path, df = max(candidates, key=lambda x: x[0])
    return path, df

def numeric(df, columns):
    for col in columns:
        if col in df.columns:
            df[col] = pd.to_numeric(df[col], errors='coerce')
    return df

def value(row, col):
    if col not in row.index or pd.isna(row[col]):
        return 'N/A'
    return str(int(row[col]))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data-dir', type=Path, default=DEFAULT_DIR)
    ap.add_argument('--seconds', type=float, default=200)
    args = ap.parse_args()
    datasets = {}
    for env, label in ENVIRONMENTS.items():
        path, df = select_file(args.data_dir, env, args.seconds)
        required = ['elapsed_s', 'visited_cells', 'coverage_rate', 'new_rate_30s']
        missing = [col for col in required if col not in df.columns]
        if missing:
            raise ValueError(f'{path.name}: 必要な列がありません: {missing}')
        df = numeric(df, required + [
            'hybrid_switches', 'hybrid_local_frames', 'hybrid_frontier_frames',
            'frontier_goals_selected', 'frontier_replans', 'guidance_turns',
            'obstacle_avoidances', 'edge_avoidances', 'physical_stuck_recoveries',
        ])
        df = df.dropna(subset=required).sort_values('elapsed_s')
        df = df[df.elapsed_s <= args.seconds].copy()
        if df.empty:
            raise ValueError(f'{path.name}: {args.seconds}秒以前のデータがありません')
        datasets[label] = (path, df)

    print(f'===== 3環境比較（{args.seconds:g}秒） =====')
    for label, (path, df) in datasets.items():
        last = df.iloc[-1]
        local = last.get('hybrid_local_frames', float('nan'))
        frontier = last.get('hybrid_frontier_frames', float('nan'))
        total = local + frontier
        share = f'{100*local/total:.1f}% / {100*frontier/total:.1f}%' if pd.notna(total) and total > 0 else 'N/A'
        print(f'\n{label}: {last.coverage_rate*100:.2f}% / {int(last.visited_cells)}マス (t={last.elapsed_s:g}s)')
        print(f'  CSV: {path.name}')
        print(f'  LOCAL / FRONTIERフレーム割合: {share}')
        for field in ['hybrid_switches','frontier_goals_selected','frontier_replans',
                      'guidance_turns','obstacle_avoidances','edge_avoidances','physical_stuck_recoveries']:
            print(f'  {field}: {value(last, field)}')

    for metric, title, output in [
        ('coverage_rate','Coverage by environment','env_comparison_coverage.png'),
        ('new_rate_30s','New-cell entry ratio by environment','env_comparison_new_rate.png'),
    ]:
        fig, ax = plt.subplots(figsize=(10,5))
        for label, (_, df) in datasets.items():
            ax.plot(df.elapsed_s, df[metric]*100, label=label)
        ax.set(xlabel='Elapsed time (s)',ylabel='Rate (%)',title=title,
               xlim=(0,args.seconds),ylim=(0,100))
        ax.grid(True)
        ax.legend()
        fig.tight_layout()
        dest = args.data_dir/output
        fig.savefig(dest,dpi=160)
        print('保存:', dest)

    # Side-by-side mode utilization shares based on sampled physics frame counters.
    labels, locals_, frontiers_ = [], [], []
    for label, (_, df) in datasets.items():
        row = df.iloc[-1]
        l = row.get('hybrid_local_frames', float('nan'))
        f = row.get('hybrid_frontier_frames', float('nan'))
        if pd.notna(l) and pd.notna(f) and l+f > 0:
            labels.append(label)
            locals_.append(100*l/(l+f))
            frontiers_.append(100*f/(l+f))
    if labels:
        fig, ax = plt.subplots(figsize=(9,4))
        ax.bar(labels, locals_, label='LOCAL')
        ax.bar(labels, frontiers_, bottom=locals_, label='FRONTIER')
        ax.set(ylabel='Share of control frames (%)', ylim=(0,100),
               title='Control-mode utilization by environment')
        ax.legend()
        fig.tight_layout()
        dest = args.data_dir/'env_comparison_modes.png'
        fig.savefig(dest,dpi=160)
        print('保存:',dest)
    plt.show()

if __name__ == '__main__':
    main()
