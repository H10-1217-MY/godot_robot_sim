"""Compare Baseline07 and 08 in the same dead-end scene."""
import argparse
from pathlib import Path
import pandas as pd
import matplotlib.pyplot as plt

MODES = {
    'Baseline 07': 'baseline07_hybrid_shape_delay25_recovery',
    'Baseline 08': 'baseline08_hybrid_shape_delay25_memory',
}
FIELDS = ['elapsed_s', 'visited_cells', 'coverage_rate', 'new_rate_30s',
          'frontier_goal_recoveries', 'frontier_failed_goal_unique_count',
          'frontier_repeated_goal_failures', 'frontier_replans',
          'frontier_goals_selected', 'hybrid_switches']
REQUIRED = FIELDS[:5]

def read_run(path, seconds):
    df = pd.read_csv(path)
    missing = set(REQUIRED) - set(df.columns)
    if missing:
        raise ValueError(f'Missing columns: {sorted(missing)}')
    for key in FIELDS:
        if key in df:
            df[key] = pd.to_numeric(df[key], errors='coerce')
    df = df.dropna(subset=REQUIRED).sort_values('elapsed_s')
    df = df.drop_duplicates('elapsed_s', keep='last')
    if not df.elapsed_s.eq(seconds).any():
        raise ValueError(f'No record at {seconds:g} seconds')
    return df[df.elapsed_s <= seconds].copy()

def select_run(folder, mode, seconds, explicit=None):
    if explicit:
        return explicit, read_run(explicit, seconds)
    pattern = f'exploration_env_03_deadend_{mode}_*.csv'
    for path in sorted(folder.glob(pattern), key=lambda p: (p.stat().st_mtime, p.name), reverse=True):
        try:
            return path, read_run(path, seconds)
        except (ValueError, OSError, KeyError) as exc:
            print(f'Skip {path.name}: {exc}')
    raise SystemExit(f'対象CSVがありません（{seconds:g}秒の記録が必要）: {folder / pattern}')

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-dir', type=Path, default=Path.home()/'.local/share/godot/app_userdata/robot_sim')
    parser.add_argument('--seconds', type=float, default=300)
    parser.add_argument('--b07', type=Path)
    parser.add_argument('--b08', type=Path)
    parser.add_argument('--no-show', action='store_true')
    args = parser.parse_args()
    runs = {label: select_run(args.data_dir, mode, args.seconds, explicit)
            for (label, mode), explicit in zip(MODES.items(), [args.b07, args.b08])}
    rows = []
    for label, (path, df) in runs.items():
        print(f'{label}: {path.name}')
        for sec in sorted({200., args.seconds}):
            at = df[df.elapsed_s.eq(sec)]
            if at.empty:
                continue
            row = at.iloc[0]
            out = {'baseline': label, 'elapsed_s': sec, 'visited_cells': int(row.visited_cells),
                   'coverage_pct': round(row.coverage_rate * 100, 4), 'csv_file': path.name}
            for key in FIELDS[4:]:
                out[key] = int(row[key]) if key in row and pd.notna(row[key]) else None
            rows.append(out)
    summary = pd.DataFrame(rows)
    print(summary.drop(columns='csv_file').to_string(index=False, na_rep='N/A'))
    outdir = args.data_dir / 'failure_memory_comparison'
    outdir.mkdir(parents=True, exist_ok=True)
    summary.to_csv(outdir/'summary.csv', index=False)
    for metric, title, ylabel, scale, filename in [
        ('coverage_rate', 'Coverage: Baseline 07 vs 08', 'Coverage (%)', 100, 'coverage.png'),
        ('new_rate_30s', 'New-cell entry ratio (last 30 s)', 'New-cell entry ratio (%)', 100, 'new_rate.png'),
        ('frontier_goal_recoveries', 'Cumulative goal failures', 'Failures', 1, 'goal_failures.png'),
        ('frontier_repeated_goal_failures', 'Cumulative repeated goal failures', 'Repeated failures', 1, 'repeated_failures.png'),
    ]:
        available = {label: df for label, (_,df) in runs.items() if metric in df and df[metric].notna().any()}
        if not available:
            print(f'Skip {metric}: N/A')
            continue
        fig, ax = plt.subplots(figsize=(9,5))
        for label, df in available.items():
            if scale == 1:
                ax.step(df.elapsed_s, df[metric], where='post', label=label)
            else:
                ax.plot(df.elapsed_s, df[metric]*scale, label=label)
        if scale == 100:
            ax.set_ylim(0,100)
        else:
            ax.set_ylim(bottom=0)
        ax.set(xlabel='Elapsed time (s)', ylabel=ylabel, title=title, xlim=(0,args.seconds))
        ax.grid(alpha=.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(outdir/filename, dpi=160)
        if args.no_show:
            plt.close(fig)
    print(f'保存先: {outdir}')
    if not args.no_show:
        plt.show()

if __name__ == '__main__':
    main()
