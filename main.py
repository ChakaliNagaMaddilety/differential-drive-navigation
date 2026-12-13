import argparse
from pathlib import Path
from navsim.simulation import run


def main():
    parser = argparse.ArgumentParser(description="Differential drive demo")
    parser.add_argument('--case', type=int, choices=[1, 2, 3], default=3)
    parser.add_argument('--report', action='store_true', help='Export all maps and exit')
    args = parser.parse_args()
    if args.report:
        import matplotlib
        matplotlib.use('Agg')
    from navsim.plot import render
    results = Path(__file__).parent / 'results'
    report = []
    for case in ([1, 2, 3] if args.report else [args.case]):
        path, frames, metrics = run(case)
        lines = [f'Map {case}'] + [
            f'{k}: {v:.4f}' if isinstance(v, float) else f'{k}: {v}'
            for k, v in metrics.items()]
        report.append('\n'.join(lines))
        print(report[-1])
        if args.report:
            results.mkdir(exist_ok=True)
            render(case, path, frames, results / f'map-{case}.png')
        else:
            render(case, path, frames)
    if args.report:
        (results/'performance_report.txt').write_text('\n\n'.join(report)+'\n', encoding='utf8')


if __name__ == '__main__':
    main()
