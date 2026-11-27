"""Run individual acceptance cases or the full bounded matrix on CPU."""
import argparse
import json
from pathlib import Path

from . import geometry, insertion, transmission


def main():
    cases = ('geometry', 'transmission', *insertion.CASES)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('all', *cases), default='all')
    parser.add_argument('--out', type=Path, default=Path('artifacts/assembly'))
    parser.add_argument('--xml', type=Path, help='export just the selected insertion fixture')
    args = parser.parse_args()
    if args.xml:
        if args.case not in insertion.CASES:
            parser.error('--xml needs an insertion --case')
        args.xml.parent.mkdir(parents=True, exist_ok=True)
        args.xml.write_text(insertion.scene(args.case))
        return 0
    args.out.mkdir(parents=True, exist_ok=True)
    results = {}
    for case in cases if args.case == 'all' else (args.case,):
        if case == 'geometry':
            result = geometry.run(args.out)
        elif case == 'transmission':
            result = transmission.run(args.out)
        else:
            result = insertion.run(case, args.out)
        results[case] = result
        out_json = args.out / f'{case}.result.json'
        out_json.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(f"{sum(r['passed'] for r in results.values())}/{len(results)} cases passed in {args.out}")
    return int(not all(r['passed'] for r in results.values()))


if __name__ == '__main__':
    raise SystemExit(main())
