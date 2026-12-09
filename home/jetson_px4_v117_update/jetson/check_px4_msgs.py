"""Compare the safety message contracts with the Jetson px4_msgs source."""

import argparse
from pathlib import Path


def contract(path):
    return tuple(
        ' '.join(line.split())
        for text in path.read_text(encoding='utf-8-sig').splitlines()
        if (line := text.split('#', 1)[0].strip())
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('px4_msgs', type=Path)
    args = parser.parse_args()
    references = Path(__file__).with_name('v117_reference_msgs')
    mismatches = []
    for reference in sorted(references.glob('*.msg')):
        actual = args.px4_msgs / 'msg' / reference.name
        if not actual.is_file() or contract(actual) != contract(reference):
            mismatches.append(reference.name)
    if mismatches:
        print('Check these message definitions against the actual Pixhawk firmware:')
        print('\n'.join(mismatches))
        return 1
    print('Core message definitions match upstream PX4 v1.17.0.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
