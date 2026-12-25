"""Build a browser replay from completed ROS experiments."""
import json
from run import BLOCKS, DISTANCE, DT, ROOT


def render():
    data = dict(blocks=BLOCKS, dt=DT, distance=DISTANCE, seed=42, stats={}, ego=True)
    for case in ('wall', 'slow', 'follow'):
        source = ROOT/'.ego'/f'{case}.json'
        if source.exists():
            result = json.loads(source.read_text())
            data[case] = result['rows']
            data['stats'][case] = result['stats']
    if not data['stats']:
        raise ValueError('Run a scenario first')
    page = (ROOT/'view.html').read_text().replace('/*DATA*/', json.dumps(
        data, separators=(',', ':'), allow_nan=False))
    (ROOT/'ego_replay.html').write_text(page)


if __name__ == '__main__':
    render()
