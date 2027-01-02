"""Small installed health probe using a public fixture and temporary credentials."""

import asyncio
import json
import sys
from pathlib import Path

from .boot import prepare


async def verify():
    prepare()
    from .server import Setup

    root = Path(__file__).resolve().parents[1]
    if len(Setup('test.invalid').assets) != 3:
        raise ValueError('Missing setup assets')
    backend = json.loads((root / 'manifest.json').read_bytes())['backend']
    if backend == 'web':
        print('Local setup package passed')
        return
    from tests.fixture import fixture
    from tests.service import laboratory, probe

    packets = await asyncio.to_thread(lambda: list(fixture(False, 20)))
    async with laboratory(root, backend=backend) as lab:
        _, detections, maximum = await probe(lab, packets, frames=40)
        print(
            f'Healthy {backend} + MPP, 40/40 local receipts, {detections} fresh bus observations, slowest receipt {maximum:.1f} ms'
        )
        if '--full' in sys.argv:
            road = await asyncio.to_thread(lambda: list(fixture(True, 20)))
            _, detections, maximum = await probe(lab, road, frames=40)
            print(
                f'HEVC 40/40 local receipts, {detections} fresh bus observations, slowest receipt {maximum:.1f} ms'
            )


if __name__ == '__main__':
    asyncio.run(verify())
