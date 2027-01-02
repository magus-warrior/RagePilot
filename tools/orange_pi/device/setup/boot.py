"""Start the web app from its own pinned wheel directory on this board."""

import asyncio
import sys
from pathlib import Path


def prepare():
    folder = Path(__file__).resolve().parent.parent / 'web'
    if not folder.is_dir():
        raise RuntimeError('Missing local web assets')
    sys.path.insert(0, str(folder))


if __name__ == '__main__':
    prepare()
    from .server import main

    asyncio.run(main())
