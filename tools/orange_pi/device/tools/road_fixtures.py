"""Opt-in public evaluation fixtures for this developer kit. Never imported by the server."""

import argparse
import concurrent.futures
import hashlib
import json
import os
import re
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'baseline/validation'
BASE = 'https://s3.amazonaws.com/images.cocodataset.org/'
SHA = 'e8c7f7908f1d7278341fae127d0da654f102f11bd7b21d8aeefa635b8c810b6f'
CATEGORIES = {1, 2, 3, 4, 6, 8, 10, 13}


def obtain(url, dest, limit):
    subprocess.run(
        [
            'curl',
            '--proto',
            '=https',
            '-fsS',
            '--retry',
            '2',
            '--max-time',
            '240',
            '--max-filesize',
            str(limit),
            '--output',
            str(dest),
            url,
        ],
        check=True,
    )


def pick():
    metadata = DATA / 'instances_val2017.json'
    if not metadata.exists():
        with tempfile.TemporaryDirectory(dir=DATA) as tmp:
            archive = Path(tmp) / 'archive.zip'
            obtain(BASE + 'annotations/annotations_trainval2017.zip', archive, 252907541)
            with ZipFile(archive) as z:
                if z.getinfo('annotations/instances_val2017.json').file_size != 19987840:
                    raise ValueError('Unexpected annotation size')
                contents = z.read('annotations/instances_val2017.json')
            if hashlib.sha256(contents).hexdigest() != SHA:
                raise ValueError('Unknown annotations')
            metadata.write_bytes(contents)
    contents = metadata.read_bytes()
    if hashlib.sha256(contents).hexdigest() != SHA:
        raise ValueError('Annotation drift')
    labels = json.loads(contents)
    by_image = defaultdict(list)
    for ann in labels['annotations']:
        k = ann['category_id']
        if k in CATEGORIES:
            by_image[ann['image_id']].append(dict(category=k, xywh=ann['bbox'], crowd=ann['iscrowd']))
    excludes = {s.split()[1] for s in (ROOT / 'calibration.sha256').read_text().splitlines()}
    cases = []
    negative = 0
    for image in sorted(labels['images'], key=lambda im: im['id']):
        if image['license'] != 4 or image['width'] <= image['height'] or image['file_name'] in excludes:
            continue
        boxes = by_image[image['id']]
        if not any(a['category'] != 1 for a in boxes):
            if boxes or negative == 16:
                continue
            negative += 1
        cases.append(
            dict(
                file=image['file_name'],
                source=image['flickr_url'],
                size=[image['width'], image['height']],
                annotations=boxes,
            )
        )
    if len(cases) != 137 or negative != 16:
        raise ValueError('Unexpected evaluation selection')
    return cases


def fetch(case):
    name = case['file']
    if not re.fullmatch('[0-9]{12}\\.jpg', name):
        raise ValueError('Invalid filename')
    path = DATA / name
    if not path.exists():
        with tempfile.TemporaryDirectory(dir=DATA) as tmp:
            work = Path(tmp) / name
            obtain(BASE + 'val2017/' + name, work, 8000000)
            if work.read_bytes()[:2] != b'\xff\xd8':
                raise ValueError('Expected JPEG')
            os.link(work, path)
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if (
        digest in (ROOT / 'calibration.sha256').read_text()
        or digest in (ROOT / 'fixtures.sha256').read_text()
    ):
        raise ValueError('Test image reused')
    case['sha256'] = digest
    return case


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--download', required=True, action='store_true')
    parser.parse_args()
    os.umask(0o077)
    DATA.mkdir(parents=True, exist_ok=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
        cases = list(pool.map(fetch, pick()))
    if len(set(c['sha256'] for c in cases)) != len(cases):
        raise ValueError('Duplicate images')
    out = DATA / 'validation.json'
    document = json.dumps(
        dict(
            annotations='COCO Consortium 2017, CC BY 4.0, https://cocodataset.org/#termsofuse',
            images='COCO license 4, https://creativecommons.org/licenses/by/2.0/ see individual Flickr records',
            cases=cases,
        ),
        sort_keys=True,
        separators=(',', ':'),
    ).encode()
    if out.exists() and out.read_bytes() != document:
        raise ValueError('Evaluation set changed')
    out.write_bytes(document)
    print(len(cases), hashlib.sha256(document).hexdigest())
