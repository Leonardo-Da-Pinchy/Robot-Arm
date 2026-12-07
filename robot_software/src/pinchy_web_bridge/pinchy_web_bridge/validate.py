"""drawing_job v1 checks: the shared JSON Schema plus the checks beyond it.

The rules are in interfaces/drawing_job/README.md. The web server runs the same
checks; the Jetson runs them again and never trusts the server's result.
"""
import hashlib
import json
import math
from pathlib import Path

import jsonschema

SCHEMAS = Path(__file__).resolve().parent / 'schemas'
MAX_BYTES = 256 * 1024
MAX_DRAW_MM = 3000.
MIN_SPACING_MM = .2
STATS_TOLERANCE_MM = .1
_validators = {}


def canonical(data):
    """As the website: keys sorted, no whitespace; NaN and infinity raise ValueError."""
    return json.dumps(data, sort_keys=True, separators=(',', ':'), ensure_ascii=False, allow_nan=False)


def content_hash(job):
    return hashlib.sha256(canonical({k: v for k, v in job.items() if k != 'content_sha256'}).encode()).hexdigest()


def validator(name):
    if name not in _validators:
        schema = json.loads((SCHEMAS / name).read_text())
        jsonschema.Draft202012Validator.check_schema(schema)
        _validators[name] = jsonschema.Draft202012Validator(schema)
    return _validators[name]


def schema_errors(data, name):
    return [f"{'/'.join(map(str, e.absolute_path)) or '(top)'}: {e.message}"[:200]
            for e in sorted(validator(name).iter_errors(data), key=lambda e: list(map(str, e.absolute_path)))]


def stats(strokes):
    draw = sum(math.dist(a, b) for stroke in strokes for a, b in zip(stroke, stroke[1:]))
    travel = sum(math.dist(strokes[i][-1], strokes[i + 1][0]) for i in range(len(strokes) - 1))
    return dict(stroke_count=len(strokes), point_count=sum(map(len, strokes)), draw_length_mm=draw, travel_length_mm=travel)


def check_job(job, catalog, raw_size=None):
    """Return a list of reasons the job must be rejected; empty means accepted."""
    errors = schema_errors(job, 'drawing_job.v1.schema.json')
    if errors:
        return errors[:5]
    try:  # JSON allows no NaN or infinity, but Python's parser accepts them
        size = raw_size if raw_size is not None else len(canonical(job).encode())
        expected = content_hash(job)
    except ValueError:
        return ['Job contains a number that is not finite']
    if size > MAX_BYTES:
        return ['Job is larger than 256 KiB']
    if job['content_sha256'] != expected:
        return ['content_sha256 does not match the job']
    patch = next((p for p in catalog['patches'] if p['patch_id'] == job['target']['patch_id']), None)
    if job['target']['catalog_version'] != catalog['catalog_version']:
        errors.append('Job was made for catalog ' + job['target']['catalog_version'] + '; the robot has ' + catalog['catalog_version'])
    if patch is None:
        return errors + ['Unknown patch ' + job['target']['patch_id']]
    if not patch['enabled']:
        errors.append('Patch ' + patch['patch_id'] + ' is not enabled')
    if (job['target']['object'], job['target']['face']) != (patch['object'], patch['face']):
        errors.append('target.object and target.face do not match the patch')
    if list(job['extent_mm']) != list(patch['extent_mm']):
        errors.append('extent_mm does not match the patch')
    width, height = patch['extent_mm']
    for number, stroke in enumerate(job['strokes'], start=1):
        for u, v in stroke:
            if abs(u) > width / 2 or abs(v) > height / 2:
                errors.append(f'Stroke {number} leaves the patch')
                break
            if any(abs(c * 1000 - round(c * 1000)) > 1e-6 for c in (u, v)):
                errors.append(f'Stroke {number} has more than 3 decimal places')
                break
        if any(math.dist(a, b) < MIN_SPACING_MM - 1e-9 for a, b in zip(stroke, stroke[1:])):
            errors.append(f'Stroke {number} has points closer than 0.2 mm')
    measured = stats(job['strokes'])
    if measured['draw_length_mm'] > MAX_DRAW_MM:
        errors.append('Drawing is longer than 3000 mm')
    for key in ('stroke_count', 'point_count'):
        if job['stats'][key] != measured[key]:
            errors.append(f'stats.{key} does not match the strokes')
    for key in ('draw_length_mm', 'travel_length_mm'):
        if abs(job['stats'][key] - measured[key]) > STATS_TOLERANCE_MM:
            errors.append(f'stats.{key} does not match the strokes')
    return errors[:5]
