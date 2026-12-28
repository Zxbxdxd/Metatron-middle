"""Run receipts are additive. Never overwrite an earlier result."""
from dataclasses import asdict, is_dataclass
from pathlib import Path
import hashlib
import json


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as src:
        for block in iter(lambda:src.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(Path(path).read_bytes())


def plain(x):
    if is_dataclass(x):
        return asdict(x)
    if hasattr(x, 'tolist'):
        return x.tolist()
    if isinstance(x, Path):
        return str(x)
    if isinstance(x, set):
        return sorted(x)
    raise TypeError(type(x).__name__)


def save(path, data):
    payload = json.dumps(data, default=plain, ensure_ascii=False, indent=2, allow_nan=False)
    with Path(path).open('x') as f:
        f.write(payload+'\n')


def sources():
    return {f.name:sha(f) for f in sorted(Path(__file__).resolve().parent.glob("*.py"))}

def inference_receipt(folder):
    """Provider self-times exclude pre/post work on the calling computer.
    The providers may include copying and synchronization. These counters
    are for attribution only, never used as additional waits.
    """
    receipt = {}
    for name in ('sam3', 'wapr'):
        record = read(Path(folder)/(name+'.json'))
        value = record.get('elapsed_s')
        receipt[name+'_service_s'] = None if value is None else float(value)
    if None not in receipt.values():
        receipt['provider_total_s'] = sum(receipt.values())
    return receipt

