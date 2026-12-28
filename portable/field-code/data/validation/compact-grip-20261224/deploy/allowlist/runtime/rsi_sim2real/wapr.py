"""Read-only WAPR priors for the two OneCode observation adapters."""
from __future__ import annotations

from dataclasses import dataclass
import json


@dataclass(frozen=True)
class MeasuredProfile:
    """The tabletop adapter passes a world-frame WAPR prior to each fit."""
    episode: object
    key: str
    model: object

    def refine(self, points, prior, eye):
        measured = self.episode.wapr_pose(self.key, prior)
        return self.model.refine(points, measured, eye)


@dataclass(frozen=True)
class _Receipt:
    payload: bytes

    def read_bytes(self):
        return self.payload


class MeasuredFrame:
    """Provide a single consistent camera-frame prior to all readers of one shot.

    The existing signed fitters read (frame / 'wapr.json').read_bytes().
    Keep the original receipt and hash on disk and change only this read view.
    """
    def __init__(self, folder, episode):
        self.folder = folder
        receipt = json.loads((folder / 'wapr.json').read_bytes())
        for key, detection in receipt['output'].items():
            if isinstance(detection, dict) and detection.get('camera_T_object') is not None:
                pose = episode.wapr_pose(key, detection['camera_T_object'])
                detection['camera_T_object'] = pose.tolist()
        self._wapr = _Receipt(json.dumps(receipt, separators=(',', ':')).encode())

    def __truediv__(self, name):
        return self._wapr if name == 'wapr.json' else self.folder / name
