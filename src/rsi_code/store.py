"""Content-addressed immutable artifacts and external append-only attempt evidence."""

import gzip
from bisect import bisect_right
import hashlib
import json
import os
import tempfile
import time
import uuid
import zlib
from pathlib import Path

from .contracts import canonical, digest


class Store:
    def __init__(self, root, *, compact=False):
        self.root = Path(root).resolve()
        # Only a newly created experiment opts in. Libraries, frozen execution
        # and callers opening an existing directory keep their write policy.
        self.compact = compact
        (self.root / "objects").mkdir(parents=True, exist_ok=True)

    def put(self, value):
        content = canonical(value).encode("utf-8")
        ident = hashlib.sha256(content).hexdigest()
        raw = content + b"\n"
        path = self.root / "objects" / (ident + ".json")
        if path.with_suffix(".json.gz").is_file():
            if canonical(self.read_verified(ident)).encode("utf-8") != content:
                raise ValueError("Artifact integrity failure")
            return ident
        if path.is_file():
            if path.read_bytes() != raw:
                raise ValueError("Artifact integrity failure")
            return ident
        # Historical replay and export tools open these JSON files directly.
        # Other large payloads (including native snapshots) use the existing
        # lossless encoding. The ID always covers the original canonical bytes.
        direct = isinstance(value, dict) and (
            'program_version' in value or 'stages' in value or 'snapshot' in value
            or value.get('kind') in ('atomic_intent', 'atomic_result', 'atomic_exception'))
        if self.compact and len(raw) >= 32768 and not direct:
            encoded = gzip.compress(raw, compresslevel=1, mtime=0)
            if len(encoded) < len(raw):
                raw = encoded
                path = path.with_suffix('.json.gz')
        with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".object-") as staged:
            staged.write(raw)
            staged.flush()
            os.fsync(staged.fileno())
            try:
                os.link(staged.name, path)
            except FileExistsError:
                if path.read_bytes() != raw:
                    raise ValueError("Artifact integrity failure")
        return ident

    def read_verified(self, ident):
        return self.read_artifact(self.root, ident)

    @staticmethod
    def read_artifact(root, ident):
        """Verify an immutable artifact without expanding checkpoint variables."""
        if not isinstance(ident, str) or len(ident) != 64 or any(c not in "0123456789abcdef" for c in ident):
            raise ValueError("Invalid artifact digest")
        path = Path(root) / "objects" / (ident + ".json")
        try:
            value = json.loads(path.read_bytes())
        except FileNotFoundError:
            try:
                with gzip.open(path.with_suffix(".json.gz"), "rb") as compressed:
                    value = json.load(compressed)
            except (EOFError, zlib.error) as exc:
                # Keep the historical OSError contract for a broken gzip stream.
                # A readable JSON object with the wrong digest is still a ValueError.
                raise gzip.BadGzipFile("Compressed artifact integrity failure") from exc
        if digest(value) != ident:
            raise ValueError("Artifact integrity failure")
        return value

    def copy_objects_to(self, destination):
        """Include both encodings and copy the hashed, unexpanded checkpoint."""
        ids = {p.name.removesuffix('.gz').removesuffix('.json')
               for p in (self.root / 'objects').iterdir()
               if p.name.endswith(('.json', '.json.gz'))}
        for ident in sorted(ids):
            if destination.put(self.read_verified(ident)) != ident:
                raise ValueError('Evidence object changed')
        return len(ids)

    def get(self, ident):
        value = self.read_verified(ident)
        # Checkpoints retain a manifest of immutable variables, never a mutable alias.
        if (isinstance(value, dict) and value.get('schema_version') == 1
                and 'snapshot' in value and 'orchestration' in value
                and 'context_manifest' in value and 'context' not in value):
            value['context'] = self.load_context(value.pop('context_manifest'))
        return value

    def save_context(self, context):
        # Per-variable hashes deduplicate trajectories across cells and branches.
        entries = {key: self.put(item) for key, item in context.items()}
        return self.put(dict(schema='rsi-context/1', entries=entries))

    def load_context(self, ref):
        manifest = self.get(ref)
        if manifest.get('schema') != 'rsi-context/1':
            raise ValueError('Invalid context manifest')
        return {k:self.get(v) for k,v in manifest['entries'].items()}

    def pack_record(self, record):
        entry = dict(record)
        if isinstance(entry.get('context'), dict):
            entry['context_manifest'] = self.save_context(entry.pop('context'))
        if isinstance(entry.get('result'), dict) and isinstance(entry['result'].get('context'), dict):
            result = entry['result'] = dict(entry['result'])
            result['context_manifest'] = self.save_context(result.pop('context'))
        return entry

    def unpack_record(self, entry):
        record = dict(entry)
        if 'context_manifest' in record:
            record['context'] = self.load_context(record.pop('context_manifest'))
        if isinstance(record.get('result'), dict) and 'context_manifest' in record['result']:
            result = record['result'] = dict(record['result'])
            result['context'] = self.load_context(result.pop('context_manifest'))
        return record

    def extend_trace(self, parent, previous_count, records):
        if parent is not None and not records:
            return parent
        return self.put({"schema": "rsi-orchestration-trace/2", "parent": parent,
                         "count": previous_count + len(records),
                         "records": [self.put(self.pack_record(r)) for r in records]})

    def trace_cursor(self, ident):
        return TraceCursor(self, ident)

    def read_trace(self, ident):
        # Explicit full export only. Runtime recovery uses a bounded cursor.
        return list(self.trace_cursor(ident))

    def event(self, kind, **values):
        event = {"event_id": uuid.uuid4().hex, "unix": time.time(), "kind": kind, **values}
        artifact = self.put(event)
        with (self.root / "events.jsonl").open("a") as f:
            f.write(canonical({"artifact": artifact, **event}) + "\n")
            f.flush()
            os.fsync(f.fileno())
        return artifact

    def events(self, kind=None):
        path = self.root / "events.jsonl"
        if not path.exists():
            return
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                row = json.loads(line)
                stored = self.get(row.pop("artifact"))
                if stored != row:
                    raise ValueError("Evidence log integrity failure")
                if kind is None or row["kind"] == kind:
                    yield row


class TraceCursor:
    """Index immutable chunks, including legacy lists, without retaining their payloads."""
    def __init__(self, store, head):
        self.store = store
        self.size = 0
        chunks, seen = [], set()
        expected = None
        while head is not None:
            if head in seen:
                raise ValueError("Cyclic orchestration trace")
            seen.add(head)
            node = store.get(head)
            if isinstance(node, list):
                count, length, parent = len(node), len(node), None
            elif (isinstance(node, dict) and node.get('schema') in
                  ('rsi-orchestration-trace/1','rsi-orchestration-trace/2')
                  and type(node.get('count')) is int and isinstance(node.get('records'), list)
                  and 'parent' in node):
                count, length, parent = node['count'], len(node['records']), node['parent']
            else:
                raise ValueError('Invalid orchestration trace')
            if expected is None:
                self.size = count
            elif expected != count:
                raise ValueError('Orchestration trace length mismatch')
            expected = count - length
            if expected < 0:
                raise ValueError('Orchestration trace length mismatch')
            if length:
                chunks.append((expected, head))
            head = parent
            del node
        if expected not in (None, 0):
            raise ValueError('Orchestration trace length mismatch')
        self.chunks = chunks[::-1]
        self.starts = [start for start,_ in self.chunks]

    def __len__(self):
        return self.size

    def __getitem__(self, index):
        if index < 0:
            index += self.size
        if not 0 <= index < self.size:
            raise IndexError(index)
        start, ref = self.chunks[bisect_right(self.starts, index)-1]
        chunk = self.store.get(ref)
        if isinstance(chunk, list):
            return chunk[index-start]
        item = chunk['records'][index-start]
        if chunk['schema']=='rsi-orchestration-trace/2':
            return self.store.unpack_record(self.store.get(item))
        return item
