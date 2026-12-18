"""Minimal PX4 ULog reader (no pyulog needed).

Reads the definitions ('F'), subscriptions ('A'), data ('D') and parameters ('P') of a .ulg file and returns
each topic as a dict of numpy arrays. Enough for the tilt fit (vehicle_attitude, vehicle_local_position,
setpoints); not a full replacement for pyulog (no logged strings, dropouts or appended data).

    log = read_ulog("log_12.ulg", topics={"vehicle_attitude", "vehicle_local_position"})
    att = log.topic("vehicle_attitude")        # {"timestamp": (n,), "q[0]": (n,), ...}
"""
from __future__ import annotations

import struct

import numpy as np

_BASIC = {
    "int8_t": "i1", "uint8_t": "u1", "int16_t": "<i2", "uint16_t": "<u2",
    "int32_t": "<i4", "uint32_t": "<u4", "int64_t": "<i8", "uint64_t": "<u8",
    "float": "<f4", "double": "<f8", "bool": "u1", "char": "S1",
}
_SIZE = {"int8_t": 1, "uint8_t": 1, "int16_t": 2, "uint16_t": 2, "int32_t": 4, "uint32_t": 4,
         "int64_t": 8, "uint64_t": 8, "float": 4, "double": 8, "bool": 1, "char": 1}


class ULog:
    def __init__(self):
        self.formats = {}      # name -> list[(type, count, field)]
        self.subs = {}         # msg_id -> (name, multi_id)
        self.raw = {}          # msg_id -> list[bytes]
        self.params = {}
        self.info = {}
        self._cache = {}

    # ------------------------------------------------------------ layout
    def _flat(self, name, prefix=""):
        """Flattened (field_name, numpy dtype str, offset) for a message type, plus its size."""
        out, off = [], 0
        fields = self.formats[name]
        # trailing padding is not logged
        while fields and fields[-1][2].startswith("_padding"):
            fields = fields[:-1]
        for typ, cnt, fname in fields:
            n = cnt or 1
            for k in range(n):
                fn = f"{prefix}{fname}[{k}]" if cnt else f"{prefix}{fname}"
                if typ in _BASIC:
                    if not fname.startswith("_padding"):
                        out.append((fn, _BASIC[typ], off))
                    off += _SIZE[typ]
                else:
                    sub, sz = self._flat(typ, fn + ".")
                    out += [(a, b, c + off) for a, b, c in sub]
                    off += sz
        return out, off

    def topic(self, name, multi_id=0):
        key = (name, multi_id)
        if key in self._cache:
            return self._cache[key]
        ids = [i for i, (n, m) in self.subs.items() if n == name and m == multi_id]
        if not ids or not any(self.raw.get(i) for i in ids):
            return None
        fields, size = self._flat(name)
        blobs = [b for i in ids for b in self.raw.get(i, []) if len(b) >= size]
        buf = b"".join(b[:size] for b in blobs)
        dt = np.dtype({"names": [f[0] for f in fields], "formats": [f[1] for f in fields],
                       "offsets": [f[2] for f in fields], "itemsize": size})
        arr = np.frombuffer(buf, dtype=dt)
        d = {f[0]: np.asarray(arr[f[0]]) for f in fields}
        if "timestamp" in d:
            o = np.argsort(d["timestamp"], kind="stable")
            d = {k: v[o] for k, v in d.items()}
        self._cache[key] = d
        return d

    def topic_names(self):
        return sorted({n for n, _ in self.subs.values()})


def read_ulog(path, topics=None):
    """Parse a ULog file. topics: optional set of topic names to keep (others are skipped)."""
    with open(path, "rb") as f:
        data = f.read()
    if data[:7] != b"ULog\x01\x12\x35":
        raise ValueError(f"{path}: not a ULog file")
    log = ULog()
    pos, n = 16, len(data)
    keep_ids = set()
    while pos + 3 <= n:
        size, typ = struct.unpack_from("<HB", data, pos)
        pos += 3
        if pos + size > n:
            break
        body = data[pos:pos + size]
        pos += size
        t = chr(typ)
        if t == "D":
            mid = struct.unpack_from("<H", body)[0]
            if mid in keep_ids:
                log.raw.setdefault(mid, []).append(body[2:])
        elif t == "F":
            s = body.decode("ascii", "replace")
            name, _, rest = s.partition(":")
            fl = []
            for item in rest.split(";"):
                item = item.strip()
                if not item:
                    continue
                typ_s, fname = item.split(" ", 1)
                cnt = 0
                if "[" in typ_s:
                    typ_s, c = typ_s[:-1].split("[")
                    cnt = int(c)
                fl.append((typ_s, cnt, fname))
            log.formats[name] = fl
        elif t == "A":
            multi, mid = struct.unpack_from("<BH", body)
            name = body[3:].decode("ascii", "replace")
            log.subs[mid] = (name, multi)
            if topics is None or name in topics:
                keep_ids.add(mid)
        elif t in "PI":
            kl = body[0]
            key = body[1:1 + kl].decode("ascii", "replace")
            val = body[1 + kl:]
            typ_s, _, kname = key.partition(" ")
            base = typ_s.split("[")[0]
            v = val
            if base in ("int32_t", "float", "double", "uint32_t", "int64_t", "uint64_t", "uint8_t", "int8_t", "uint16_t", "int16_t", "bool"):
                try:
                    v = np.frombuffer(val, dtype=_BASIC[base])[0].item()
                except Exception:
                    v = val
            elif base == "char":
                v = val.decode("ascii", "replace")
            (log.params if t == "P" else log.info)[kname] = v
    return log
