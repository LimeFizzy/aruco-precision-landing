"""Minimal PX4 ULog reader (numpy only). Reads selected fields of selected topics
(multi-instance 0) into numpy arrays: read(path, {"vehicle_local_position": ["timestamp", "z"]})."""
import struct

import numpy as np

BASIC = {"int8_t": "b", "uint8_t": "B", "bool": "?", "char": "s", "int16_t": "h", "uint16_t": "H",
         "int32_t": "i", "uint32_t": "I", "int64_t": "q", "uint64_t": "Q", "float": "f", "double": "d"}


def read(path, want):
    data = open(path, "rb").read()
    formats, subs, out, i = {}, {}, {k: [] for k in want}, 16  # 16-byte file header

    def layout(name):
        """(field, struct code, count, byte offset) for every basic field, nested types flattened."""
        lay, off = [], 0
        for ftype, fname in formats[name]:
            n = 1
            if "[" in ftype:
                ftype, n = ftype[:ftype.index("[")], int(ftype[ftype.index("[") + 1:-1])
            if ftype in BASIC:
                lay.append((fname, BASIC[ftype], n, off))
                off += struct.calcsize("<" + BASIC[ftype]) * n
            else:
                sub, sz = layout(ftype)
                for k in range(n):
                    lay += [(f"{fname}[{k}].{a}", c, m, off + k * sz + o) for a, c, m, o in sub]
                off += sz * n
        return lay, off

    while i + 3 <= len(data):
        size, typ = struct.unpack_from("<HB", data, i)
        body = data[i + 3:i + 3 + size]
        if typ == ord("F"):    # format definition
            name, rest = body.decode(errors="replace").split(":", 1)
            formats[name] = [tuple(f.split(" ", 1)) for f in rest.split(";") if f]
        elif typ == ord("A"):  # subscription: message id -> topic
            multi, mid = struct.unpack_from("<BH", body, 0)
            name = body[3:].decode()
            if name in want and multi == 0:
                lay, _ = layout(name)
                fields = {a: (c, o) for a, c, m, o in lay if a in want[name]}
                subs[mid] = (name, [fields[f] for f in want[name]])
        elif typ == ord("D"):  # data
            mid = struct.unpack_from("<H", body, 0)[0]
            if mid in subs:
                name, fl = subs[mid]
                try:  # field offsets work even when trailing padding is not logged
                    out[name].append([struct.unpack_from("<" + c, body[2:], o)[0] for c, o in fl])
                except struct.error:
                    pass
        i += 3 + size
    return {k: np.array(v, dtype=float) for k, v in out.items()}
