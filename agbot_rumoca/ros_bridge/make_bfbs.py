#!/usr/bin/env python3
"""Write agbot_rumoca.bfbs, the message schema Rumoca's UDP link needs, with
nothing but the Python standard library.

Rumoca's external interface speaks FlatBuffers and wants the schema as a
compiled ".bfbs" (normally produced by Google's `flatc` compiler). A .bfbs is
itself a small FlatBuffer (reflection.fbs), and Rumoca's reader
(crates/rumoca-codec-flatbuffers/src/bfbs.rs) only looks at:

    Schema { objects:[Object] (slot 0), file_ident:string (slot 2) }
    Object { name (0), fields:[Field] (1), is_struct (2), minalign (3), bytesize (4) }
    Field  { name (0), type:Type (1), id (2), offset (3) }
    Type   { base_type (0), element (1), index (2) }

so this script writes exactly that. The equivalent .fbs would be:

    namespace agbot.rumoca;
    table CmdVel { linear_x:double; angular_z:double; }       // ROS -> sim
    table State  { t:double; x:double; y:double; psi:double;  // sim -> ROS
                   vx:double; vy:double; r:double; wl:double; wr:double; }

Usage:  python3 make_bfbs.py   (writes agbot_rumoca.bfbs next to this file)
"""
import os
import struct

DOUBLE = 12  # reflection BaseType.Double

# Name -> ordered field list. ORDER = field id = vtable slot. The ROS bridge
# (rumoca_ros_bridge.py) imports these lists, so both sides always agree.
MESSAGES = {
    "agbot.rumoca.CmdVel": ["linear_x", "angular_z"],
    "agbot.rumoca.State": ["t", "x", "y", "psi", "vx", "vy", "r", "wl", "wr"],
}


class Writer:
    """Front-to-back FlatBuffer writer. Children are always appended AFTER the
    table that references them, so every unsigned offset points forward."""

    def __init__(self):
        self.buf = bytearray(b"\0" * 8)  # root uoffset + file identifier
        self.buf[4:8] = b"BFBS"
        self.queue = []                   # (position to patch, emit-target function)

    def align(self, n):
        while len(self.buf) % n:
            self.buf.append(0)

    def table(self, fields):
        """fields: {slot: ("u8"|"u16"|"i32", value) or ("ref", emit_fn)}"""
        nslots = max(fields) + 1 if fields else 0
        self.align(4)
        vt = len(self.buf)
        self.buf += b"\0" * (4 + 2 * nslots)
        self.align(4)
        tbl = len(self.buf)
        self.buf += struct.pack("<i", tbl - vt)  # soffset: vtable = table - soffset
        for slot in sorted(fields):
            kind, val = fields[slot]
            off = len(self.buf) - tbl
            struct.pack_into("<H", self.buf, vt + 4 + 2 * slot, off)
            if kind == "u8":
                self.buf += struct.pack("<Bxxx", val)
            elif kind == "u16":
                self.buf += struct.pack("<Hxx", val)
            elif kind == "i32":
                self.buf += struct.pack("<i", val)
            elif kind == "ref":
                self.queue.append((len(self.buf), val))
                self.buf += b"\0\0\0\0"
        struct.pack_into("<HH", self.buf, vt, 4 + 2 * nslots, len(self.buf) - tbl)
        return tbl

    def string(self, s):
        self.align(4)
        pos = len(self.buf)
        data = s.encode()
        self.buf += struct.pack("<I", len(data)) + data + b"\0"
        return pos

    def vector_of_tables(self, emit_fns):
        self.align(4)
        pos = len(self.buf)
        self.buf += struct.pack("<I", len(emit_fns))
        for fn in emit_fns:
            self.queue.append((len(self.buf), fn))
            self.buf += b"\0\0\0\0"
        return pos

    def finish(self, root_fn):
        root = root_fn()
        struct.pack_into("<I", self.buf, 0, root)
        while self.queue:
            at, fn = self.queue.pop(0)
            target = fn()
            struct.pack_into("<I", self.buf, at, target - at)
        return bytes(self.buf)


def build():
    w = Writer()

    def type_double():
        return w.table({0: ("u8", DOUBLE), 1: ("u8", 0), 2: ("i32", -1)})

    def field(name, fid):
        return lambda: w.table({
            0: ("ref", lambda: w.string(name)),
            1: ("ref", type_double),
            2: ("u16", fid),
            3: ("u16", 4 + 2 * fid),  # vtable byte offset of this field
        })

    def obj(name, names):
        return lambda: w.table({
            0: ("ref", lambda: w.string(name)),
            1: ("ref", lambda: w.vector_of_tables([field(n, i) for i, n in enumerate(names)])),
            2: ("u8", 0),   # table, not struct
            3: ("i32", 8),  # minalign (doubles)
            4: ("i32", 0),  # bytesize (structs only)
        })

    # Real .bfbs files sort objects by name; Rumoca looks them up by name anyway.
    objs = [obj(n, f) for n, f in sorted(MESSAGES.items())]
    return w.finish(lambda: w.table({0: ("ref", lambda: w.vector_of_tables(objs))}))


if __name__ == "__main__":
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "agbot_rumoca.bfbs")
    data = build()
    with open(out, "wb") as f:
        f.write(data)
    print(f"wrote {out} ({len(data)} bytes)")
