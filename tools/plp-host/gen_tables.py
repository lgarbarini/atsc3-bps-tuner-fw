#!/usr/bin/env python3
"""Pull the A/322 tables the data-PLP decoder needs out of gr-atsc3's C++.

    gen_tables.py path/to/gr-atsc3/lib > tables.json

Integer arrays only: continual pilots, LDPC parity tables (short + normal),
bit-interleaver group tables, cell counts. These are A/322 data, copied as is.
"""
import json, re, sys, pathlib

lib = pathlib.Path(sys.argv[1])
src = {p.name: p.read_text() for p in lib.glob("*.cc")}
src.update({p.name: p.read_text() for p in lib.glob("*.h")})

ARR = re.compile(r"(?:const\s+)?(?:int|uint16_t|unsigned\s+int)\s+(?:\w+::)?(\w+)((?:\[\d+\])+)\s*=\s*\{(.*?)\};", re.S)


def nums(body):
    body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
    return [int(x) for x in re.findall(r"-?\d+", body)]


out = {}
for name, text in src.items():
    for m in ARR.finditer(text):
        var, dims, body = m.group(1), m.group(2), m.group(3)
        if not re.match(r"(continual_pilot_table_|ldpc_tab_|group_tab_|data_cells_table_|sbs_cells_table_|sbs_data_cells_table_|preamble_cells_table|carriers_table)", var):
            continue
        shape = [int(d) for d in re.findall(r"\[(\d+)\]", dims)]
        v = nums(body)
        n = 1
        for d in shape:
            n *= d
        if len(v) != n:
            print(f"skip {var}: {len(v)} != {shape}", file=sys.stderr)
            continue
        out[var] = {"shape": shape, "data": v}
print(json.dumps(out))
print(f"{len(out)} tables", file=sys.stderr)
