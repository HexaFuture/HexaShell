"""Write ``cases.json``: our learning and validation layouts (see :mod:`.protocol`).

    python -m hexashell.benches.mind2act.cases --instance-map $MIND2ACT_ROOT/dev_assets/release-v1.0.1/INSTANCE-MAP.json

Reads the development assets' ``INSTANCE-MAP.json`` (task, difficulty, split, instance id, where the layout's
spec is and its digest); nothing of a layout's scene.  Its digest must be :data:`.protocol.ASSETS`'.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from collections import defaultdict
from pathlib import Path

from . import protocol as P

#: what a row of ``cases.json`` keeps of a map entry: where the layout's files are and how to check the spec
KEPT = ("archive", "asset_root", "spec", "spec_file_sha256", "authority_spec_sha256")


def build(instance_map: Path) -> dict:
    data = instance_map.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    if digest != P.ASSETS["instance_map_sha256"]:
        raise ValueError(f"{instance_map.name}: sha256 {digest} is not {P.ASSETS['release']}'s "
                         f"({P.ASSETS['instance_map_sha256']})")
    cells: dict[tuple[str, str, str], list[dict]] = defaultdict(list)
    for row in json.loads(data):
        cells[(row["task"], row["difficulty"], row["split"])].append(row)
    wanted = sorted((t, d, s) for t in P.TASKS for d in P.DIFFICULTIES for s in ("train", "validation"))
    if sorted(cells) != wanted:
        raise ValueError("the map does not have the 90 cells, each with train and validation layouts")
    chosen, sizes = {}, {}
    for (task, difficulty, split), rows in cells.items():
        sizes.setdefault(split, set()).add(len(rows))
        for part, part_split in P.PART_SPLITS.items():
            if split != part_split:
                continue
            ranked = sorted(rows, key=lambda r: P.split_key(P.case_id(task, difficulty, r["instance_id"])))
            for rank, row in enumerate(ranked[:P.PART_CASES[part]]):
                cid = P.case_id(task, difficulty, row["instance_id"])
                if cid in chosen:
                    raise ValueError(f"{cid}: two layouts of one id")
                chosen[cid] = {"task": task, "difficulty": difficulty, "part": part, "split": split, "rank": rank,
                               "instance_id": row["instance_id"], **{k: row[k] for k in KEPT}}
    if sizes != {"train": {20}, "validation": {10}}:
        raise ValueError(f"layouts per cell: {sizes}, not 20 train and 10 validation")
    return {"schema": "hexashell.mind2act.cases.v2",
            "rule": f"learn: the {P.PART_CASES['learn']} train layouts of the cell, validation: its "
                    f"{P.PART_CASES['validation']} validation layouts, each with the smallest "
                    f"sha256('{P.SPLIT_SALT}' + case_id)",
            "setting": "clean", "assets": P.ASSETS,
            "cases": dict(sorted(chosen.items()))}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--instance-map", required=True, type=Path)
    parser.add_argument("--out", type=Path, default=P.CASE_LIST)
    args = parser.parse_args(argv)
    result = build(args.instance_map.resolve())
    args.out.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    counts = defaultdict(int)
    for row in result["cases"].values():
        counts[row["part"]] += 1
    print(json.dumps({"out": str(args.out), **counts}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
