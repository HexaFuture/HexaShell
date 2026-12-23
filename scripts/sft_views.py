"""sft_views.py: SFT samples from RoboDojo episode records, each one exactly what the model was sent.

The conversation keeps a window of pictures (runtime/conversation.py): before a request, when more than
``images_max`` are in it (or their data URIs pass ``images_bytes_max``), unselected pictures are replaced by a
placeholder text until ``images_low`` remain, and ``events.jsonl`` gets a ``pictures_dropped`` line with their numbers. ``transcript.json`` is the conversation at
the end, so every picture dropped at any time is a placeholder there, although the replies before its drop were made
seeing it. Between two drops the conversation only grows, so all requests between them saw the same prefix.

So a record with D drops gives D + 1 samples ("views"). View j is the transcript up to the last reply made before
drop j + 1, with the pictures of drops 1..j as placeholders (the transcript's own text) and every other picture back
from ``pictures/`` (the same JPEG bytes that were sent). Its assistant messages from that stretch of turns get
``"weight": 1``, the earlier ones ``"weight": 0`` (context, as they were sent then: content and tool calls, without
their reasoning, since the runs kept history_reasoning off). A record without drops is one view: the transcript.

    python3 scripts/sft_views.py [--inline] [--reasoning] [--check] RECORD_DIR... > samples.jsonl

One JSON line per view: record, view, turns [first, last] trained, dropped (picture numbers that are placeholders),
tools (the TOOLS of hexashell/runtime/episode.py), messages (OpenAI chat format; a picture is an image_url whose url
is the file's absolute path, or with --inline a data URI as sent). --reasoning adds each trained reply's reasoning
from events.jsonl as "reasoning". --check also verifies the window: at every request at most images_max pictures,
and each drop followed its recorded policy (old records dropped the oldest first). Records from the Anthropic API whose thinking blocks were cleared
are refused (the transcript no longer has them), and so are records whose conversation was compacted (the
transcript holds only what replaced it) or an early execution lost the rest of its reply.
"""

from __future__ import annotations

import argparse
import ast
import base64
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
PLACEHOLDER = re.compile(r"^\[picture (\d+) removed to keep the conversation small")


def tools() -> list:
    tree = ast.parse((HERE / "hexashell/runtime/episode.py").read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == "TOOLS" for t in node.targets):
            return ast.literal_eval(node.value)
    raise RuntimeError("no TOOLS in hexashell/runtime/episode.py")


def picture_number(part: dict) -> int | None:
    if part.get("type") == "picture":
        return part["number"]
    m = PLACEHOLDER.match(part.get("text") or "") if part.get("type") == "text" else None
    return int(m.group(1)) if m else None


def views(rec: Path, inline: bool, reasoning: bool, check: bool) -> list[dict]:
    transcript = json.loads((rec / "transcript.json").read_text())
    events = [json.loads(line) for line in (rec / "events.jsonl").open()]
    if any(e.get("kind") == "stream_exec" and e.get("partial") for e in events):
        raise ValueError(f"{rec.name}: a streamed reply was interrupted after execution began")
    if any(e.get("kind") == "compaction" and e.get("mode") in ("summary", "fallback") for e in events):
        raise ValueError(f"{rec.name}: the conversation was compacted (hexashell/runtime/compaction.py); "
                         "its views are not built here")
    settings = next((e.get("settings") or {} for e in events if e.get("kind") == "start"), {})
    replies = {e["turn"]: e for e in events if e.get("kind") == "reply"}
    drops, turn = [], 0  # (first turn that saw it, numbers)
    for e in events:
        if e.get("kind") == "reply":
            turn = e["turn"]
        elif e.get("kind") == "pictures_dropped":
            if e.get("thinking_cleared"):
                raise ValueError(f"{rec.name}: thinking blocks were cleared; the transcript lacks them")
            drops.append((turn + 1, list(e["numbers"]), e.get("sampling", "oldest")))
    files = {int(p.stem.split("_", 1)[0]): p for p in (rec / "pictures").glob("*.jpg")}
    # the turn of each assistant message, and the pictures each user message holds
    turn_of, n = {}, 0
    for i, m in enumerate(transcript):
        if m.get("role") == "assistant":
            n += 1
            turn_of[i] = n
    if n != len(replies):
        raise ValueError(f"{rec.name}: {n} assistant messages, {len(replies)} replies in events.jsonl")
    last_turn = n
    starts = [1] + [t for t, _, _ in drops]
    out = []
    for j, first in enumerate(starts):
        last = (starts[j + 1] - 1) if j + 1 < len(starts) else last_turn
        if last < first:  # a drop right before the episode ended, with no reply after it
            continue
        gone = {x for _, nums, _ in drops[:j] for x in nums}
        end = max(i for i, t in turn_of.items() if t == last)
        messages = []
        for i, m in enumerate(transcript[:end + 1]):
            m = {k: v for k, v in m.items() if not k.startswith("_")}
            if isinstance(m.get("content"), list):
                parts = []
                for p in m["content"]:
                    num = picture_number(p)
                    if num is None:
                        parts.append(p)
                    elif num in gone:
                        if p.get("type") == "picture":
                            raise ValueError(f"{rec.name}: picture {num} dropped at view {j} but live in the transcript")
                        parts.append(p)  # the placeholder, as sent
                    else:
                        f = files[num]
                        url = ("data:image/jpeg;base64," + base64.b64encode(f.read_bytes()).decode("ascii")
                               if inline else str(f))
                        parts.append({"type": "image_url", "image_url": {"url": url}})
                m["content"] = parts
            if i in turn_of:
                t = turn_of[i]
                m["weight"] = int(first <= t <= last)
                if reasoning and m["weight"] and replies[t].get("reasoning"):
                    m["reasoning"] = replies[t]["reasoning"]
            messages.append(m)
        out.append({"record": rec.name, "view": j, "turns": [first, last], "dropped": sorted(gone),
                    "messages": messages})
    if check:
        window(rec, transcript, turn_of, drops, int(settings.get("images_max", 20)))
    return out


def window(rec: Path, transcript: list, turn_of: dict, drops: list, images_max: int) -> None:
    """At each request: no more than images_max pictures live; each drop preserved pinned images and followed its policy."""
    live, pinned, gone, k = [], set(), set(), 0
    for i, m in enumerate(transcript):
        if i in turn_of:  # the request that produced this reply
            t = turn_of[i]
            while k < len(drops) and drops[k][0] == t:
                unpinned = [x for x in live if x not in pinned and x not in gone]
                _, removed, policy = drops[k]
                if policy == "uniform":
                    slots = len(unpinned) - len(removed)
                    keep = {(i * len(unpinned) - 1) // slots for i in range(1, slots + 1)}
                    expected = [n for j, n in enumerate(unpinned) if j not in keep]
                elif policy == "oldest":
                    expected = unpinned[:len(removed)]
                else:
                    raise ValueError(f"{rec.name}: unknown drop policy {policy}")
                if removed != expected:
                    raise ValueError(f"{rec.name}: drop {k + 1} took {removed}, expected {expected} ({policy})")
                gone.update(removed)
                k += 1
            count = len([x for x in live if x not in gone])
            if images_max and count > images_max:
                raise ValueError(f"{rec.name}: {count} pictures live at turn {t}")
        if isinstance(m.get("content"), list):
            for p in m["content"]:
                num = picture_number(p)
                if num is not None:
                    live.append(num)
                    if i == 1 or "start_" in (p.get("file") or ""):
                        pinned.add(num)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("records", nargs="+", type=Path)
    ap.add_argument("--inline", action="store_true", help="pictures as data URIs, as sent")
    ap.add_argument("--reasoning", action="store_true", help="add each trained reply's reasoning")
    ap.add_argument("--check", action="store_true", help="verify the picture window against the drops")
    a = ap.parse_args()
    t = tools()
    for rec in a.records:
        try:
            for v in views(rec, a.inline, a.reasoning, a.check):
                print(json.dumps({**v, "tools": t}, ensure_ascii=False))
        except (ValueError, KeyError, OSError) as exc:
            print(f"sft_views: {rec}: {exc}", file=sys.stderr)


if __name__ == "__main__":
    main()
