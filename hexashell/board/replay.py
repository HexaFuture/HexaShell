"""Read existing episode records, including files that an agent is still appending to."""

from __future__ import annotations

import csv
import glob
import hashlib
import json
import re
import threading
import time
from pathlib import Path

IMAGE = re.compile(r"(frames|pictures)/[A-Za-z0-9_.-]+\.jpg\Z")
DOJO = re.compile(r"(.+)_s(\d+)_l(\d+)-\d{8}T")
SUPPORTED = ("robodojo", "robocoliseum", "franka", "urai")


def read(path, default=None):
    try:
        if not path.is_symlink():
            return json.loads(path.read_bytes())
    except (ValueError, OSError):
        pass
    return {} if default is None else default


def records(path):
    if not path.is_file() or path.is_symlink():
        return
    with path.open("rb") as f:
        for line in f:
            try:
                row = json.loads(line)
                if isinstance(row, dict):
                    yield row
            except ValueError:
                continue  # partial last line


def pick(row, keys):
    return {k: row[k] for k in keys.split() if k in row}


def describe(path, job):
    result = read(path / "result.json")
    scene = read(path / "scene.json")
    fields = "bench task seed layout instruction part model sim ended"
    info = {**pick(job, fields), **pick(scene, fields), **pick(result, fields)}
    if match := DOJO.match(path.name):
        info.update(bench="robodojo", task=match[1], seed=int(match[2]), layout=int(match[3]))
    if result.get("config"):
        info.update(task=result["config"], layout=result.get("instance"))
    settings = result.get("settings", {})
    if not settings and not info.get("model"):
        start = next((e for e in records(path / "events.jsonl") if e.get("kind") == "start"), {})
        settings = start.get("settings", {})
    if settings:
        info.update(pick(settings, "model api reasoning_effort stream_exec_active"))
    info.update(pick(result, "end seconds step turns success valid score progress"))
    state = job.get("state", "recording")
    if not job and not result and time.time() - (path / "events.jsonl").stat().st_mtime > 1800:
        state = "incomplete"
    if result and state in ("recording", "finished"):
        state = "failed" if result.get("end") in ("error", "gateway_error") else "finished"
    if "started" not in job:
        stamp = read(path / "saved.json").get("mtime", path.stat().st_mtime)
        info["started"] = stamp - (result.get("seconds") or 0)
    else:
        info["started"] = job["started"]
    info["state"] = state
    return info


def images(path, cells, attached, turns):
    """Associate each image with the cell that produced it. Use saved camera frames when available."""
    by_turn = {c.get("turn"): c["cell"] for c in cells}
    if not attached and (path / "transcript.json").is_file():
        messages = read(path / "transcript.json", [])
        turn = max(0, turns - sum(m["role"] == "assistant" for m in messages))
        for msg in messages:
            if msg["role"] == "assistant":
                turn += 1
            if msg["role"] == "user" and isinstance(msg["content"], list):
                for part in msg["content"]:
                    if part.get("type") == "picture" and turn in by_turn:
                        attached[part["file"]] = by_turn[turn]
    out = []
    def add(cell, key, cam, f):
        rel = f.relative_to(path).as_posix()
        if IMAGE.fullmatch(rel) and not f.is_symlink():
            out.append(dict(cell=cell, group=key, cam=cam, file=rel))

    views = [c["cell"] for c in cells for call in c["calls"] if call["name"] == "look"]
    for f in sorted((path / "pictures").glob("*.jpg")):
        num, _, kind = f.stem.partition("_")
        if kind.startswith("start_"):
            add(0, "start", kind[6:], f)
        else:
            key = f"pictures/{f.name}"
            approximate = views.pop(0) if views else (cells[-1]["cell"] if cells else 0)
            add(attached.get(key, approximate), "view" + num, "图片 " + num, f)
    # S2 names pictures by actual motion number. Align old runs by ordered, non-dry robot calls.
    calls = iter((c["cell"], a["name"]) for c in cells for a in c["calls"]
                 if "dry_run=True" not in a.get("args", "") and "error" not in a)
    motions = {}
    for f in sorted((path / "frames").glob("*.jpg")):
        if m := re.fullmatch(r"(cell|move)(\d+)(-\d+)?_(.+)", f.stem):
            add(int(m[2]), f.stem.split("_")[0], m[4], f)
        elif m := re.fullmatch(r"(m\d+)_(.+?)_(head|left_wrist|right_wrist|gaze|front|left|right)", f.stem):
            if m[1] not in motions:
                motions[m[1]] = next((n for n, name in calls if name == m[2]), cells[-1]["cell"] if cells else 0)
            add(motions[m[1]], m[1], m[3], f)
    return out


def snapshot(path, info):
    result = read(path / "result.json")
    cells = list(records(path / "cells.jsonl"))
    live = read(path / "live.json")
    if info["state"] in ("running", "recording") and live.get("cell", 0) > len(cells):
        live.update(live=True, seconds=round(time.time() - live["started"], 1))
        cells.append(live)
    replies, attached, events = {}, {}, []
    for event in records(path / "events.jsonl"):
        kind = event.get("kind")
        if kind == "reply":
            replies[event["turn"]] = dict(seconds=event.get("seconds"), attempts=event.get("attempts"),
                                          tokens=event.get("usage", {}).get("completion"))
        elif kind == "board_picture":
            attached[event["file"]] = event["cell"]
        elif kind == "request" and event.get("status") != 200:
            events.append(pick(event, "kind t status attempt"))
        elif kind in ("start", "finish", "pictures_dropped", "compaction", "error", "verdict", "model_start",
                      "goto", "gripper", "home", "blocked", "wait", "carry", "sam3", "urai_execution"):
            events.append(pick(event, "kind t arm total steps"))
    shown = []
    for c in cells:
        row = pick(c, "cell turn t code output error seconds step_before step_after live")
        row["calls"] = [pick(a, "name t args s error stop") for a in c.get("calls", [])]
        row["reply"] = replies.get(c.get("turn"), {})
        shown.append(row)
    return dict(info=info, cells=shown, events=events[-50:], images=images(path, shown, attached, max(replies, default=0)),
                finish=result.get("finish"), turns=len(replies), tokens=result.get("tokens", {}).get("completion"))


class Archive:
    def __init__(self, runner, patterns):
        self.runner, self.patterns = runner, patterns
        self.items = {}
        self.expires = 0
        self.lock = threading.Lock()

    def listing(self):
        with self.lock:
            now = time.monotonic()
            if now >= self.expires:
                for pattern in self.patterns:
                    for name in glob.iglob(str(Path(pattern) / "events.jsonl")):
                        path = Path(name).resolve().parent
                        if not (path / "cells.jsonl").is_file() and not (path / "result.json").is_file():
                            continue  # an event-only copy has no playable records yet
                        key = hashlib.sha256(str(path).encode()).hexdigest()[:20]
                        old = self.items.get(key)
                        if old and old[1]["state"] == "finished":
                            continue
                        info = describe(path, {})
                        if info.get("bench") in SUPPORTED:
                            self.items[key] = path, dict(info, id=key)
                self.expires = now + 12
            for path in self.runner.root.glob("*/job.json"):
                if not path.is_symlink() and not path.parent.is_symlink():
                    self._job(path.parent.name)
            return sorted((r for _, r in self.items.values()), key=lambda r: r["started"], reverse=True)

    def _job(self, key):
        directory = self.runner.root / key
        job = read(directory / "job.json")
        if job.get("id") != key:
            raise KeyError(key)
        active = self.runner.active
        if active and active[0]["id"] == key:
            job = dict(active[0])
        elif job["state"] in ("running", "stopping"):
            job["state"] = "incomplete"
        paths = sorted(p.parent for p in directory.glob("*/events.jsonl") if not p.parent.is_symlink())
        path = paths[-1] if paths else directory
        if (not paths or not (path / "result.json").exists()) and job["state"] == "finished":
            job["state"] = "failed"
        self.items[key] = path, dict(describe(path, job), id=key, owned=True)

    def get(self, key):
        with self.lock:
            if re.fullmatch("[a-f0-9]{32}", key):
                self._job(key)
            return self.items[key]

    def image(self, key, name):
        path, _ = self.get(key)
        if not IMAGE.fullmatch(name):
            raise KeyError(name)
        file = path / name
        if file.resolve() != file or not file.is_file() or file.stat().st_size > 24_000_000:
            raise KeyError(name)
        return file.read_bytes()


def analysis(folder):
    """Explicitly selected aggregate tables. Never serve run paths or raw gateway logs."""
    stats = pick(read(folder / "summary.json"), "time counted pending ok running mismatch timing_complete sft_ok")
    with (folder / "timing.tsv").open(encoding="utf-8") as f:
        timing = [pick(r, "name seconds_per_episode share n") for r in csv.DictReader(f, delimiter="\t")
                  if r["group"] == "全部已判分" and r["scope"] == "完整"]
    if not stats or not timing or int(timing[0]["n"]) != stats["timing_complete"]:
        raise ValueError("统计正在更新，请稍后重试")
    with (folder / "group_stats.tsv").open(encoding="utf-8") as f:
        groups = [pick(r, "group n ok avg_s wins losses pairs") for r in csv.DictReader(f, delimiter="\t")
                  if re.fullmatch(r"[a-zA-Z0-9_]+|seed [0-9]+", r["group"])]
    comparison = []
    path = folder / "attribution.tsv"
    if path.is_file() and not path.is_symlink() and not stats["pending"]:
        with path.open(encoding="utf-8") as f:
            comparison = [pick(r, "scope n group name old_s new_s delta_s points share")
                          for r in csv.DictReader(f, delimiter="\t")
                          if r.get("scope") in ("无重试共同成功", "全部共同成功") and r.get("group") in ("阶段", "分解")]
    return dict(stats=stats, timing=timing, groups=groups, comparison=comparison)
