"""Check the actual assembled prompts, including benchmark variants."""

import pytest

from hexashell.runtime.card import PROMPTS, system_prompt


@pytest.mark.parametrize("bench", sorted(p.name for p in PROMPTS.iterdir() if (p / "05_acting.md").exists()))
def test_phase_policy(bench):
    variants = {p.stem.split(".")[1] for p in (PROMPTS / bench).glob("*.*.md")}
    for variant in [None, *variants]:
        text = system_prompt(bench, variant=variant)
        text = " ".join(text.split())
        assert "in one cell" in text
        assert "at most 3 distinct" not in text
        if "dry_run" not in text:
            assert "most promising distinct approaches first" in text
            continue
        assert "try the most promising distinct paths first" in text
        safety = "safe, " if bench in ("urai", "franka") else ""
        assert f"stop once a {safety}feasible path meets the task constraints" in text.lower()
        if bench in ("urai", "franka"):
            assert "Never loop over physical attempts" in text
            assert "short, observable" in text
        if bench in ("simple", "dexjoco_x"):
            assert "robot.hand(..., dry_run=True)" in text
