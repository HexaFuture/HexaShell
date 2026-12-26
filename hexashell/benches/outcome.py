"""Interpret simulator results for the pool, batch launcher and scorer. Standard library only."""

import json
import sys


def simulator_failed(record):
    """A failed or unavailable verdict is distinct from a judged task failure."""
    verdict = record.get("verdict") or {}
    if verdict.get("failure"):
        return True
    if verdict.get("success") is not None:
        return False
    # Episode._wrap_up preserves the agent's end reason even when conclude() raises.
    if any(str(error).startswith("verdict:") for error in record.get("errors") or ()):
        return True
    # Legacy records may have only a top-level success. Separately judged tasks
    # (e.g. Harbor) deliberately write success=null while awaiting verification.
    return "verdict" in record and record.get("success") is not None


def retry_reason(record):
    """Choose the retry policy without charging a gateway outage to the simulator."""
    if record.get("end") in ("error", "gateway_error") and not (record.get("verdict") or {}).get("failure"):
        return record["end"]
    return "simulator failed" if simulator_failed(record) else "ok"


if __name__ == "__main__":
    with open(sys.argv[1], encoding="utf-8") as result:
        print(retry_reason(json.load(result)))
