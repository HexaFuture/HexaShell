"""Build a client image from an allowlisted, temporary context without datasets or secrets.

    python integrations/mind2act_harbor/build_client.py --devices /path/to/mind2act-harbor/m2a_server/devices
"""

import argparse
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--devices", type=Path, required=True)
    parser.add_argument("--tag", default="hexashell-mind2act:harbor")
    parser.add_argument("--pip-index-url", default="https://pypi.org/simple")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="hexashell-client-") as directory:
        context = Path(directory)
        sources = list((ROOT / "hexashell").rglob("*.py"))
        sources += list((ROOT / "prompts/mind2act").glob("*.md"))
        sources += [ROOT / "hexashell/assets/X5A.urdf", ROOT / "hexashell/assets/robot_model.npz",
                    ROOT / "requirements.txt", HERE / "smoke.py"]
        for source in sources:
            target = context / source.relative_to(ROOT)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
        for name in ("README.txt", "device_sdk.py", "public_fk.py", "robot_kinematics.py",
                     "robot-model/X5A.urdf", "robot-model/PROVENANCE.txt"):
            target = context / "devices" / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(args.devices / name, target)
        shutil.copy2(HERE / "Dockerfile", context / "Dockerfile")
        subprocess.run(["docker", "build", "--build-arg", f"PIP_INDEX_URL={args.pip_index_url}",
                        "-t", args.tag, str(context)], check=True)


if __name__ == "__main__":
    main()
