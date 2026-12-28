"""Prepare the Flatpak manifest from an exact Moonlight source revision."""

import argparse
import json
import os
from pathlib import Path
import re
import subprocess

from linux_release_contract import CONTRACT, release_contract


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("version")
    parser.add_argument("--nightly", action="store_true")
    parser.add_argument("--local-source", type=Path,
                        help="Use this local Git checkout instead of the GitHub source")
    args = parser.parse_args()

    if not re.fullmatch(r"[0-9a-f]{40}", args.source):
        parser.error("source must be a full Git commit SHA")
    version_pattern = (r"6\.[12]\.0-daily\.[1-9][0-9]*" if args.nightly
                       else r"[0-9]+\.[0-9]+\.[0-9]+-vrr[0-9]+(?:\.[0-9]+)?")
    if args.nightly and args.local_source is not None:
        version_pattern += r"(?:-flatpak\.[1-9][0-9]*)?"
    if not re.fullmatch(version_pattern, args.version):
        parser.error("version does not match the selected release type")

    path = Path(__file__).resolve().parents[1] / "packaging/flatpak/com.moonlight_stream.Moonlight.json"
    manifest = json.loads(path.read_text())
    modules = {module["name"]: module for module in manifest["modules"]}
    module = modules["moonlight"]
    source, version = module["sources"]

    if args.local_source is not None:
        checkout = args.local_source.resolve()
        result = subprocess.run(["git", "-C", str(checkout), "rev-parse", "HEAD"],
                                check=True, capture_output=True, text=True)
        if result.stdout.strip() != args.source:
            parser.error("local checkout HEAD differs from the requested commit")
        source["url"] = checkout.as_uri()
    elif repository := os.environ.get("GITHUB_REPOSITORY"):
        # Flatpak Builder fetches the app separately from actions/checkout.
        source["url"] = f"https://github.com/{repository}.git"

    for dependency in modules.values():
        for patch in dependency.get("sources", []):
            if patch.get("type") == "patch":
                original = (path.parent / patch["path"]).resolve()
                staged = path.parent / original.name
                if original != staged:
                    staged.write_bytes(original.read_bytes())
                patch["path"] = staged.name

    contract = release_contract(args.source, args.version, checkout=checkout if args.local_source else path.parents[2])
    (path.parent / CONTRACT).write_text(json.dumps(contract, sort_keys=True, indent=2) + "\n")
    source["commit"] = args.source
    module["config-opts"].append(f"MOONLIGHT_PACKAGE_SOURCE={args.source}")
    version["commands"] = [f"echo {args.version} > app/version.txt"]
    module["sources"].append({"type": "file", "path": CONTRACT})
    if args.nightly:
        module['post-install'] = [
            'python3 -m unittest discover -s scripts/tests -p test_amdgpu_header_compat.py',
            'g++ -std=c++17 -fsyntax-only -Iapp/streaming scripts/linux-gpu-capability.cpp',
            'mkdir -p build/nightly-tests-updates build/nightly-tests-haptics build/nightly-tests-steamcontroller build/nightly-tests-feedback build/nightly-tests-present build/nightly-tests-gpu',
            'cd build/nightly-tests-updates && qmake ../../tests/updates/updates.pro CONFIG+=release && make -j2 && ./tst_autoupdatechecker',
            'cd build/nightly-tests-haptics && qmake ../../tests/haptics/haptics.pro CONFIG+=release && make -j2 && ./tst_dualsensehaptics',
            'cd build/nightly-tests-steamcontroller && qmake ../../tests/steamcontroller/steamcontroller.pro CONFIG+=release && make -j2 && ./tst_steamcontroller',
            'cd build/nightly-tests-feedback && qmake ../../tests/vrr/waylandfeedback.pro && make -j2 && ./tst_waylandfeedback',
            'cd build/nightly-tests-present && qmake ../../tests/vrr/plvkpresentation.pro && make -j2 && ./tst_plvkpresentation',
            'cd build/nightly-tests-gpu && qmake ../../tests/vrr/gpuperformancehold.pro && make -j2 && ./tst_gpuperformancehold',
            'BUILD_JOBS=2 bash scripts/test-linux-integration.sh qmake',
        ]
    module.setdefault("post-install", []).extend([
        'python3 scripts/verify-linux-features.py --root /app --qt-plugins "$(qmake -query QT_INSTALL_PLUGINS)"',
        f'install -Dm644 {CONTRACT} /app/share/moonlight/{CONTRACT}',
    ])
    path.write_text(json.dumps(manifest, indent=4) + "\n")


if __name__ == "__main__":
    main()
