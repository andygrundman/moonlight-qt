import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import textwrap
import unittest


ROOT = Path(__file__).resolve().parents[2]
MANIFEST = Path('packaging/flatpak/com.moonlight_stream.Moonlight.json')
PATCH = Path('app/deploy/linux/appimage/libplacebo-disable-internally-synchronized-queues.patch')


class FlatpakPatchStagingTests(unittest.TestCase):
    def test_shared_workflow_stages_patch_inside_manifest_directory(self):
        release = (ROOT / '.github/workflows/build-release.yml').read_text()
        nightly = (ROOT / '.github/workflows/daily-prerelease.yml').read_text()
        for workflow in (release, nightly):
            self.assertIn('uses: ./.github/workflows/build-flatpak.yml', workflow)
        shared = (ROOT / '.github/workflows/build-flatpak.yml').read_text()
        self.assertIn('python3 scripts/prepare-flatpak.py', shared)
        for nightly_mode in (False, True):
            with self.subTest(nightly=nightly_mode), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                for path in (MANIFEST, PATCH, Path('scripts/prepare-flatpak.py')):
                    (root / path).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(ROOT / path, root / path)
                (root / 'scripts/linux_release_contract.py').write_text(
                    'CONTRACT = "linux-release-contract.json"\n'
                    'def release_contract(source, version, checkout):\n'
                    '    return {"source": source, "version": version}\n')
                source = 'a' * 40
                version = '6.2.0-daily.195' if nightly_mode else '6.2.0-vrr17'
                args = [sys.executable, str(root / 'scripts/prepare-flatpak.py'), source, version]
                if nightly_mode:
                    args.append('--nightly')
                env = os.environ.copy()
                env.pop('GITHUB_REPOSITORY', None)
                original = json.loads((root / MANIFEST).read_text())
                app = next(m for m in original['modules'] if m['name'] == 'moonlight')
                expected_url = app['sources'][0]['url']
                if nightly_mode:
                    env['GITHUB_REPOSITORY'] = 'test-owner/deck-fork'
                    expected_url = 'https://github.com/test-owner/deck-fork.git'
                subprocess.run(args, cwd=root, check=True, env=env)
                manifest = json.loads((root / MANIFEST).read_text())
                modules = {module['name']: module for module in manifest['modules']}
                patches = [s for s in modules['libplacebo']['sources'] if s['type'] == 'patch']
                self.assertEqual(len(patches), 1)
                staged = (root / MANIFEST.parent / patches[0]['path']).resolve()
                self.assertEqual(staged.parent, (root / MANIFEST.parent).resolve())
                self.assertEqual(staged.read_bytes(), (ROOT / PATCH).read_bytes())
                self.assertEqual(modules['moonlight']['sources'][0]['commit'], source)
                self.assertEqual(modules['moonlight']['sources'][0]['url'], expected_url)
                self.assertEqual(modules['moonlight']['sources'][1]['commands'],
                                 [f'echo {version} > app/version.txt'])


if __name__ == '__main__':
    unittest.main()
