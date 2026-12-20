"""Source patches must be applied to a verified base in isolated scratch."""
import hashlib
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest

MODULE = Path(__file__).resolve().parents[1] / 'check_sources.py'
spec = importlib.util.spec_from_file_location('check_sources_patches', MODULE)
validator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(validator)


class PatchVerificationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(dir=os.environ['MICROROS_TEST_TMP'])
        self.addCleanup(self.tmp.cleanup)
        root = Path(self.tmp.name)
        self.base = root / 'base'
        self.base.mkdir()
        (self.base / 'file.txt').write_text('old\n')
        self.patches = root / 'patches'
        self.patches.mkdir()
        self.work = root / 'work'
        self.work.mkdir()
        self.patch = self.patches / 'change.patch'
        self.patch.write_text('--- a/file.txt\n+++ b/file.txt\n@@ -1 +1 @@\n-old\n+new\n')
        expected = root / 'expected'
        expected.mkdir()
        (expected / 'file.txt').write_text('new\n')
        self.entry = {'path': 'change.patch', 'sha256': hashlib.sha256(self.patch.read_bytes()).hexdigest(),
                      'resulting_source_tree_sha256': validator.digest_tree(expected), 'qualification': 'locked'}

    def verify(self):
        return validator.verify_patch_chain(self.base, self.patches, [self.entry], self.work)

    def test_applies_verified_patch_without_mutating_base(self):
        self.assertEqual(self.entry['resulting_source_tree_sha256'], self.verify())
        self.assertEqual('old\n', (self.base / 'file.txt').read_text())

    def test_rejects_modified_patch_and_result_digest(self):
        self.patch.write_text(self.patch.read_text() + 'tampered\n')
        with self.assertRaises(ValueError):
            self.verify()
        self.entry['sha256'] = hashlib.sha256(self.patch.read_bytes()).hexdigest()
        self.entry['resulting_source_tree_sha256'] = '0' * 64
        with self.assertRaises(ValueError):
            self.verify()

    def test_rejects_candidate_and_path_escape(self):
        self.entry['qualification'] = 'candidate'
        with self.assertRaises(ValueError):
            self.verify()
        self.entry['qualification'] = 'locked'
        self.entry['path'] = '../change.patch'
        with self.assertRaises(ValueError):
            self.verify()


if __name__ == '__main__':
    unittest.main()
