import importlib.util
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location('robot_hash', Path(__file__).parents[1] / 'robot_source_hash.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class HashTest(unittest.TestCase):
    def test_content_changes_and_deletions_trigger_build_but_cache_and_docs_do_not(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'robonix'
            source.mkdir()
            file = source / 'main.py'
            file.write_text('one')
            first = module.source_hash(root)
            file.touch()
            (source / 'README.md').write_text('documentation')
            (source / 'target').mkdir()
            (source / 'target/result').write_text('cache')
            self.assertEqual(first, module.source_hash(root))
            file.write_text('two')
            self.assertNotEqual(first, module.source_hash(root))
            second = module.source_hash(root)
            file.unlink()
            self.assertNotEqual(second, module.source_hash(root))
