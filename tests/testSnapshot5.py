"""Exercise local release boundaries without requiring a remote or a Git checkout."""
from io import BytesIO
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZipFile
from tools import github5


class Snapshot(unittest.TestCase):
    def test_scratch_files_and_traversal(self):
        for path in ('.env', '.env.production', '../bad', '/absolute', '.git/config',
                     'subdir/test.lic', 'data/token.pem', 'dir/../model.m', 'a\\b'):
            with self.subTest(path=path), self.assertRaises(ValueError):
                github5.check_entry(path, b'')
        for data in (b'ghp_' + b'a'*36, b'/Users' + b'/example/path', b'-----BEGIN ' + b'PRIVATE KEY-----'):
            with self.assertRaises(ValueError):
                github5.check_entry('sample.txt', data)
        github5.check_entry('.github/workflows/check.yml', b'echo OK')

    def test_exported_models_keep_all_non_metadata_bytes(self):
        root = Path(__file__).resolve().parents[1]
        for p in [*root.glob('models/v5/*.slx'), *root.glob('rover/*.slx')]:
            with self.subTest(p=p.name):
                clean = github5.strip_author(p.read_bytes())
                self.assertEqual(github5.strip_author(clean),clean)
                with ZipFile(p) as orig, ZipFile(BytesIO(clean)) as public:
                    props = 'metadata/coreProperties.xml'
                    self.assertIn(b'<dc:creator>SELENE</dc:creator>',public.read(props))
                    self.assertEqual(orig.namelist(),public.namelist())
                    for name in orig.namelist():
                        if name != props:
                            self.assertEqual(public.read(name),orig.read(name))

    def test_initial_commit_and_non_overwrite(self):
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            source, target, out = base/'test.zip', base/'clean.zip', base/'out'
            with ZipFile(source, 'w') as z:
                z.writestr('demo/README.md', b'demo\n')
                z.writestr('demo/.github/workflows/check.yml', b'---\n')
                z.comment = b'unneeded metadata'
            github5.normalize(source,target,'demo')
            with ZipFile(target) as z:
                self.assertEqual(z.comment, b'')
            github5.stage(target,'demo',out)
            self.assertEqual(subprocess.check_output(['git','branch','--show-current'],cwd=out),b'main\n')
            self.assertEqual(subprocess.check_output(['git','remote'],cwd=out), b'')
            (out/'README.md').write_text('local change')
            with self.assertRaises(FileExistsError):
                github5.stage(target,'demo',out)
            self.assertEqual((out/'README.md').read_text(),'local change')
