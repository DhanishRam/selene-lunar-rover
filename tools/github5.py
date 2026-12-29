"""Prepare the GitHub snapshot entirely locally. No network or remote configuration."""
from io import BytesIO
from pathlib import Path, PurePosixPath
import re
import stat
import subprocess
import tempfile
from zipfile import ZipFile


def strip_author(data):
    """Remove local account fields in SLX core properties. Preserve model payloads."""
    props = 'metadata/coreProperties.xml'
    output = BytesIO()
    with ZipFile(BytesIO(data)) as src, ZipFile(output, 'w') as dst:
        meta = src.read(props)
        clean = re.sub(rb'<(dc:creator|cp:lastModifiedBy)>[^<]*</\1>',
                       rb'<\1>SELENE</\1>', meta)
        if clean == meta:
            return data
        if any(n.startswith('_xmlsignatures/') for n in src.namelist()):
            raise ValueError('Cannot alter signed package')
        dst.comment = src.comment
        for info in src.infolist():
            dst.writestr(info, clean if info.filename == props else src.read(info))
    with ZipFile(BytesIO(data)) as src, ZipFile(output) as dst:
        if src.namelist() != dst.namelist() or dst.testzip() or any(
                src.read(n) != dst.read(n) for n in src.namelist() if n != props):
            raise ValueError('Model changed outside of creator metadata')
    return output.getvalue()


def check_entry(name, data):
    """Reject common accidental exports. This is a narrow check, not a rights review."""
    parts = PurePosixPath(name).parts
    forbidden = {'.git', '.aws', '.env', '.ssh', '.ds_store', '.codex', 'node_modules',
                 'slprj', '__pycache__', 'dist', 'build', '.venv', '.idea', '.vscode'}
    if (not parts or '\\' in name or ':' in name or '..' in parts or name.startswith('/')
            or any(p.lower() in forbidden or p.lower().startswith('.env.') for p in parts)
            or name.lower().endswith(('.lic','.pem','.key','.p12','.pfx','.asv','.slxc','.log','.pyc'))):
        raise ValueError(f'Unexpected private or scratch path in release: {name}')
    if len(data) >= 25_000_000:
        raise ValueError(f'Large asset requires review: {name}')
    if re.search(rb'(?:-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----|'
                 rb'gh[pousr]_[a-zA-Z0-9]{35,}|github_pat_[a-zA-Z0-9_]{60,}|'
                 rb'AKIA[0-9A-Z]{16}|/Users/[A-Za-z0-9_.-]+/|[A-Za-z]:\\Users\\[^\\\r\n]+\\)',data):
        raise ValueError(f'Possible local account path or credential in {name}')


def normalize(source, target, prefix):
    """Create the upload ZIP without carrying the source Git commit ID."""
    seen = set()
    with ZipFile(source) as src, ZipFile(target, 'w') as dst:
        for entry in src.infolist():
            if not entry.filename.startswith(prefix + '/') or stat.S_ISLNK(entry.external_attr >> 16):
                raise ValueError('Unexpected link or archive root')
            if entry.is_dir():
                continue
            name = entry.filename[len(prefix)+1:]
            if name.casefold() in seen:
                raise ValueError(f'Portable name collision: {name}')
            seen.add(name.casefold())
            data = src.read(entry)
            if name.endswith('.slx'):
                data = strip_author(data)
            check_entry(name, data)
            dst.writestr(entry, data)


def stage(bundle, prefix, output):
    """Initialize one independent main commit. Never overwrite a previous checkout."""
    if output.exists():
        raise FileExistsError(f'Snapshot already exists. Choose another directory: {output}')

    def git(*args):
        return subprocess.check_output(['git', '-c', 'core.autocrlf=false',
            '-c', 'user.name=SELENE release snapshot', '-c', 'user.email=release@selene.invalid',
            '-c', 'commit.gpgSign=false', *args], cwd=tree, text=True)

    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        tree = Path(tmp) / prefix
        with ZipFile(bundle) as z:
            expected = set()
            for item in z.infolist():
                if (item.is_dir() or not item.filename.startswith(prefix + '/')
                        or stat.S_ISLNK(item.external_attr >> 16)):
                    raise ValueError('Invalid archive member')
                name = item.filename[len(prefix)+1:]
                payload = z.read(item)
                check_entry(name, payload)
                expected.add(name)
                dest = tree / name
                dest.parent.mkdir(parents=True,exist_ok=True)
                with dest.open('xb') as f:
                    f.write(payload)
                if item.external_attr >> 16 & stat.S_IXUSR:
                    dest.chmod(0o755)
            git('init', '--quiet', '--initial-branch=main', '--template=')
            git('add', '--force', '--all', '--', '.')
            git('commit', '--quiet', '-m', 'SELENE 5.0 | Lunar rover simulation and validation evidence')
            paths = set(git('ls-files', '-z').rstrip('\0').split('\0'))
            if (paths != expected or git('status','--porcelain') or git('remote')
                    or git('rev-list', '--count', 'HEAD').strip() != '1'):
                raise ValueError('Git snapshot is incomplete or dirty')
            for name in paths:
                if (tree/name).read_bytes() != z.read(prefix+'/'+name):
                    raise ValueError(f'Snapshot changed {name}')
        git('fsck','--no-progress')
        tree.rename(output)
    print(f'Prepared {len(paths)} files on main with no remote at {output}')
