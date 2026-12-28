"""Read the user-supplied MS files from a checkout or the original local ZIP."""

from contextlib import contextmanager
from hashlib import file_digest, sha256
from pathlib import Path
from zipfile import ZipFile

from . import ROOT

UNPACKED = ROOT / "assets" / "test-MS-models"
# Sorted relative SHA-256 lines. Keep older five-body studies reproducible.
SHIELD_MEMBER = "equipment/RX-78-2-shield.glb"
SHIELD_HASH = "34539fd3f16e3da0272b61402d983165c13a8eecf9ea0a3259f611be07052829"
TREE_ID = "5199d1511042de1a0933de35a02044d79f4fdde9a5c471fd9ac6f082489e7c94"
WEAPONS_TREE = "dbc915c3ac667deaee06c8d0be4348b7e8566f53d2e5d37d5c212a2711c1b058"


class Directory:
    def __init__(self, root):
        self.root = Path(root).resolve()

    def _file(self, name):
        p = (self.root / name).resolve()
        if not p.is_relative_to(self.root) or p.relative_to(self.root).as_posix() != name:
            raise ValueError("Invalid study member")
        return p

    def read(self, name):
        return self._file(name).read_bytes()

    def namelist(self):
        return sorted(
            p.relative_to(self.root).as_posix()
            for p in self.root.rglob("*")
            if p.is_file() and p.suffix.lower() in (".glb", ".fbx")
        )


@contextmanager
def models_at(source):
    path = Path(source)
    if path.is_dir():
        yield Directory(path)
    else:
        with ZipFile(path) as archive:
            yield archive


def fingerprint(source):
    """A folder is identified by its members independently of ZIP metadata."""
    path = Path(source)
    if path.is_file():
        with path.open("rb") as handle:
            return file_digest(handle, "sha256").hexdigest()
    if not path.is_dir():
        raise FileNotFoundError(path)
    directory = Directory(path)
    manifest = sha256()
    for name in directory.namelist():
        digest = sha256(directory.read(name)).hexdigest()
        manifest.update(f"{digest}  {name}\n".encode())
    return manifest.hexdigest()
