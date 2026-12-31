"""The one portable index of installed AMBAC bodies, raw assets and measurements.

All paths inside the index are relative to the checkout, except GLB members
which use the original asset directory. Results are never model inputs.
"""

import json
from hashlib import sha256
from pathlib import Path

from . import ROOT

FOLDER = ROOT / "models"
MANIFEST = FOLDER / "fleet.json"
INDEX = json.loads(MANIFEST.read_bytes())
if INDEX["schema"] != "ambac.fleet/1":
    raise ValueError("Unknown model catalogue")
VERSION = INDEX["installation"]
VEHICLES = INDEX["vehicles"]
LOADOUTS = INDEX["loadouts"]
ASSETS = ROOT / INDEX["assets"]
CHECKSUMS = ROOT / INDEX["assets_sha256"]
SURVEY = INDEX["survey"]["sha256"]
SURVEY_FILE = ROOT / INDEX["survey"]["path"]


def entry(key):
    if not isinstance(key, str) or key not in VEHICLES:
        raise ValueError("Unknown profile. Use an installed vehicle: " + ", ".join(VEHICLES))
    return VEHICLES[key]


def path(key, role, *, folder=FOLDER):
    """Resolve only references explicitly present in this body's record."""
    spec = entry(key)
    if role == "appearance":
        return ASSETS / spec[role]
    relative = Path(spec[role]["path"]).relative_to(FOLDER.name + "/" + key)
    if len(relative.parts) != 1 or relative.name in (".", ".."):
        raise ValueError(f"Invalid {key} record for {role}")
    return folder / key / relative


def checked(key, role, *, folder=FOLDER):
    ref = path(key, role, folder=folder)
    digest = (
        read(key, "physics", folder=folder)["glb_sha256"]
        if role == "appearance"
        else entry(key)[role]["sha256"]
    )
    if not ref.is_file() or ref.is_symlink() or sha256(ref.read_bytes()).hexdigest() != digest:
        raise ValueError(f"Missing or changed surveyed {role}: {ref}")
    return ref


def read(key, role, *, folder=FOLDER):
    return json.loads(checked(key, role, folder=folder).read_bytes())


def _fingerprint(data):
    return sha256(data.encode() if isinstance(data, str) else data).hexdigest()


def catalogue_digest():
    """Bind derived records to the same catalogue this process actually loaded."""
    raw = MANIFEST.read_bytes()
    if json.loads(raw) != INDEX:
        raise ValueError("Fleet catalogue changed during execution")
    return _fingerprint(raw)


def _reference(folder, request, plant, estimate):
    """Identify both the source installation and the exact in-memory instance."""
    for name in ("plant.xml", "plant.mjb", "estimate.xml"):
        if (Path(folder) / name).exists():
            raise ValueError(f"Conflicting model copy: {name}")
    key = request["state"]["vehicle"]
    for role in entry(key):
        checked(key, role)
    if _fingerprint(SURVEY_FILE.read_bytes()) != SURVEY:
        raise ValueError("Survey changed")
    return dict(
        schema="ambac.model-reference/1",
        installation=VERSION,
        vehicle=key,
        catalogue_sha256=catalogue_digest(),
        plant_sha256=plant,
        estimate_sha256=estimate,
    )


def save_reference(folder, request, model, *, estimate=None):
    """Save digests only. Loads, damage and contact laws remain part of the run."""
    data = _reference(
        folder, request, _fingerprint(model), None if estimate is None else _fingerprint(estimate)
    )
    (Path(folder) / "model.json").write_text(json.dumps(data, indent=2) + "\n")


def verify_reference(folder, request, plant_sha256, *, estimate_sha256=None):
    record = json.loads((Path(folder) / "model.json").read_bytes())
    if record != _reference(folder, request, plant_sha256, estimate_sha256):
        raise ValueError("Model reference differs from the installed vehicle or run")


def verify_sources():
    """Check the entire supplied 23-file tree, including non-runtime rig files."""
    if sha256(SURVEY_FILE.read_bytes()).hexdigest() != SURVEY:
        raise ValueError("Survey changed")
    recorded = {}
    for line in CHECKSUMS.read_text().splitlines():
        digest, name = line.split("  ", 1)
        member = (ROOT / name).relative_to(ASSETS)
        if member in recorded or ".." in member.parts:
            raise ValueError(f"Invalid source member: {name}")
        recorded[member] = digest
    actual = {p.relative_to(ASSETS) for p in ASSETS.rglob("*") if p.is_file()}
    if actual != recorded.keys():
        raise ValueError(f"Unregistered or missing source: {actual ^ recorded.keys()}")
    for member, digest in recorded.items():
        f = ASSETS / member
        if f.is_symlink() or sha256(f.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Source mismatch: {member}")
    refs = set()
    for key, row in VEHICLES.items():
        for role in row:
            f = path(key, role) if role == "appearance" else checked(key, role)
            if f in refs or (role == "appearance" and f.relative_to(ASSETS) not in recorded):
                raise ValueError(f"Missing or duplicate model: {f}")
            refs.add(f)
    return len(recorded)
