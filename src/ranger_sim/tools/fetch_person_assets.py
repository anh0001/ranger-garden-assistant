#!/usr/bin/env python3
"""
Fetch the pinned seated-person models into models/third_party/ (git-ignored).

  python3 src/ranger_sim/tools/fetch_person_assets.py           # then rebuild ranger_sim
  python3 src/ranger_sim/tools/fetch_person_assets.py --force   # download everything again

What is fetched is pinned in tools/person_assets.yaml: seated people from
Gazebo Fuel (CC BY 4.0), each at a fixed owner, name and version and checked
against its sha256 before it is unpacked, into third_party/<name>/. The
wrapper models that show them (models/person_visitor_*/) are committed; the
meshes are not. Attribution: models/THIRD_PARTY_PERSON_ASSETS.md.

For illustration videos only: the handover study's person is the stand-in
models/person_proxy.sdf, and none of its runs used these models.

The download, the digest check, the zip-slip check and the stamped install
are tools/fetch_sim_assets.py's, reused as they are.
"""

import argparse
import importlib.util
from pathlib import Path
import re
import sys
from typing import Callable, Optional

import yaml

PKG = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = PKG / "tools" / "person_assets.yaml"
FUEL_URL = "https://fuel.gazebosim.org/1.0/{owner}/models/{name}/{version}/{name}.zip"
PERSON_KEYS = ("owner", "name", "version", "wrapper", "sha256")
NAME_KEYS = ("owner", "name", "wrapper")  # become directories and URL parts
SHA256_HEX = re.compile(r"[0-9a-f]{64}")


def _load_sibling(name: str):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(f"{name}.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


core = _load_sibling("fetch_sim_assets")


def fuel_url(owner: str, name: str, version: int) -> str:
    """Gazebo Fuel download URL of one model version."""
    return FUEL_URL.format(owner=owner, name=name, version=int(version))


def _check_entry(entry: dict) -> None:
    missing = [key for key in PERSON_KEYS if key not in entry]
    if missing:
        raise ValueError(f"person entry {entry!r} lacks {', '.join(missing)}")
    for key in NAME_KEYS:
        value = entry[key]
        if not isinstance(value, str) or not core.ASSET_NAME.fullmatch(value):
            raise ValueError(f"{key} must be letters, digits or underscores, got {value!r}")
    version = entry["version"]
    if isinstance(version, bool) or not isinstance(version, int) or version < 1:
        raise ValueError(f"{entry['name']}: version must be a positive integer, got {version!r}")
    digest = entry["sha256"]
    if not isinstance(digest, str) or not SHA256_HEX.fullmatch(digest):
        raise ValueError(f"{entry['name']}: sha256 must be 64 hex digits, got {digest!r}")


def load_manifest(path: Path = DEFAULT_MANIFEST) -> dict:
    """Read tools/person_assets.yaml and check that every download is pinned."""
    manifest = yaml.safe_load(Path(path).read_text())
    if not isinstance(manifest, dict) or not isinstance(manifest.get("target_dir"), str):
        raise ValueError(f"{path}: target_dir is missing")
    people = manifest.get("people")
    if not isinstance(people, list) or not people:
        raise ValueError(f"{path}: people must be a non-empty list")
    for entry in people:
        _check_entry(entry)
    return manifest


def fetch_person(entry: dict, target: Path,
                 download: Optional[Callable[[str], bytes]] = None) -> Path:
    """Download one pinned person, check its digest and install it under `target`."""
    name = entry["name"]
    url = fuel_url(entry["owner"], name, entry["version"])
    try:
        data = (download or core._download)(url)
    except OSError as exc:  # URLError, HTTPError, timeouts
        raise RuntimeError(f"{name}: download of {url} failed: {exc}") from exc
    core.verify_sha256(data, entry["sha256"], name)
    target.mkdir(parents=True, exist_ok=True)
    staging = core._staging(target, name)
    core.safe_extract(data, staging)
    mesh = Path("meshes") / f"{name}.obj"
    if not (staging / mesh).is_file():
        raise RuntimeError(f"{name}: the archive has no {mesh}")
    core._install(staging, target / name, entry["sha256"])
    return target / name


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip())
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--force", action="store_true", help="download models already present")
    args = parser.parse_args(argv)
    try:
        manifest = load_manifest(args.manifest)
        target = PKG / manifest["target_dir"]
        for entry in manifest["people"]:
            if core._installed(target / entry["name"], entry["sha256"]) and not args.force:
                print(f"{entry['name']}: already present")
                continue
            installed = fetch_person(entry, target)
            print(f"{entry['name']} v{entry['version']}: sha256 ok -> {installed}")
    except Exception as exc:  # noqa: BLE001 - CLI: report any failure and exit non-zero
        print(f"fetch_person_assets: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
