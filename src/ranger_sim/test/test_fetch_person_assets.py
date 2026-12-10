"""Tests for tools/fetch_person_assets.py (offline: no network, no models/third_party)."""

import hashlib
import importlib.util
import io
from pathlib import Path
import zipfile

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
MANIFEST = PKG / "tools" / "person_assets.yaml"
SHA256_HEX_LENGTH = 64


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


fetch = _load("fetch_person_assets", PKG / "tools" / "fetch_person_assets.py")


def _zip(members):
    """In-memory zip of {member name: bytes}."""
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w") as archive:
        for name, data in members.items():
            archive.writestr(name, data)
    return buffer.getvalue()


def _person_zip(name="Sitter"):
    return _zip({f"meshes/{name}.obj": b"v 0 0 0\n", f"meshes/{name}.mtl": b"newmtl a\n",
                 "model.sdf": b"<sdf/>"})


def _entry(data, name="Sitter", **changes):
    entry = {"owner": "SomeOwner", "name": name, "version": 2, "wrapper": "person_sitter",
             "sha256": hashlib.sha256(data).hexdigest()}
    return {**entry, **changes}


def _write_manifest(tmp_path, entries):
    path = tmp_path / "person_assets.yaml"
    path.write_text(yaml.safe_dump({"target_dir": "models/third_party", "people": entries}))
    return path


def test_fuel_url_names_the_owner_the_model_and_its_version():
    assert fetch.fuel_url("OpenRobotics", "FemaleVisitorSit", 2) == (
        "https://fuel.gazebosim.org/1.0/OpenRobotics/models/FemaleVisitorSit/2/"
        "FemaleVisitorSit.zip")


def test_the_committed_manifest_pins_both_seated_visitors():
    manifest = fetch.load_manifest(MANIFEST)

    people = {entry["name"]: entry for entry in manifest["people"]}
    assert set(people) == {"FemaleVisitorSit", "MaleVisitorSit"}
    for entry in people.values():
        assert entry["owner"] == "OpenRobotics"
        assert entry["version"] == 2
        assert len(entry["sha256"]) == SHA256_HEX_LENGTH


def test_every_pinned_person_has_a_wrapper_model_in_the_package():
    for entry in fetch.load_manifest(MANIFEST)["people"]:
        assert (PKG / "models" / entry["wrapper"] / "model.sdf").is_file()


@pytest.mark.parametrize("changes, word", [
    ({"sha256": "abc"}, "sha256"),
    ({"sha256": None}, "sha256"),
    ({"version": "latest"}, "version"),
    ({"version": 0}, "version"),
    ({"name": "../escape"}, "name"),
    ({"owner": "a/b"}, "owner"),
    ({"wrapper": ""}, "wrapper"),
])
def test_load_manifest_rejects_an_unpinned_or_unsafe_entry(tmp_path, changes, word):
    path = _write_manifest(tmp_path, [_entry(b"x", **changes)])

    with pytest.raises(ValueError, match=word):
        fetch.load_manifest(path)


def test_load_manifest_rejects_an_entry_with_a_missing_key(tmp_path):
    entry = _entry(b"x")
    del entry["owner"]

    with pytest.raises(ValueError, match="owner"):
        fetch.load_manifest(_write_manifest(tmp_path, [entry]))


def test_load_manifest_rejects_an_empty_list(tmp_path):
    with pytest.raises(ValueError, match="people"):
        fetch.load_manifest(_write_manifest(tmp_path, []))


def test_fetch_person_installs_the_checked_zip_with_its_stamp(tmp_path):
    data = _person_zip()
    entry = _entry(data)

    installed = fetch.fetch_person(entry, tmp_path, download=lambda url: data)

    assert installed == tmp_path / "Sitter"
    assert (installed / "meshes" / "Sitter.obj").is_file()
    assert (installed / fetch.core.STAMP_FILE).read_text().strip() == entry["sha256"]


def test_fetch_person_asks_for_the_pinned_url(tmp_path):
    data = _person_zip()
    asked = []

    def download(url):
        asked.append(url)
        return data

    fetch.fetch_person(_entry(data), tmp_path, download=download)

    assert asked == [fetch.fuel_url("SomeOwner", "Sitter", 2)]


def test_fetch_person_refuses_a_zip_with_another_digest(tmp_path):
    entry = _entry(_person_zip())

    with pytest.raises(ValueError, match="sha256"):  # fetch_sim_assets.verify_sha256
        fetch.fetch_person(entry, tmp_path, download=lambda url: b"tampered")

    assert not (tmp_path / "Sitter").exists()


def test_fetch_person_refuses_a_zip_without_the_mesh(tmp_path):
    data = _zip({"model.sdf": b"<sdf/>"})

    with pytest.raises(RuntimeError, match="Sitter.obj"):
        fetch.fetch_person(_entry(data), tmp_path, download=lambda url: data)

    assert not (tmp_path / "Sitter").exists()


def test_fetch_person_refuses_a_zip_that_writes_outside_its_directory(tmp_path):
    data = _zip({"../outside.txt": b"x", "meshes/Sitter.obj": b"v 0 0 0\n"})

    with pytest.raises(ValueError, match="unsafe path"):  # fetch_sim_assets.safe_extract
        fetch.fetch_person(_entry(data), tmp_path / "target", download=lambda url: data)

    assert not (tmp_path / "outside.txt").exists()


def test_fetch_person_reports_a_failed_download_by_name(tmp_path):
    def download(url):
        raise OSError("no route")

    with pytest.raises(RuntimeError, match="Sitter.*no route"):
        fetch.fetch_person(_entry(b"x"), tmp_path, download=download)


def test_main_skips_a_person_that_is_already_installed(tmp_path, monkeypatch, capsys):
    data = _person_zip()
    entry = _entry(data)
    manifest = _write_manifest(tmp_path, [entry])
    monkeypatch.setattr(fetch, "PKG", tmp_path)
    fetch.fetch_person(entry, tmp_path / "models" / "third_party", download=lambda url: data)

    def no_download(url):
        raise AssertionError("downloaded an installed model again")

    monkeypatch.setattr(fetch.core, "_download", no_download)

    assert fetch.main(["--manifest", str(manifest)]) == 0
    assert "already present" in capsys.readouterr().out


def test_main_returns_1_and_names_the_failure(tmp_path, monkeypatch, capsys):
    manifest = _write_manifest(tmp_path, [_entry(_person_zip())])
    monkeypatch.setattr(fetch, "PKG", tmp_path)
    monkeypatch.setattr(fetch.core, "_download", lambda url: b"tampered")

    assert fetch.main(["--manifest", str(manifest)]) == 1
    assert "sha256" in capsys.readouterr().err
