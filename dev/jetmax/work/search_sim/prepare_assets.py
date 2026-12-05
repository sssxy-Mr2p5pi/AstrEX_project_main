"""Install the pinned release assets and rebuild the outside-provider fixtures."""
import argparse
import hashlib
from pathlib import Path
import shutil
import sys
import tarfile
import tempfile
import urllib.request

from contract import HERE, WORK, load

RELEASE_URL = ("https://github.com/sssxy-Mr2p5pi/AstrEX_project_main/releases/download/"
               "jetmax-sim-20261205/jetmax-sim-assets.tar.gz")


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def check(path, expected):
    if sha(path) != expected:
        raise ValueError(f"SHA-256 mismatch for {path}")


def fetch(url, path, expected, cache):
    if path.is_file() and sha(path) == expected:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        partial = Path(stream.name)
    try:
        cached = cache / expected if cache else None
        if cached and cached.is_file():
            shutil.copyfile(cached, partial)
        else:
            with urllib.request.urlopen(url, timeout=60) as incoming, partial.open("wb") as out:
                shutil.copyfileobj(incoming, out)
        check(partial, expected)
        partial.replace(path)
    finally:
        partial.unlink(missing_ok=True)


def install(archive, cache):
    sys.path.insert(0, str(WORK / "scripts"))
    from office_metric_mesh import convert
    from office_scan_assets import prepare
    from prepare_desk_assets import office

    dist = load(HERE / "config/distribution.json")
    hashes = load(HERE / "config/assets-sha256.json")
    desk_hashes = load(HERE / "config/desk-sha256.json")
    downloads = HERE / ".cache/downloads"
    downloads.mkdir(parents=True, exist_ok=True)
    if archive is None:
        archive = downloads / "jetmax-sim-assets.tar.gz"
        fetch(RELEASE_URL, archive, dist["archive_sha256"], cache)
    check(archive, dist["archive_sha256"])
    assets = HERE / "assets"
    with tarfile.open(archive, "r:gz") as tar:
        if sorted(tar.getnames()) != sorted(dist["archive_members"]):
            raise ValueError("Unexpected release archive contents")
        for name in dist["archive_members"]:
            dst = assets / name
            dst.parent.mkdir(parents=True, exist_ok=True)
            member = tar.getmember(name)
            if not member.isfile():
                raise ValueError(name)
            with tar.extractfile(member) as incoming, dst.open("wb") as out:
                shutil.copyfileobj(incoming, out)
            check(dst, hashes[name])
    for name, url in dist["download"].items():
        fetch(url, assets / name, hashes[name], cache)
    for name, scan in dist["scans"].items():
        if scan["provider"] == "YCB":
            dst = assets / "office" / name
            dst.mkdir(parents=True, exist_ok=True)
            fetch(scan["url"], dst / "scan.tgz", scan["archive_sha256"], cache)
            row = prepare("y:" + name, scan["category"], "test", 0, dst.parent, {})
            convert(row)
    for name, expected in hashes.items():
        check(assets / name, expected)

    models = WORK / "models"
    meshes = models / "jetmax_composite/meshes"
    if not meshes.exists():
        meshes.symlink_to("../../search_sim/assets/meshes", target_is_directory=True)
    for name, expected in hashes.items():
        if name.startswith("meshes/"):
            check(meshes / Path(name).name, expected)
    desk = models / "desk_office"
    desk.mkdir(exist_ok=True)
    for name in ("wood.jpg", "sources.json"):
        shutil.copyfile(assets / "desk" / name, desk / name)
    if not all((desk / n).is_file() and sha(desk / n) == h for n, h in desk_hashes.items()):
        if cache and all((cache / h).is_file() for h in desk_hashes.values()):
            for name, expected in desk_hashes.items():
                (desk / name).parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(cache / expected, desk / name)
        else:
            # Regenerate the licensed Office environment from NVIDIA's source assets.
            raw = downloads / "office"
            metadata = load(HERE / "config/desk-sources.json")["office"]
            fetch(metadata["source"], raw / "office.usd", metadata["original_sha256"], cache)
            office(raw, desk)
    for name, expected in desk_hashes.items():
        check(desk / name, expected)
    print(f"Verified {len(hashes)} simulation assets and {len(desk_hashes)} Office assets.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path)
    parser.add_argument("--cache", type=Path, help="Optional directory of files named by SHA-256")
    parser.add_argument("--test-sources", action="store_true", help="Also restore the archived CAD regression inputs")
    args = parser.parse_args()
    install(args.archive, args.cache)
    if args.test_sources:
        evidence = WORK.parent / "evidence/s2"
        for manifest, key in (("assets.json", "assets"), ("green_gripper_sources.json", "sources")):
            for row in load(evidence / manifest)[key]:
                fetch(row["url"], WORK.parents[2] / row["path"], row["sha256"], args.cache)
