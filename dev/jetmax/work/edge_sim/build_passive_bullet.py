"""Build the worker-private JetMax Bullet library from the pinned Ubuntu source archive."""
import argparse
import fcntl
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
from urllib.request import urlopen

HERE = Path(__file__).resolve().parent
SOURCE = "https://archive.ubuntu.com/ubuntu/pool/universe/b/bullet/bullet_3.24+dfsg.orig.tar.xz"
SHA256 = "43c1edae2024ba18bb5d7bfd3bb2394b066a79151a29789504a2d8efcdc333d7"
SONAME = "libBulletDynamics.so.3.24"


def digest(path):
    with path.open("rb") as stream:
        return sha256(stream.read()).hexdigest()


def build(archive, output, jobs, *, pad_contact=False):
    output.mkdir(parents=True, exist_ok=True)
    with (output / ".build.lock").open("a") as lock, tempfile.TemporaryDirectory(dir=output) as scratch:
        fcntl.flock(lock, fcntl.LOCK_EX)
        scratch = Path(scratch)
        if archive is None:
            archive = scratch / "source.tar.xz"
            with urlopen(SOURCE, timeout=90) as source, archive.open("wb") as dest:
                shutil.copyfileobj(source, dest)
        if digest(archive) != SHA256:
            raise ValueError("Bullet source SHA-256 mismatch")
        with tarfile.open(archive) as tar:
            tar.extractall(scratch, filter="data")
        src = scratch / "bullet3-3.24"
        patch = HERE / "jetmax-bullet-3.24.patch"
        subprocess.run(["patch", "--batch", "--fuzz=0", "-p1", "-i", str(patch)], cwd=src, check=True)
        if pad_contact:
            pad_patch = HERE.parent / "scripts/gazebo-pad-contact.patch"
            subprocess.run(["patch", "--batch", "--fuzz=0", "-p1", "-i", str(pad_patch)], cwd=src, check=True)
        out = scratch / "build"
        subprocess.run(["cmake", "-S", str(src), "-B", str(out), "-DCMAKE_BUILD_TYPE=Release",
                        "-DCMAKE_SKIP_RPATH=ON", "-DBUILD_SHARED_LIBS=ON", "-DBUILD_BULLET2_DEMOS=OFF",
                        "-DBUILD_BULLET3=OFF", "-DBUILD_UNIT_TESTS=OFF", "-DBUILD_EXTRAS=OFF",
                        "-DBUILD_OPENGL3_DEMOS=OFF"], check=True)
        subprocess.run(["cmake", "--build", str(out), "--target", "BulletDynamics", "--parallel", str(jobs)], check=True)
        library = out / "src" / "BulletDynamics" / SONAME
        record = {"upstream": SOURCE, "source_sha256": SHA256, "patch_sha256": digest(patch),
                  "library": SONAME, "library_sha256": digest(library)}
        if pad_contact:
            record["pad_patch_sha256"] = digest(pad_patch)
        manifest = scratch / "build.json"
        manifest.write_text(json.dumps(record, indent=2) + "\n")
        library.replace(output / SONAME)
        manifest.replace(output / "build.json")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="use the pinned source tarball already on disk")
    parser.add_argument("--pad-contact", action="store_true", help="build the fixed-grasp pad-material variant")
    parser.add_argument("--output", type=Path)
    parser.add_argument("-j", type=int, default=4, choices=range(1, 33), metavar="JOBS")
    args = parser.parse_args()
    prefix = args.output or HERE.parent / "generated" / ("grasp_bullet" if args.pad_contact else "edge_bullet")
    build(args.archive, prefix.resolve(), args.j, pad_contact=args.pad_contact)
