"""Package the verified 0.2.2 worker sources without host metadata."""
import argparse
import gzip
import hashlib
import io
import json
import tarfile
from pathlib import Path


def package(destination):
    folder = Path(__file__).resolve().parent
    root = folder.parents[1]
    manifest = json.loads((folder / "module-0.2.2.json").read_text())
    files = {}
    for name, expected in manifest["files"].items():
        if name == "default-profile.json":
            path = folder / "luxfer-sampling-profile.json"
        elif name.startswith("tools/"):
            path = root / name
        else:
            path = root / "tools/native_flight/viam" / name
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError(f"Source does not match recorded release: {name}")
        files[name] = data

    with destination.open("xb") as raw:
        with gzip.GzipFile(filename="", mode="wb", fileobj=raw, mtime=0) as zipped:
            with tarfile.open(fileobj=zipped, mode="w") as archive:
                for name, data in sorted(files.items()):
                    info = tarfile.TarInfo(name)
                    info.size = len(data)
                    info.mode = 0o755 if name == "run.sh" else 0o644
                    archive.addfile(info, io.BytesIO(data))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    package(parser.parse_args().out)
