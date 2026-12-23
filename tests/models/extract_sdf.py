import sys
import zipfile
from pathlib import Path

cache, libraries, version = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
archive, target = cache / f"SDF-Modelica-{version}.zip", libraries / f"SDF {version}"
if archive.exists() and not (target / "package.mo").exists():
    with zipfile.ZipFile(archive) as files:
        for name in files.namelist():
            if name.startswith("SDF/") and not name.endswith("/"):
                path = target / name.removeprefix("SDF/")
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(files.read(name))
