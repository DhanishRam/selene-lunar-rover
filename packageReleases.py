"""Build a SELENE 5.0 ZIP and self-contained HTML replay from committed files."""
import argparse
import os
from tools import github5
from pathlib import Path
import posixpath
import re
import subprocess
import tempfile
from urllib.parse import unquote, urlsplit
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parent
NAME = "SELENE-v5.0"
REQUIRED = {
    "documentation/suspension.gif", "tools/preview5.py",
    "verifyPortable5.py", "documentation/SPIN5.md", "tools/github5.py", "documentation/FACTORIAL5.md", "documentation/SLIPSTUDY5.md",
    "documentation/ROSREVIEW5.md", "documentation/CONTACTSTUDY5.md", "tools/figure5.py",
    "portable/fixtures/spin.csv", "portable/wheel_spin.hpp", "portable/spin_weights.hpp",
    "portable/test_spin.cpp", "verifySpin5.m", "+v5/spinPredict.m", ".github/workflows/ros5.yml",
    *(f"tools/{study}5.py" for study in ("factorial", "slipstudy", "contactstudy", "spin")),
    *(f"tests/test{check}5.py" for check in ("Factorial","SlipStudy","SpinParity","ContactStudy","RosReview","Snapshot")),
    *(f"documentation/evidence/v5/{study}.{ext}"
      for study in ("factorial","contactstudy","slipstudy") for ext in ("csv","json")),
    *(f"documentation/evidence/v5/{asset}" for asset in ("factorial.png","contactstudy.png",
        "slipstudy-predictions.csv","slipstudy-rules.csv","spin-parity.json","rosreview.txt")),

    "documentation/NETWORK5.md", "documentation/GRID-PROTOCOL5.md", "documentation/INSTALL5.md",
    "runNetwork5.m", "+v5/gridGuard.m", "tests/testGridGuard5.m", "tests/testGrid5.py",
    "documentation/evidence/v5/grid.csv", "documentation/evidence/v5/grid-interruptions.csv",
    "documentation/evidence/v5/network.csv", "documentation/evidence/v5/network-repeat.csv",
    "documentation/evidence/v5/network-early.csv", "documentation/evidence/v5/check-guard.csv",
    *(f"documentation/evidence/v5/segments/run-{idx:02d}.csv" for idx in range(1,51)),
    "README-v4.md", "runSelene5.m", "runStudy5.m", "verifyV5.m", "tests/testDashboard5.m",
    "documentation/SELENE5-report.pdf", "documentation/SELENE5-slides.pdf",
    "documentation/selene5-demo.mp4", "documentation/selene5-short.mp4",
    "documentation/VERIFICATION5.md", "docs/selene5.html", "documentation/INTERVIEW5.md",
    "documentation/architecture5/system.svg", "documentation/architecture5/ros2.svg",
    "models/v5/selene5LunarBench.slx", "models/v5/selene5PhysicalLoop.slx",
    "ros2_ws/src/selene_ros/urdf/selene.urdf", "data/lunar/Site01.f32", "checkSelene5.m",
    "documentation/evidence/v5/dds.csv", "documentation/evidence/v5/simscape.csv",
    "README.md", "runDemo.m", "runMission.m", "runSmoke.m", "runV3Tests.m",
    "models/selene-v3.mat", "tests/fixtures/v2/slipTree.mat",
    "tests/fixtures/v2/validation.mat", "missionControl/SeleneDashboard.mlapp",
    "rover/motionController.slx", "rover/roverDynamics.slx", "+v3/onset.m",
    "documentation/evidence/confirmation/trials.csv", ".github/workflows/matlab.yml",
    "runV4Tests.m", "selene4Config.m", "+v4/energyRoute.m", "+v4/estimate.m",
    "portable/CMakeLists.txt", "portable/slip_detector.hpp", "tools/audit_v4.py",
    "documentation/evidence/v4/fresh-v4.csv", "documentation/evidence/v4/fresh-v3.csv",
    "documentation/SELENE-4.0-report.pdf", "documentation/selene4.mp4",
    "documentation/V4-RESULTS.md", "documentation/dashboard-v4.png",
    "docs/index.html", "docs/telemetry.js", "docs/viewer.js", "docs/viewer.css", "docs/viewer.check.js",
}


def check_zip(path):
    with ZipFile(path) as archive:
        if archive.testzip() is not None:
            raise ValueError("The ZIP failed its integrity check")
        files = {p[len(NAME)+1:] for p in archive.namelist() if not p.endswith("/")}
        if REQUIRED - files:
            raise ValueError(f"Missing files: {sorted(REQUIRED - files)}")
        for name in files:
            if name.startswith(("SELENE-planning/", "dist/", "slprj/", ".git/")):
                raise ValueError(f"Unexpected local file: {name}")
            if name.startswith("results/") and name != "results/dashboard.png":
                raise ValueError(f"Unexpected output: {name}")
        links = 0
        for name in sorted(files):
            if not name.endswith(".md"):
                continue
            body = archive.read(f"{NAME}/{name}").decode("utf-8")
            for match in re.finditer(r"!?\[[^\]]*\]\(([^)]+)\)", body):
                url = urlsplit(match.group(1))
                if url.scheme or not url.path:
                    continue
                target = posixpath.normpath(posixpath.join(posixpath.dirname(name), unquote(url.path)))
                if target not in files and not any(f.startswith(target + "/") for f in files):
                    raise ValueError(f"Broken link in {name}: {target}")
                links += 1
        print(f"Checked {len(files)} files and {links} local links.")


def standalone(bundle, output):
    """The packaged player loads no files, even under file://."""
    with ZipFile(bundle) as z:
        page = z.read(f"{NAME}/docs/selene5.html").decode("utf-8")
        if '<script src=' in page or '<link rel="stylesheet"' in page:
            raise ValueError("Unexpected external player dependency")
        output.write_text(page, encoding="utf-8")


def build(snapshot=None):
    out = ROOT / "dist"
    out.mkdir(exist_ok=True)
    status = subprocess.check_output(
        ["git", "status", "--porcelain", "--untracked-files=no"], cwd=ROOT
    )
    if status:
        raise SystemExit("Commit tracked edits first. The ZIP contains only files from HEAD.")
    target = out / f"{NAME}.zip"
    with tempfile.TemporaryDirectory(dir=out) as stage:
        source = Path(stage) / "original.zip"
        bundle = Path(stage) / target.name
        subprocess.run(
            ["git", "archive", "--format=zip", f"--prefix={NAME}/", "-o", str(source), "HEAD"],
            cwd=ROOT, check=True,
        )
        github5.normalize(source, bundle, NAME)
        check_zip(bundle)
        replay = Path(stage) / f"{NAME}-replay.html"
        standalone(bundle, replay)
        if snapshot:
            if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", snapshot) or snapshot.endswith((".zip",".sha256",".html")):
                raise ValueError("Choose a new folder name in dist")
            github5.stage(bundle, NAME, out / snapshot)
        os.replace(replay, out / replay.name)
        os.replace(bundle, target)
    import hashlib
    digest = hashlib.sha256(target.read_bytes()).hexdigest()
    target.with_suffix(".zip.sha256").write_text(f"{digest}  {target.name}\n")
    print(f"{target.name} · {target.stat().st_size:,} bytes")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--github", metavar="FOLDER", nargs="?", const="SELENE5-GitHub",
                        help="create a separate local repository under dist, never push")
    build(parser.parse_args().github)
