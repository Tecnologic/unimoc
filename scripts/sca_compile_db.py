#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Merges the compile databases of a twister run for one clang-tidy pass.

Every twister build compiles the shared sources again (lib/cyphal, src/,
hardware/zephyr_common, ...): the same file, with the same flags up to the
build directory, in up to 37 builds. clang-tidy as Zephyr SCA analysed each
of them in each build. This script keeps one compile command per source file
and platform (the platform directory of twister-out), so `twister_sca.sh`
analyses each repository file once per platform. Kconfig variants of one
platform hardly differ for the analysis: the code selects with IS_ENABLED(),
which compiles both branches.

Only files inside the repository and outside build output are kept; the
CodeChecker skip file (scripts/codechecker_skip.txt) still decides which of
them are analysed.

With --cache, a compile command whose fingerprint is in the cache file (one
hexadecimal fingerprint per line, written by twister_sca.sh after an analysis
without findings) is left out of the output. The fingerprint covers
everything clang-tidy reads: the compile command, the source and every header
it includes (from the Ninja dependency log of its build), the clang-tidy and
CodeChecker versions, the .clang-tidy files, the skip file and these two
scripts. A changed header therefore analyses every source that includes it
again. Values that change with every run and do not change the analysis are
left out: the git describe line of the generated version headers
(app_version.h, version.h), the time stamp comment of the headers Nunavut
generates ("// Generated at: ...") and the ztest run ID (-DTC_RUNID=...) of
the command. A command without a dependency log gets no fingerprint and is always
analysed.

Writes next to the output file:
  <output>.analysed  fingerprints of the commands in the output (to analyse)
  <output>.clean     fingerprints found in the cache (not analysed again)

Usage: sca_compile_db.py <repository> <twister output directory> <output file>
                         [--cache <file>]
"""

import argparse
import hashlib
import json
import re
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

# Lines of generated version headers that name the commit (git describe).
VERSION_HEADERS = {"app_version.h", "version.h"}
VERSION_LINE = re.compile(rb"^\s*#\s*define\s+\w*BUILD_VERSION\b.*$", re.MULTILINE)
# The time stamp comment of the DSDL headers Nunavut generates.
GENERATED_AT_LINE = re.compile(rb"^// Generated at: .*$", re.MULTILINE)
# The ztest run ID, a random value of each twister run.
RUN_ID = re.compile(r"TC_RUNID=\w+")


class FileHashes:
    """Content hashes of the files, each file read once."""

    def __init__(self) -> None:
        self._hashes: dict[Path, str | None] = {}

    def get(self, path: Path) -> str | None:
        if path not in self._hashes:
            try:
                data = path.read_bytes()
            except OSError:
                self._hashes[path] = None
            else:
                if path.name in VERSION_HEADERS:
                    data = VERSION_LINE.sub(b"", data)
                data = GENERATED_AT_LINE.sub(b"", data)
                self._hashes[path] = hashlib.sha256(data).hexdigest()
        return self._hashes[path]


def command_output(cmd: list[str]) -> str:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return ""


def salt_of(repo: Path, excluded: list[Path]) -> str:
    """Hash of everything besides the compile command that changes the analysis."""
    digest = hashlib.sha256()
    digest.update(command_output(["clang-tidy", "--version"]).encode())
    digest.update(command_output(["CodeChecker", "version", "--output", "json"]).encode())
    files = [repo / "scripts" / name for name in ("twister_sca.sh", "sca_compile_db.py", "codechecker_skip.txt")]
    files += sorted(p for p in repo.rglob(".clang-tidy") if not any(p.is_relative_to(e) for e in excluded))
    for path in files:
        digest.update(str(path.relative_to(repo)).encode())
        digest.update(path.read_bytes() if path.exists() else b"")
    return digest.hexdigest()


def ninja_deps(build_dir: Path) -> dict[str, list[str]]:
    """The dependencies of each output of a build, from its Ninja dependency log."""
    ninja = shutil.which("ninja")
    if ninja is None:
        return {}
    deps: dict[str, list[str]] = {}
    current: list[str] | None = None
    for line in command_output([ninja, "-C", str(build_dir), "-t", "deps"]).splitlines():
        if not line.strip():
            current = None
        elif not line[0].isspace():
            target, _, status = line.partition(": #deps")
            current = [] if "(VALID)" in status else None
            if current is not None:
                deps[target] = current
        elif current is not None:
            current.append(line.strip())
    return deps


def output_of(entry: dict) -> str | None:
    """The object file of a compile command (relative to its directory, as Ninja names it)."""
    if "output" in entry:
        return entry["output"]
    args = entry.get("arguments") or shlex.split(entry.get("command", ""))
    for i, arg in enumerate(args[:-1]):
        if arg == "-o":
            return args[i + 1]
    return None


def fingerprint_of(entry: dict, deps: dict[str, list[str]], hashes: FileHashes, salt: str) -> str | None:
    directory = Path(entry["directory"])
    output = output_of(entry)
    if output is None:
        return None
    if Path(output).is_absolute() and Path(output).is_relative_to(directory):
        output = str(Path(output).relative_to(directory))
    target_deps = deps.get(output)
    if target_deps is None:
        return None
    digest = hashlib.sha256(salt.encode())
    command = json.dumps(entry.get("arguments") or entry.get("command"))
    digest.update(RUN_ID.sub("TC_RUNID", command).encode())
    for dep in [entry["file"], *target_deps]:
        path = (directory / dep).resolve()
        content = hashes.get(path)
        if content is None:
            return None
        digest.update(f"{path}\0{content}\0".encode())
    return digest.hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("repo", type=Path)
    parser.add_argument("outdir", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cache", type=Path, help="fingerprints of commands analysed without findings")
    args = parser.parse_args()
    repo = args.repo.resolve()
    outdir = args.outdir.resolve()
    output: Path = args.output

    # The merged database of an earlier pass (<outdir>/sca) is not a build.
    databases = sorted(d for d in outdir.rglob("compile_commands.json") if not d.is_relative_to(outdir / "sca"))
    if not databases:
        print(f"error: no compile_commands.json below {outdir}", file=sys.stderr)
        return 1

    excluded = [outdir, repo / "build", repo / "twister-out"]
    excluded += list((repo / "apps").glob("*/build"))
    kept: dict[tuple[str, str], tuple[dict, Path]] = {}
    total = 0
    for database in databases:
        platform = database.relative_to(outdir).parts[0]
        for entry in json.loads(database.read_text()):
            source = Path(entry["directory"], entry["file"]).resolve()
            if not source.is_relative_to(repo) or any(source.is_relative_to(e) for e in excluded):
                continue
            total += 1
            kept.setdefault((platform, str(source)), (entry, database.parent))

    known: set[str] = set()
    if args.cache is not None and args.cache.exists():
        known = set(args.cache.read_text().split())
    salt = salt_of(repo, excluded) if args.cache is not None else ""
    hashes = FileHashes()
    deps_of: dict[Path, dict[str, list[str]]] = {}
    analysed: list[dict] = []
    analysed_fingerprints: list[str] = []
    clean: list[str] = []
    for entry, build_dir in kept.values():
        fingerprint = None
        if args.cache is not None:
            if build_dir not in deps_of:
                deps_of[build_dir] = ninja_deps(build_dir)
            fingerprint = fingerprint_of(entry, deps_of[build_dir], hashes, salt)
        if fingerprint is not None and fingerprint in known:
            clean.append(fingerprint)
            continue
        analysed.append(entry)
        if fingerprint is not None:
            analysed_fingerprints.append(fingerprint)

    output.write_text(json.dumps(analysed, indent=1))
    Path(f"{output}.analysed").write_text("".join(f"{f}\n" for f in analysed_fingerprints))
    Path(f"{output}.clean").write_text("".join(f"{f}\n" for f in clean))
    print(f"{len(databases)} builds, {total} compiled repository files, "
          f"{len(kept)} once per platform, {len(clean)} unchanged since an analysis "
          f"without findings, {len(analysed)} to analyse")
    return 0


if __name__ == "__main__":
    sys.exit(main())
