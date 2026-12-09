"""Sync code and assets from ha-idrac-controller-dev/ to ha-idrac-standard/."""
import argparse
import difflib
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
IDENTITY_FILES = {"config.yaml", "CHANGELOG.md", "README.md", "Dockerfile"}
SKIP_DIRS = {"data", "__pycache__", ".pytest_cache"}

_DEV_HEADER_BYTES = b"# HA-iDRAC/ha-idrac-controller-dev/"
_STD_HEADER_BYTES = b"# HA-iDRAC/ha-idrac-standard/"


def _rewrite_py_header(content_bytes, rel_posix):
    if not rel_posix.endswith(".py"):
        return content_bytes
    if not content_bytes.startswith(_DEV_HEADER_BYTES):
        return content_bytes
    return _STD_HEADER_BYTES + content_bytes[len(_DEV_HEADER_BYTES):]


def _normalize_dockerfile(path):
    if not path.exists():
        return []
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("# HA-iDRAC/") and stripped.endswith("Dockerfile"):
            continue
        if stripped.startswith("ENV ADDON_ID="):
            continue
        out.append(line)
    return out


def sync(dev_dir, std_dir, check=False, delete=False):
    dev_dir = Path(dev_dir)
    std_dir = Path(std_dir)
    if not dev_dir.is_dir():
        raise FileNotFoundError(f"Dev directory does not exist: {dev_dir}")

    identity_lower = {f.lower() for f in IDENTITY_FILES}
    changed = []
    dev_rel_files = set()

    for root, dirs, files in os.walk(dev_dir):
        dirs[:] = [d for d in sorted(dirs) if d not in SKIP_DIRS]
        rel_root = Path(root).relative_to(dev_dir)
        for fname in sorted(files):
            if fname.endswith((".pyc", ".pyo")):
                continue
            rel_path = rel_root / fname
            rel_posix = rel_path.as_posix()
            if rel_root == Path(".") and fname.lower() in identity_lower:
                continue
            dev_rel_files.add(rel_posix)
            src_path = dev_dir / rel_path
            dst_path = std_dir / rel_path
            expected_bytes = _rewrite_py_header(src_path.read_bytes(), rel_posix)
            current_bytes = dst_path.read_bytes() if dst_path.is_file() else None
            if current_bytes != expected_bytes:
                changed.append(rel_posix)
                if not check:
                    dst_path.parent.mkdir(parents=True, exist_ok=True)
                    dst_path.write_bytes(expected_bytes)

    extra_in_std = []
    if std_dir.is_dir():
        for root, dirs, files in os.walk(std_dir):
            dirs[:] = [d for d in sorted(dirs) if d not in SKIP_DIRS]
            rel_root = Path(root).relative_to(std_dir)
            for fname in sorted(files):
                if fname.endswith((".pyc", ".pyo")):
                    continue
                if rel_root == Path(".") and fname.lower() in identity_lower:
                    continue
                rel_posix = (rel_root / fname).as_posix()
                if rel_posix not in dev_rel_files:
                    extra_in_std.append(rel_posix)
                    print(f"Extra file in standard: {rel_posix}")
                    if delete and not check:
                        (std_dir / rel_root / fname).unlink()

        if delete and not check:
            for root, _dirs, _files in os.walk(std_dir, topdown=False):
                cur = Path(root)
                if cur == std_dir:
                    continue
                rel_dir = cur.relative_to(std_dir)
                if any(part in SKIP_DIRS for part in rel_dir.parts):
                    continue
                if not (dev_dir / rel_dir).exists() and not any(cur.iterdir()):
                    try:
                        cur.rmdir()
                    except OSError:
                        pass

    dev_df = _normalize_dockerfile(dev_dir / "Dockerfile")
    std_df = _normalize_dockerfile(std_dir / "Dockerfile")
    if dev_df != std_df:
        print("Dockerfile differs between dev and standard (beyond header and ENV ADDON_ID=):")
        for diff_line in difflib.unified_diff(
            std_df,
            dev_df,
            fromfile="standard/Dockerfile",
            tofile="dev/Dockerfile",
            lineterm="",
        ):
            print(f"  {diff_line}")

    if check:
        for rel_posix in changed:
            print(f"Differs: {rel_posix}")
    else:
        for rel_posix in changed:
            print(f"Synced: {rel_posix}")

    return changed, extra_in_std


def main(argv=None):
    parser = argparse.ArgumentParser(description="Sync ha-idrac-controller-dev to ha-idrac-standard")
    parser.add_argument("--check", action="store_true", help="Report differences without modifying files")
    parser.add_argument("--delete", action="store_true", help="Delete non-identity files in standard removed from dev")
    parser.add_argument("--dev-dir", default=str(ROOT / "ha-idrac-controller-dev"))
    parser.add_argument("--standard-dir", default=str(ROOT / "ha-idrac-standard"))
    args = parser.parse_args(argv)
    changed, extra = sync(args.dev_dir, args.standard_dir, check=args.check, delete=args.delete)
    if args.check:
        dev_df = _normalize_dockerfile(Path(args.dev_dir) / "Dockerfile")
        std_df = _normalize_dockerfile(Path(args.standard_dir) / "Dockerfile")
        if changed or extra or dev_df != std_df:
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
