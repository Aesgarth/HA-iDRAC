import pytest
from conftest import load_module

sync_mod = load_module("sync_dev_to_standard", "tools/sync_dev_to_standard.py")


def _setup_fake_dirs(tmp_path):
    dev = tmp_path / "ha-idrac-controller-dev"
    std = tmp_path / "ha-idrac-standard"
    (dev / "app").mkdir(parents=True)
    (std / "app").mkdir(parents=True)

    for name in ("config.yaml", "CHANGELOG.md", "README.md"):
        (dev / name).write_text(f"dev {name}", encoding="utf-8")
        (std / name).write_text(f"std {name}", encoding="utf-8")

    (dev / "Dockerfile").write_text(
        "# HA-iDRAC/ha-idrac-controller/Dockerfile\nFROM python:3.11\nENV ADDON_ID=ha_idrac_dev\n",
        encoding="utf-8",
    )
    (std / "Dockerfile").write_text(
        "# HA-iDRAC/ha-idrac-standard/Dockerfile\nFROM python:3.11\nENV ADDON_ID=ha_idrac_standard\n",
        encoding="utf-8",
    )
    (dev / "data").mkdir()
    (dev / "data" / "servers_config.json").write_text("[]", encoding="utf-8")

    (dev / "app" / "x.py").write_text(
        "# HA-iDRAC/ha-idrac-controller-dev/app/x.py\nVALUE = 2\n",
        encoding="utf-8",
    )
    (std / "app" / "x.py").write_text(
        "# HA-iDRAC/ha-idrac-standard/app/x.py\nVALUE = 1\n",
        encoding="utf-8",
    )
    (std / "app" / "obsolete.py").write_text("OLD = True\n", encoding="utf-8")
    return dev, std


def _tree_snapshot(root):
    entries = {}
    dirs = set()
    for p in sorted(root.rglob("*")):
        rel = p.relative_to(root).as_posix()
        if p.is_dir():
            dirs.add(rel)
        else:
            entries[rel] = p.read_bytes()
    return dirs, entries


def test_sync_script_check_and_apply_and_identity_preserved(tmp_path):
    dev, std = _setup_fake_dirs(tmp_path)

    # 1. --check mode changes nothing
    changed, extra = sync_mod.sync(dev, std, check=True, delete=False)
    assert changed == ["app/x.py"]
    assert extra == ["app/obsolete.py"]
    assert "VALUE = 1" in (std / "app" / "x.py").read_text(encoding="utf-8")
    assert (std / "app" / "obsolete.py").exists()

    # 2. Normal sync rewrites header, preserves identity files, skips data/, removes obsolete only with --delete
    sync_mod.sync(dev, std, check=False, delete=False)
    assert (std / "app" / "x.py").read_text(encoding="utf-8") == (
        "# HA-iDRAC/ha-idrac-standard/app/x.py\nVALUE = 2\n"
    )
    assert (std / "app" / "obsolete.py").exists()
    for name in ("config.yaml", "CHANGELOG.md", "README.md"):
        assert (std / name).read_text(encoding="utf-8") == f"std {name}"
    assert "ADDON_ID=ha_idrac_standard" in (std / "Dockerfile").read_text(encoding="utf-8")
    assert not (std / "data").exists()

    # 3. With --delete, obsolete file is removed and second --check reports nothing (exit 0)
    sync_mod.sync(dev, std, check=False, delete=True)
    assert not (std / "app" / "obsolete.py").exists()
    changed_after, extra_after = sync_mod.sync(dev, std, check=True, delete=False)
    assert changed_after == []
    assert extra_after == []
    assert sync_mod.main(["--check", "--dev-dir", str(dev), "--standard-dir", str(std)]) == 0


def test_deleted_file_only_removed_with_delete_flag(tmp_path):
    dev, std = _setup_fake_dirs(tmp_path)
    (std / "app" / "obsolete.py").unlink()

    # Create files in dev (both inside app/ and outside app/), sync them to Standard, then delete from dev
    (dev / "app" / "removed_mod.py").write_text("X = 1\n", encoding="utf-8")
    (dev / "app" / "sub").mkdir()
    (dev / "app" / "sub" / "nested.py").write_text("Y = 2\n", encoding="utf-8")
    (dev / "EXTRA_DOC.md").write_text("# Temporary doc\n", encoding="utf-8")
    sync_mod.sync(dev, std, check=False, delete=False)

    assert (std / "app" / "removed_mod.py").exists()
    assert (std / "app" / "sub" / "nested.py").exists()
    assert (std / "EXTRA_DOC.md").exists()

    # Runtime data/ in Standard must never be removed even with --delete
    (std / "data").mkdir()
    (std / "data" / "servers_config.json").write_text('[{"alias":"keep"}]', encoding="utf-8")

    # Delete from dev
    (dev / "app" / "removed_mod.py").unlink()
    (dev / "app" / "sub" / "nested.py").unlink()
    (dev / "app" / "sub").rmdir()
    (dev / "EXTRA_DOC.md").unlink()

    # Sync WITHOUT --delete: files remain in Standard
    sync_mod.main(["--dev-dir", str(dev), "--standard-dir", str(std)])
    assert (std / "app" / "removed_mod.py").exists()
    assert (std / "app" / "sub" / "nested.py").exists()
    assert (std / "EXTRA_DOC.md").exists()

    # Sync WITH --delete: files removed from dev are now removed from Standard
    sync_mod.main(["--dev-dir", str(dev), "--standard-dir", str(std), "--delete"])
    assert not (std / "app" / "removed_mod.py").exists()
    assert not (std / "app" / "sub" / "nested.py").exists()
    assert not (std / "app" / "sub").exists()
    assert not (std / "EXTRA_DOC.md").exists()
    assert (std / "data" / "servers_config.json").exists()


def test_check_mode_never_modifies_files(tmp_path):
    dev, std = _setup_fake_dirs(tmp_path)
    (dev / "app" / "brand_new_dir").mkdir()
    (dev / "app" / "brand_new_dir" / "new_file.py").write_text("NEW = 1\n", encoding="utf-8")
    (dev / "Dockerfile").write_text(
        "# HA-iDRAC/ha-idrac-controller/Dockerfile\nFROM python:3.12\nENV ADDON_ID=ha_idrac_dev\n",
        encoding="utf-8",
    )

    before_dirs, before_files = _tree_snapshot(std)

    changed1, extra1 = sync_mod.sync(dev, std, check=True, delete=False)
    assert sorted(changed1) == ["app/brand_new_dir/new_file.py", "app/x.py"]
    assert extra1 == ["app/obsolete.py"]
    assert _tree_snapshot(std) == (before_dirs, before_files)

    # Even when --check and --delete are combined, nothing is written, created, or unlinked
    changed2, extra2 = sync_mod.sync(dev, std, check=True, delete=True)
    assert sorted(changed2) == ["app/brand_new_dir/new_file.py", "app/x.py"]
    assert extra2 == ["app/obsolete.py"]
    assert _tree_snapshot(std) == (before_dirs, before_files)

    rc = sync_mod.main(["--check", "--delete", "--dev-dir", str(dev), "--standard-dir", str(std)])
    assert rc == 1
    assert _tree_snapshot(std) == (before_dirs, before_files)

    # Missing dev_dir with --delete refuses to run instead of wiping Standard
    with pytest.raises(FileNotFoundError):
        sync_mod.sync(tmp_path / "does-not-exist", std, check=False, delete=True)
    assert _tree_snapshot(std) == (before_dirs, before_files)


def test_identity_files_are_never_overwritten_or_deleted(tmp_path):
    dev, std = _setup_fake_dirs(tmp_path)
    identity_names = ("config.yaml", "CHANGELOG.md", "README.md", "Dockerfile")
    expected_std_bytes = {name: (std / name).read_bytes() for name in identity_names}

    # Modify every identity file in dev and sync (both without and with --delete)
    for name in identity_names:
        (dev / name).write_text(f"COMPLETELY NEW DEV {name}\n", encoding="utf-8")

    changed, extra = sync_mod.sync(dev, std, check=False, delete=True)
    for name in identity_names:
        assert name not in changed
        assert name not in extra
        assert (std / name).read_bytes() == expected_std_bytes[name]

    # Even if identity files are missing in dev, --delete must not delete Standard's identity files
    for name in identity_names:
        (dev / name).unlink()
    _, extra_after_dev_rm = sync_mod.sync(dev, std, check=False, delete=True)
    assert extra_after_dev_rm == []
    for name in identity_names:
        assert (std / name).read_bytes() == expected_std_bytes[name]

    # Even if an identity file is missing in Standard, sync must not copy dev's identity file into Standard
    (dev / "config.yaml").write_text("dev config\n", encoding="utf-8")
    (std / "config.yaml").unlink()
    changed_missing, _ = sync_mod.sync(dev, std, check=False, delete=False)
    assert "config.yaml" not in changed_missing
    assert not (std / "config.yaml").exists()


def test_header_comment_rewrite_only_touches_first_line(tmp_path):
    dev, std = _setup_fake_dirs(tmp_path)

    # File A: line 1 starts with dev header (with a second occurrence later on line 1)
    # AND lines 2 & 4 also contain the dev header prefix across mixed line endings.
    src_a = (
        b"# HA-iDRAC/ha-idrac-controller-dev/app/multi.py (# HA-iDRAC/ha-idrac-controller-dev/keep)\r\n"
        b"# HA-iDRAC/ha-idrac-controller-dev/app/multi.py (second line comment)\n"
        b"def f():\r"
        b'    return "# HA-iDRAC/ha-idrac-controller-dev/app/multi.py"\n'
    )
    expected_a = (
        b"# HA-iDRAC/ha-idrac-standard/app/multi.py (# HA-iDRAC/ha-idrac-controller-dev/keep)\r\n"
        b"# HA-iDRAC/ha-idrac-controller-dev/app/multi.py (second line comment)\n"
        b"def f():\r"
        b'    return "# HA-iDRAC/ha-idrac-controller-dev/app/multi.py"\n'
    )
    (dev / "app" / "multi.py").write_bytes(src_a)

    # File B: line 1 is a shebang; line 2 has the dev header comment -> line 2 must NOT be touched
    src_b = (
        b"#!/usr/bin/env python3\n"
        b"# HA-iDRAC/ha-idrac-controller-dev/app/shebang.py\n"
        b"Z = 42\n"
    )
    (dev / "app" / "shebang.py").write_bytes(src_b)

    # File C: non-.py file with dev header on line 1 -> must NOT be rewritten
    src_c = b"# HA-iDRAC/ha-idrac-controller-dev/notes.txt\nhello\n"
    (dev / "notes.txt").write_bytes(src_c)

    sync_mod.sync(dev, std, check=False, delete=False)

    assert (std / "app" / "multi.py").read_bytes() == expected_a
    assert (std / "app" / "shebang.py").read_bytes() == src_b
    assert (std / "notes.txt").read_bytes() == src_c


def test_binary_image_files_copied_byte_for_byte(tmp_path):
    dev, std = _setup_fake_dirs(tmp_path)

    # Binary payloads with PNG/JPEG magic bytes, NULs, non-UTF-8 bytes, CRLF/LF/CR sequences,
    # and embedded header text to ensure zero newline translation or decoding corruption.
    png_bytes = (
        b"\x89PNG\r\n\x1a\n"
        b"\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01\x08\x06\x00\x00\x00\x1f\x15\xc4\x89"
        b"# HA-iDRAC/ha-idrac-controller-dev/fake.py\r\n\n\r"
        b"\xff\xfe\xfd\x80\x00\x99IEND\xaeB`\x82"
    )
    jpg_bytes = (
        b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
        + bytes(range(256))
        + b"\r\n\xff\xd9"
    )

    (dev / "icon.png").write_bytes(png_bytes)
    (dev / "app" / "static").mkdir(parents=True)
    (dev / "app" / "static" / "preview.jpg").write_bytes(jpg_bytes)

    changed, _ = sync_mod.sync(dev, std, check=False, delete=False)
    assert "icon.png" in changed
    assert "app/static/preview.jpg" in changed
    assert (std / "icon.png").read_bytes() == png_bytes
    assert (std / "app" / "static" / "preview.jpg").read_bytes() == jpg_bytes

    # Subsequent --check sees identical bytes and reports no changes
    changed_after, _ = sync_mod.sync(dev, std, check=True, delete=False)
    assert "icon.png" not in changed_after
    assert "app/static/preview.jpg" not in changed_after
