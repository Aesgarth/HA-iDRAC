import os
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
ADDONS = (
    ("ha-idrac-controller", "ha_idrac_controller"),
    ("ha-idrac-controller-dev", "ha_idrac_dev"),
    ("ha-idrac-standard", "ha_idrac_standard"),
)


def _parse_top_level_scalars(config_yaml_path):
    """Tiny stdlib parser for top-level key: value scalars in config.yaml."""
    scalars = {}
    for raw_line in config_yaml_path.read_text(encoding="utf-8").splitlines():
        if not raw_line or raw_line[0].isspace() or raw_line.lstrip().startswith("#"):
            continue
        match = re.match(r"^([A-Za-z0-9_]+)\s*:\s*(.+?)\s*$", raw_line)
        if not match:
            continue
        key, val = match.group(1), match.group(2)
        if val.startswith('"'):
            q = re.match(r'^"([^"]*)"', val)
            if q:
                scalars[key] = q.group(1)
                continue
        if val.startswith("'"):
            q = re.match(r"^'([^']*)'", val)
            if q:
                scalars[key] = q.group(1)
                continue
        scalars[key] = val.split("#", 1)[0].strip()
    return scalars


def _parse_addon_id(dockerfile_path):
    for line in dockerfile_path.read_text(encoding="utf-8").splitlines():
        match = re.match(r"^\s*ENV\s+ADDON_ID=(\S+)\s*$", line)
        if match:
            return match.group(1).strip('"\'')
    return None


def test_slugs_are_present_and_unique_across_all_addons():
    slugs = []
    for folder, _ in ADDONS:
        cfg = _parse_top_level_scalars(ROOT / folder / "config.yaml")
        slug = cfg.get("slug")
        assert slug, f"{folder}/config.yaml is missing 'slug'"
        slugs.append(slug)
    assert len(slugs) == len(set(slugs)), f"Duplicate add-on slugs detected: {slugs}"


@pytest.mark.parametrize("folder", [a[0] for a in ADDONS])
def test_addon_core_files_present(folder):
    entries = set(os.listdir(ROOT / folder))
    for required in ("config.yaml", "Dockerfile", "run.sh", "README.md"):
        assert required in entries, f"{folder} is missing {required} (exact case)"


@pytest.mark.parametrize(
    "folder",
    [
        pytest.param(
            "ha-idrac-controller",
            marks=pytest.mark.xfail(
                strict=True,
                reason="Existing inconsistency: frozen legacy ha-idrac-controller (0.1.2) has no CHANGELOG.md",
            ),
        ),
        "ha-idrac-controller-dev",
        "ha-idrac-standard",
    ],
)
def test_changelog_capitalised_and_contains_current_version_heading(folder):
    addon_dir = ROOT / folder
    # Check os.listdir for exact case so Windows does not pass lowercase changelog.md
    entries = set(os.listdir(addon_dir))
    assert "CHANGELOG.md" in entries, f"{folder} is missing uppercase CHANGELOG.md"

    cfg = _parse_top_level_scalars(addon_dir / "config.yaml")
    version = cfg.get("version")
    assert version, f"{folder}/config.yaml is missing 'version'"

    changelog_text = (addon_dir / "CHANGELOG.md").read_text(encoding="utf-8")
    heading_re = re.compile(rf"^##\s+{re.escape(version)}(?:\b|:|\s|$)", re.MULTILINE)
    assert heading_re.search(changelog_text), (
        f"{folder}/CHANGELOG.md has no '## {version}' heading matching config.yaml"
    )


def test_dockerfile_addon_ids_are_unique():
    ids = []
    for folder, _ in ADDONS:
        addon_id = _parse_addon_id(ROOT / folder / "Dockerfile")
        if addon_id is not None:
            ids.append(addon_id)
    assert len(ids) >= 2
    assert len(ids) == len(set(ids)), f"Duplicate ENV ADDON_ID values across Dockerfiles: {ids}"


@pytest.mark.parametrize(
    ("folder", "expected_addon_id"),
    [
        pytest.param(
            "ha-idrac-controller",
            "ha_idrac_controller",
            marks=pytest.mark.xfail(
                strict=True,
                reason="Existing inconsistency: frozen legacy ha-idrac-controller/Dockerfile has no ENV ADDON_ID",
            ),
        ),
        ("ha-idrac-controller-dev", "ha_idrac_dev"),
        ("ha-idrac-standard", "ha_idrac_standard"),
    ],
)
def test_dockerfile_addon_id_matches_folder_purpose(folder, expected_addon_id):
    addon_id = _parse_addon_id(ROOT / folder / "Dockerfile")
    assert addon_id == expected_addon_id
