# Release Process

This guide documents how changes move from **HA iDRAC Controller BETA (Dev)** (`ha-idrac-controller-dev/`) to **HA iDRAC Controller Standard** (`ha-idrac-standard/`), and how Standard releases are tested, tagged, and published.

---

## 1. Version Bump Rules

* **Dev (`ha-idrac-controller-dev/config.yaml`):** Uses sequential pre-release versions `0.1.0-dev.N` (increment `N` whenever add-on code, templates, `Dockerfile`, `run.sh`, or `config.yaml` changes).
* **Standard (`ha-idrac-standard/config.yaml`):** Uses Semantic Versioning `X.Y.Z`:
  * **Patch (`0.3.x`):** Bug fixes synced from Dev.
  * **Minor (`0.x.0`):** New features or sensors synced from Dev (backward-compatible).
  * **Major (`x.0.0`):** Breaking configuration or entity changes.
* **Legacy (`ha-idrac-controller/`):** Frozen at `0.1.2`; do not modify or release.

## 2. `CHANGELOG.md` Format and Dating

Home Assistant Supervisor requires the exact uppercase filename **`CHANGELOG.md`** (`ha-idrac-controller-dev/CHANGELOG.md` and `ha-idrac-standard/CHANGELOG.md`).

Prepend each release at the top of the file using ISO date `YYYY-MM-DD`:

```markdown
## 0.3.2 - 2026-12-05

* Short summary of change 1
* Short summary of change 2
```

## 3. Syncing Changes from Dev to Standard

All code changes are implemented and hardware-tested in `ha-idrac-controller-dev/` first. To promote them to `ha-idrac-standard/`, use [`tools/sync_dev_to_standard.py`](../tools/sync_dev_to_standard.py):

```bash
# 1. Dry-run: inspect every file that differs (modifies nothing)
python tools/sync_dev_to_standard.py --check

# 2. Apply sync: copies non-identity files and rewrites `# HA-iDRAC/ha-idrac-controller-dev/`
#    headers in .py files to `# HA-iDRAC/ha-idrac-standard/`
python tools/sync_dev_to_standard.py

#    (If files were deleted from dev/app/, pass --delete to remove them from standard/app/)
#    python tools/sync_dev_to_standard.py --delete

# 3. Verify zero remaining diffs in synced files
python tools/sync_dev_to_standard.py --check
```

The script **never overwrites identity files** (`config.yaml`, `CHANGELOG.md`, `README.md`, `Dockerfile`) and skips `data/`, `__pycache__/`, and `.pytest_cache/`. It also compares `Dockerfile` ignoring the header comment and `ENV ADDON_ID=` line and reports any other differences.

After syncing:
1. Update `ha-idrac-standard/config.yaml` (`version: "X.Y.Z"`).
2. Confirm `ha-idrac-standard/Dockerfile` still has `ENV ADDON_ID=ha_idrac_standard`.
3. Apply any relevant documentation updates from `ha-idrac-controller-dev/README.md` to `ha-idrac-standard/README.md` (without copying Dev/BETA banners) and update Standard's version in the top-level `README.md` table.
4. Add the new `## X.Y.Z - YYYY-MM-DD` entry to `ha-idrac-standard/CHANGELOG.md`.

## 4. Test and CI Matrix

GitHub Actions ([`.github/workflows/tests.yml`](../.github/workflows/tests.yml)) runs `pytest` on every push and pull request across a two-job matrix:
* `addon_dir: ha-idrac-controller-dev`
* `addon_dir: ha-idrac-standard`

Before committing a release, run the same matrix locally in fresh virtualenvs containing only `pytest` and each add-on's `app/requirements.txt`:

Linux / macOS (`bash`):
```bash
for dir in ha-idrac-controller-dev ha-idrac-standard; do
  python3 -m venv /tmp/venv-$dir
  /tmp/venv-$dir/bin/python -m pip install --upgrade pip -q
  /tmp/venv-$dir/bin/python -m pip install -q pytest -r "$dir/app/requirements.txt"
  ADDON_DIR="$dir" /tmp/venv-$dir/bin/python -m pytest -q
  rm -rf /tmp/venv-$dir
done
```

Windows (PowerShell):
```powershell
foreach ($dir in @("ha-idrac-controller-dev", "ha-idrac-standard")) {
  $venv = Join-Path $env:TEMP "ha_idrac_venv_$dir"
  if (Test-Path $venv) { Remove-Item -Recurse -Force $venv }
  python -m venv $venv
  & "$venv\Scripts\python.exe" -m pip install --upgrade pip -q
  & "$venv\Scripts\python.exe" -m pip install -q pytest -r "$dir/app/requirements.txt"
  $env:ADDON_DIR = $dir
  & "$venv\Scripts\python.exe" -m pytest -q
  Remove-Item -Recurse -Force $venv
}
```

Both jobs should pass with matching test counts.

## 5. Checklist for Tagging a Standard Release (`vX.Y.Z`)

1. [ ] Changes have been tested on real hardware in the Dev add-on.
2. [ ] `python tools/sync_dev_to_standard.py` has been run and `--check` reports no unexpected differences.
3. [ ] `ha-idrac-standard/config.yaml` version bumped to `X.Y.Z`; `ENV ADDON_ID=ha_idrac_standard` intact in `ha-idrac-standard/Dockerfile`.
4. [ ] `ha-idrac-standard/CHANGELOG.md` updated with `## X.Y.Z - YYYY-MM-DD`; `ha-idrac-standard/README.md` and top-level `README.md` version table updated.
5. [ ] `git status --short` and `git diff` checked: no secrets, no `data/` files, no exported JSON, no `entities.txt` or `idrac_dashboard.yaml`.
6. [ ] Fresh-virtualenv `pytest` matrix passes locally for both `ha-idrac-controller-dev` and `ha-idrac-standard`.
7. [ ] Commit and push to `main`, and wait for both GitHub Actions matrix jobs (`pytest (ha-idrac-controller-dev)` and `pytest (ha-idrac-standard)`) to go green.
8. [ ] Create and push the release tag:
   ```bash
   git tag vX.Y.Z
   git push origin vX.Y.Z
   ```
9. [ ] Create a **GitHub Release** for tag `vX.Y.Z` at `https://github.com/Aesgarth/HA-iDRAC/releases/new`, pasting the `## X.Y.Z - YYYY-MM-DD` entry from `ha-idrac-standard/CHANGELOG.md` as the release notes.
