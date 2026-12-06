from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parents[1]
ADDON_FOLDERS = (
    "ha-idrac-controller",
    "ha-idrac-controller-dev",
    "ha-idrac-standard",
)


@pytest.mark.parametrize("addon_folder", ADDON_FOLDERS)
def test_run_sh_shebang_lf_and_dockerfile_reference(addon_folder):
    addon_dir = ROOT / addon_folder
    run_sh = addon_dir / "run.sh"
    dockerfile = addon_dir / "Dockerfile"

    assert run_sh.is_file(), f"Missing {run_sh}"
    assert dockerfile.is_file(), f"Missing {dockerfile}"

    raw = run_sh.read_bytes()
    assert b"\r\n" not in raw and b"\r" not in raw, f"{addon_folder}/run.sh contains CR/CRLF bytes"
    assert raw.startswith((b"#!/bin/bash\n", b"#!/usr/bin/env bash\n")), (
        f"{addon_folder}/run.sh must start with a bash shebang"
    )

    df_text = dockerfile.read_text(encoding="utf-8")
    assert "run.sh" in df_text, f"{addon_folder}/Dockerfile does not reference run.sh"
