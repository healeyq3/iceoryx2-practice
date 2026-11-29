"""Typing is enforced: basedpyright (strict, see pyproject.toml) reports nothing."""

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def test_basedpyright_is_clean() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "basedpyright", "--outputjson"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    summary = result.stdout[result.stdout.rfind('"summary"') :]
    assert '"errorCount": 0' in summary and '"warningCount": 0' in summary, result.stdout[-4000:]
