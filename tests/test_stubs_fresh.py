"""The committed iceoryx2 stubs in typings/ must match the installed iceoryx2.

The stub package fully shadows the real one for the type checker, so stale
stubs fail silently: removed APIs still look present. This regenerates the
stubs into a temp dir and diffs them against the committed copy.
"""

import difflib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
GENERATOR = ROOT / "scripts" / "gen_iceoryx2_stubs.py"
COMMITTED = ROOT / "typings" / "iceoryx2"

FIX_HINT = (
    "typings/iceoryx2 is out of date with the installed iceoryx2. Run\n"
    "    uv run python scripts/gen_iceoryx2_stubs.py\n"
    "and review the diff (especially the hand-verified return-type tables in the script)."
)


def test_stubs_match_installed_iceoryx2(tmp_path: Path) -> None:
    subprocess.run(
        [sys.executable, str(GENERATOR), "--out-dir", str(tmp_path)],
        check=True,
        capture_output=True,
    )

    fresh = {p.name: p.read_text() for p in tmp_path.glob("*.pyi")}
    committed = {p.name: p.read_text() for p in COMMITTED.glob("*.pyi")}

    assert fresh.keys() == committed.keys(), (
        f"stub file set differs: missing={sorted(fresh.keys() - committed.keys())} "
        f"extra={sorted(committed.keys() - fresh.keys())}\n{FIX_HINT}"
    )
    for name, text in fresh.items():
        if text != committed[name]:
            diff = "".join(
                difflib.unified_diff(
                    committed[name].splitlines(keepends=True),
                    text.splitlines(keepends=True),
                    f"committed/{name}",
                    f"fresh/{name}",
                    n=1,
                )
            )
            raise AssertionError(f"{name} differs:\n{diff[:3000]}\n{FIX_HINT}")
