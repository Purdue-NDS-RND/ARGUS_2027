#!/usr/bin/env python3
"""Make a copy of an old notebook that can be public (DAT-02). No ROS.

  python3 tools/training/clean_notebook.py <old.ipynb> --out <clean.ipynb>

Out go: every key and every address, any long word of letters and digits
mixed (a key that nothing names), the cells' outputs and counts,
attachments, and all metadata but the kernel's name (Colab keeps the
account and the file's Drive id there). The result is then read the way
scripts/secret_scan.py reads a pull request, and is not written if anything
in it still looks like a secret. Read it yourself before committing it.

The 2026 notebook is not in the repo. Whoever has it runs this; if the lead
wants it kept, the copy goes to tools/training/legacy/. A key that was ever
in a shared notebook has to be revoked: cleaning a copy does not do that.

Exit code 0 when written, 2 when not.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

for folder in (Path(__file__).resolve().parent, Path(__file__).resolve().parents[2] / "scripts"):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import redact  # noqa: E402
import secret_scan  # noqa: E402


class NotebookError(ValueError):
    """The notebook cannot be made public. The message says why, never what the secret is."""


def clean(notebook: Dict[str, Any]) -> Dict[str, Any]:
    cells = []
    for cell in notebook.get("cells", []):
        source = cell.get("source", "")
        text = redact.strip_opaque(redact.strip_addresses(redact.strip_keys("".join(source) if isinstance(source, list) else str(source))))
        kept: Dict[str, Any] = {"cell_type": str(cell.get("cell_type", "code")), "metadata": {}, "source": text.splitlines(keepends=True)}
        if kept["cell_type"] == "code":
            kept.update(execution_count=None, outputs=[])
        cells.append(kept)
    kernel = notebook.get("metadata", {}).get("kernelspec", {})
    metadata = {"kernelspec": {"name": str(kernel.get("name", "python3")), "display_name": redact.strip_opaque(str(kernel.get("display_name", "Python 3")))}}
    return {"nbformat": 4, "nbformat_minor": 4, "metadata": metadata, "cells": cells}


def write_clean(source: Path, out: Path) -> int:
    """Writes the clean copy and returns how many cells it has."""
    if source.resolve() == out.resolve():
        raise NotebookError("the copy would be written over the original")
    try:
        notebook = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise NotebookError(f"{source.name} could not be read as a notebook ({type(error).__name__})") from None
    cleaned = clean(notebook)
    left = [f"cell {number}, line {line_number}: {kind}" for number, cell in enumerate(cleaned["cells"], start=1) for line_number, line in enumerate(cell["source"], start=1)
            for kind in secret_scan.secret_findings(line)]  # fmt: skip
    if left:
        raise NotebookError("this still looks like a secret, take it out of the original by hand:\n  " + "\n  ".join(left))
    out.write_text(json.dumps(cleaned, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    return len(cleaned["cells"])


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Make a copy of an old notebook with no keys, addresses, outputs or account in it (DAT-02).")
    parser.add_argument("notebook")
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    try:
        cells = write_clean(Path(args.notebook), Path(args.out))
    except NotebookError as error:
        print(f"clean_notebook: {error}", file=sys.stderr)
        return 2
    print(f"{cells} cell(s) written to {Path(args.out).name}: read it before it is committed, and revoke any key the original had")
    return 0


if __name__ == "__main__":
    sys.exit(main())
