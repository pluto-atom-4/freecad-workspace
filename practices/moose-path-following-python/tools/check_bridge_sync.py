"""Fail if the repo's MCP bridge controller copies differ from the installed MCP server source."""

import argparse
import filecmp
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CONTROLLERS = HERE.parent / "controllers"
DEFAULT_SOURCE = Path.home() / ".local/opt/webotMCP/controllers"
CONTROLLER_DIRS = ("mcp_bridge", "mcp_robot")


def repo_files() -> list[Path]:
    return sorted(p for d in CONTROLLER_DIRS for p in (CONTROLLERS / d).rglob("*.py") if "__pycache__" not in p.parts)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE, help="MCP server controllers folder")
    args = parser.parse_args()

    problems = []
    for repo_file in repo_files():
        rel = repo_file.relative_to(CONTROLLERS)
        src = args.source / rel
        if not src.is_file():
            problems.append(f"missing upstream: {rel}")
        elif not filecmp.cmp(repo_file, src, shallow=False):
            problems.append(f"differs: {rel}")

    if problems:
        print(f"bridge copies out of sync with {args.source}:")
        print("\n".join(f"  {p}" for p in problems))
        print("Re-run install_bridge_into_world, then commit the updated files.")
        return 1
    print(f"bridge copies match {args.source} ({len(repo_files())} files)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
