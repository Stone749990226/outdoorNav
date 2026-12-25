"""Clone missing dependencies. Never switch branches or overwrite existing work."""
import argparse
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    for repo in json.loads((ROOT / "tools/sources.json").read_text())["repos"]:
        path = ROOT / repo["name"]
        if path.exists():
            if not (path / ".git").exists():
                raise SystemExit(f"Not a Git checkout: {path}")
            print(f"Keep {path} (update separately)", flush=True)
            subprocess.run(["git", "-C", str(path), "status", "-sb"], check=True)
            continue
        command = ["git", "clone", "--branch", repo["branch"], repo["url"], str(path)]
        print(*command, flush=True)
        if not args.dry_run:
            subprocess.run(command, check=True)
            if repo["name"] == "robonix":
                subprocess.run(["git", "submodule", "update", "--init", "--", "capabilities/lib"],
                               cwd=path, check=True)


if __name__ == "__main__":
    main()
