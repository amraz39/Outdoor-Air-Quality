"""Prepare and optionally publish a redacted rewrite of the GitHub main branch.

Usage (from the project root):
    .venv\Scripts\python.exe rewrite_github_history.py prepare
    .venv\Scripts\python.exe rewrite_github_history.py push backup\github-history.N

The push uses an exact force-with-lease and refuses staged changes, unexpected
remote refs, or a moved local branch. The current uncommitted working files are
backed up and are never committed. Backup files contain the original history and
may contain private information. Keep the backup folder private.
"""
import argparse
import ipaddress
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
REMOTE = "origin"
BRANCH = "main"


def run(args, cwd=ROOT, *, capture=True, binary=False, check=True):
    result = subprocess.run(args, cwd=str(cwd), stdout=subprocess.PIPE if capture else None,
                            stderr=subprocess.PIPE if capture else None, check=False)
    if check and result.returncode:
        # Do not echo commands or error output: URLs and configuration can be private.
        raise RuntimeError(f"{args[0]} failed (exit {result.returncode})")
    if not capture:
        return result
    return result.stdout if binary else result.stdout.decode("utf-8", errors="replace").strip()


def git(*args, cwd=ROOT, **kwargs):
    return run(["git", *map(str, args)], cwd=cwd, **kwargs)


def private_identifiers():
    text = (ROOT / "secrets.h").read_text(encoding="utf-8")
    match = re.search(r'^\s*#define\s+BLYNK_SERVER\s+"([^"\r\n]+)"', text, re.M)
    if not match:
        raise RuntimeError("BLYNK_SERVER not found in secrets.h")
    server = match.group(1)
    if not ipaddress.ip_address(server).is_private:
        raise RuntimeError("BLYNK_SERVER is not a private IP; review redactions manually")
    user = os.environ.get("USERNAME", "")
    if not re.fullmatch(r"[A-Za-z0-9._ -]+", user):
        raise RuntimeError("Windows profile name unavailable or requires manual review")
    return server, user


def remote_head():
    text = git("ls-remote", "--heads", "--tags", REMOTE)
    refs = [line.split("\t", 1) for line in text.splitlines() if "\t" in line]
    if len(refs) != 1 or refs[0][1] != "refs/heads/main":
        raise RuntimeError("Remote branches or tags changed; review all refs before rewriting")
    return refs[0][0]


def check_local(expected):
    if git("symbolic-ref", "--short", "HEAD") != BRANCH:
        raise RuntimeError("The local checkout is not on main")
    if git("rev-parse", "HEAD") != expected:
        raise RuntimeError("Local main moved or contains commits not on GitHub")
    check = git("diff", "--cached", "--quiet", capture=False, check=False)
    if check.returncode != 0:
        raise RuntimeError("The index has staged changes; preserve or unstage them first")


def create_backup_dir():
    parent = ROOT / "backup"
    parent.mkdir(exist_ok=True)
    for number in range(1, 10000):
        path = parent / f"github-history.{number}"
        try:
            path.mkdir()
            return path
        except FileExistsError:
            continue
    raise RuntimeError("Could not allocate a backup directory")


def backup_worktree(folder):
    modified = git("diff", "--name-only", "-z", binary=True).split(b"\0")
    untracked = git("ls-files", "--others", "--exclude-standard", "-z", binary=True).split(b"\0")
    names = sorted({os.fsdecode(n) for n in modified + untracked if n})
    for name in names:
        source = (ROOT / name).resolve()
        if not source.is_relative_to(ROOT.resolve()):
            raise RuntimeError("A changed path resolves outside the project")
        if source.is_file():
            dest = folder / "working-tree" / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, dest)
    (folder / "working-status.txt").write_bytes(git("status", "--porcelain=v1", "-z", binary=True))
    return len(names)


def find_filter_script():
    candidates = []
    if os.environ.get("GIT_FILTER_REPO_SCRIPT"):
        candidates.append(Path(os.environ["GIT_FILTER_REPO_SCRIPT"]))
    local = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "Python"
    if local.is_dir():
        candidates.extend(sorted(local.glob("Python*/Lib/site-packages/git_filter_repo.py"), reverse=True))
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise RuntimeError("git-filter-repo Python script not found; set GIT_FILTER_REPO_SCRIPT")


def check_history(repo, server, username):
    """Scan all reachable blobs and commit messages without displaying matches."""
    win_path = re.compile(rb"(?i)[a-z]:[\\\\/]users[\\\\/]" + re.escape(username.encode("utf-8")))
    needle = server.encode("utf-8")
    objects = git("rev-list", "--objects", "--all", cwd=repo).splitlines()
    count = 0
    for entry in objects:
        oid = entry.split(" ", 1)[0]
        if git("cat-file", "-t", oid, cwd=repo) != "blob":
            continue
        blob = git("cat-file", "blob", oid, cwd=repo, binary=True)
        count += 1
        if needle in blob or win_path.search(blob):
            raise RuntimeError("A reachable historical blob still contains a target identifier")
    messages = git("log", "--all", "--format=%B", cwd=repo, binary=True)
    if needle in messages or win_path.search(messages):
        raise RuntimeError("A reachable commit message still contains a target identifier")
    return count


def prepare():
    expected = remote_head()
    check_local(expected)
    server, user = private_identifiers()
    backup = create_backup_dir()
    count = backup_worktree(backup)
    original_count = int(git("rev-list", "--count", expected))
    # The bundle includes all local refs so the original history remains recoverable.
    git("bundle", "create", backup / "original-history.bundle", "--all")
    git("bundle", "verify", backup / "original-history.bundle")
    repo = backup / "rewritten.git"
    git("init", "--bare", "--initial-branch=main", repo)
    original_git = Path(git("rev-parse", "--absolute-git-dir"))
    git("fetch", "--no-tags", original_git, f"{expected}:refs/heads/main", cwd=repo)
    filter_script = find_filter_script()
    # The redaction expressions are transient and never printed or committed.
    path_pattern = r"(?i)[a-z]:[\\\\/]Users[\\\\/]" + re.escape(user)
    with tempfile.TemporaryDirectory(prefix="aq-history-redact-") as temp:
        expr = Path(temp) / "expressions.txt"
        expr.write_text(f"literal:{server}==>YOUR_BLYNK_SERVER_IP\n"
                        f"regex:{path_pattern}==>C:/Users/<user>\n", encoding="utf-8")
        run([sys.executable, str(filter_script), "--force", "--replace-text", str(expr),
             "--replace-message", str(expr)], cwd=repo)
    rewritten = git("rev-parse", "refs/heads/main", cwd=repo)
    rewritten_count = int(git("rev-list", "--count", rewritten, cwd=repo))
    if rewritten == expected or rewritten_count != original_count:
        raise RuntimeError("Rewrite did not change history or changed the commit count")
    scanned = check_history(repo, server, user)
    manifest = {"old_head": expected, "new_head": rewritten, "commit_count": original_count,
                "blob_count": scanned, "worktree_files_backed_up": count}
    (backup / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print("Prepared and verified rewrite:", backup)
    print("Original and rewritten commits:", expected[:12], "->", rewritten[:12])
    print("Commits:", original_count, "reachable blobs checked:", scanned,
          "working files backed up:", count)
    return backup


def push(backup):
    backup = Path(backup).resolve()
    allowed = (ROOT / "backup").resolve()
    if not backup.is_relative_to(allowed):
        raise RuntimeError("Backup must be inside this project's backup directory")
    manifest = json.loads((backup / "manifest.json").read_text(encoding="utf-8"))
    old, new = manifest["old_head"], manifest["new_head"]
    repo = backup / "rewritten.git"
    check_local(old)
    if remote_head() != old:
        raise RuntimeError("Remote main changed since preparation; nothing was pushed")
    if git("rev-parse", "refs/heads/main", cwd=repo) != new:
        raise RuntimeError("Prepared history no longer matches the verified manifest")
    server, user = private_identifiers()
    check_history(repo, server, user)
    # Exact lease protects against overwriting a concurrent remote update.
    url = git("remote", "get-url", REMOTE)
    git("push", f"--force-with-lease=refs/heads/main:{old}", url,
        "refs/heads/main:refs/heads/main", cwd=repo)
    if remote_head() != new:
        raise RuntimeError("Push completed but remote verification failed; inspect before retrying")
    # Fetch and reset only the index/branch; the user's working files stay in place.
    check_local(old)
    git("fetch", "--no-tags", REMOTE)
    git("reset", "--mixed", new)
    print("GitHub main and local main now point to:", new[:12])
    print("Uncommitted working files remain in place; original history backup:", backup)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "push"))
    parser.add_argument("backup", nargs="?")
    args = parser.parse_args()
    if args.action == "prepare":
        prepare()
    elif args.backup:
        push(args.backup)
    else:
        parser.error("push requires the prepared backup directory")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError) as exc:
        print("History rewrite stopped:", str(exc), file=sys.stderr)
        sys.exit(1)
