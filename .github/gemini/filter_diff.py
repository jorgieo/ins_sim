"""Filter a pull request diff before Gemini reviews it.

Used by .github/workflows/gemini-pr-review.yml. Reads the unified diff
written by `gh pr diff`, drops the files that are not worth reviewing
(lockfiles, build output, test fixtures) and caps what is left, so they
cost no input tokens. Standard library only.

Usage: python filter_diff.py FULL_DIFF OUT_DIR [MAX_BYTES]

Writes OUT_DIR/pr.diff (the diff to review) and OUT_DIR/skipped.txt (one
line per file left out, with the reason). When GITHUB_OUTPUT is set, also
writes `reviewable=true|false` there.
"""

import codecs
import os
import re
import sys

LOCKFILE_NAMES = {"package-lock.json", "uv.lock", "poetry.lock"}
EXCLUDED_DIRS = {"dist", "build"}  # at any depth, like .gitignore's build/
EXCLUDED_PREFIXES = ("tests/fixtures/",)
DEFAULT_MAX_BYTES = 200_000

# Lines inside a file section that name a path, besides its header.
PATH_LINES = re.compile(r"^(--- |\+\+\+ |rename from |rename to |copy from |copy to )(.+)$")
QUOTED_OR_BARE = re.compile(r'"(?:[^"\\]|\\.)*"|\S+')


def unquote(path):
    """Undo git's C-style quoting of unusual paths ("a/caf\\303\\251")."""
    path = path.strip()
    if len(path) >= 2 and path[0] == path[-1] == '"':
        raw = codecs.escape_decode(path[1:-1].encode("utf-8"))[0]
        return raw.decode("utf-8", "replace")
    return path


def strip_prefix(path):
    """Drop the a/ or b/ of a diff path; None for /dev/null."""
    if path == "/dev/null":
        return None
    return path[2:] if path[:2] in ("a/", "b/") else path


def exclusion_reason(path):
    """Return why `path` is excluded, or None to keep it."""
    name = path.rsplit("/", 1)[-1]
    if name in LOCKFILE_NAMES or name.endswith(".lock"):
        return "lockfile"
    if any(part in EXCLUDED_DIRS for part in path.split("/")[:-1]):
        return "build output"
    if path.startswith(EXCLUDED_PREFIXES):
        return "test fixture"
    return None


def header_paths(header):
    """Both paths of a `diff --git a/X b/Y` line.

    Git quotes unusual paths; unquoted paths may contain spaces, so ` b/` is
    ambiguous: then try every split and return them all. The other path
    lines in the section settle it anyway.
    """
    rest = header[len("diff --git "):].rstrip("\n")
    if '"' in rest:
        tokens = QUOTED_OR_BARE.findall(rest)
        if len(tokens) == 2:
            return [strip_prefix(unquote(t)) for t in tokens]
    paths = []
    for m in re.finditer(r" b/", rest):
        a, b = rest[: m.start()], rest[m.end():]
        if a.startswith("a/"):
            paths += [a[2:], b]
    return paths or [rest]


def labelled_paths(section):
    """(label, path) for each path line before the first hunk."""
    found = []
    for line in section.split("\n")[1:]:
        if line.startswith("@@"):
            break
        m = PATH_LINES.match(line)
        if m:
            label, path = m.group(1).strip(), unquote(m.group(2))
            if label in ("---", "+++"):
                path = strip_prefix(path)
            if path:
                found.append((label, path))
    return found


def split_sections(text):
    """Split a diff into one chunk per file, each starting at `diff --git`."""
    sections, current = [], []
    # Split on \n only: str.splitlines() also breaks on \r, \f, \v and
    # Unicode separators, which can appear inside changed lines.
    for line in text.split("\n"):
        line += "\n"
        if line.startswith("diff --git ") and current:
            sections.append(current)
            current = []
        current.append(line)
    if current:
        current[-1] = current[-1][:-1]  # the last piece had no newline
        sections.append(current)
    return ["".join(s) for s in sections if s[0].startswith("diff --git ")]


def section_paths(section):
    """The paths a section touches: from its ---/+++/rename/copy lines when
    it has any, else (binary files, mode-only changes) from its header."""
    labelled = [p for _, p in labelled_paths(section)]
    return labelled or header_paths(section.split("\n")[0])


def display_path(section):
    """The new path of a section (the old one for a deletion)."""
    found = dict(labelled_paths(section))
    for label in ("+++", "rename to", "copy to", "---"):
        if label in found:
            return found[label]
    return header_paths(section.split("\n")[0])[-1]


def filter_diff(text, max_bytes):
    """Return (kept diff text, list of 'path: reason' lines)."""
    kept, skipped, size = [], [], 0
    for section in split_sections(text):
        path = display_path(section)
        # Skip only when every path is excluded: a file moved out of an
        # excluded folder into reviewed code (or the reverse) is reviewed,
        # so a rename cannot hide new code from the review.
        reasons = [exclusion_reason(p) for p in section_paths(section)]
        if reasons and all(reasons):
            skipped.append(f"{path}: {exclusion_reason(path) or reasons[0]}")
            continue
        n = len(section.encode("utf-8"))
        if size + n > max_bytes:
            skipped.append(f"{path}: omitted, review size cap of {max_bytes} bytes reached")
            continue
        kept.append(section)
        size += n
    return "".join(kept), skipped


def main(argv):
    if len(argv) not in (3, 4):
        sys.exit(__doc__)
    full_diff, out_dir = argv[1], argv[2]
    max_bytes = int(argv[3]) if len(argv) == 4 else DEFAULT_MAX_BYTES

    with open(full_diff, encoding="utf-8", errors="replace", newline="") as f:
        text = f.read()
    kept, skipped = filter_diff(text, max_bytes)

    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "pr.diff"), "w", encoding="utf-8", newline="") as f:
        f.write(kept)
    with open(os.path.join(out_dir, "skipped.txt"), "w", encoding="utf-8") as f:
        f.write("".join(line + "\n" for line in skipped))

    print(f"Diff to review: {len(kept.encode('utf-8'))} bytes "
          f"(from {len(text.encode('utf-8'))} bytes)")
    print(f"Files left out: {len(skipped)}")
    for line in skipped:
        print(f"  {line}")

    output = os.environ.get("GITHUB_OUTPUT")
    if output:
        with open(output, "a", encoding="utf-8") as f:
            f.write(f"reviewable={'true' if kept.strip() else 'false'}\n")


if __name__ == "__main__":
    main(sys.argv)
