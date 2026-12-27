"""Do the links from the README into the code still point at the right lines?

    python3 checks/readme.py          names the ones that are off
    python3 checks/readme.py --fix    and corrects them

A link such as [`Motor.solve`](model/motor_solver.py#L238) must open the line where that function, class or constant is defined."""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
README = ROOT / "README.md"


def defined(lines, name):
    """number of the line that defines name; Class.method looks inside the class"""
    first = 0
    if "." in name:
        first = defined(lines, name.split(".")[0])
        name = name.split(".")[1]
        if not first:
            return 0
    n = re.escape(name)
    ways = (
        rf"^(export )?(async )?(def|class|function|const) {n}\b",  # at the left edge
        rf"^{n}\b.*?=[^=]",
        rf"^\s+(async )?(def )?{n} ?\([^;]*\)( -> [^:]+)? ?[:{{]",  # inside a class
        rf"^const .*?\b{n} = ",
        rf"^(static )?(inline )?(double|void|int) {n}\(",  # C
    )
    for way in ways[2:3] if first else ways:
        for k, line in enumerate(lines[first:], first + 1):
            if re.search(way, line):
                return k
    return 0


def main():
    text, bad, fix = README.read_text(), [], "--fix" in sys.argv
    files = {}

    def check(m):
        name, path, _, line = m.groups()
        f = ROOT / path
        if not f.exists():
            bad.append(f"{path} does not exist")
            return m[0]
        if line is None:
            return m[0]
        k = defined(files.setdefault(path, f.read_text().split("\n")), name)
        if k != int(line):
            bad.append(f"{name} in {path}: line {k or '?'}, not {line}")
        return f"[`{name}`]({path}#L{k})" if k else m[0]

    out = re.sub(r"\[`([^`\]]+)`\]\((?!http|#)([^)#]+)(#L(\d+))?\)", check, text)
    if fix and out != text:
        README.write_text(out)
    n = len(re.findall(r"\]\([^)]+#L\d+\)", out))
    print("\n".join(bad))
    print(f"{n} links to functions, {len(bad)} {'corrected' if fix else 'off'}")
    sys.exit(bool(bad) and not fix)


if __name__ == "__main__":
    main()
