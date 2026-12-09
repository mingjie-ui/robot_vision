# -*- coding: utf-8 -*-
"""_strip_stray_paren.py: remove lone right-paren lines that directly follow a
closing triple-quote line (a typo pattern in hand-written patch scripts).

Only lines whose stripped text is exactly a right paren, AND whose previous
non-empty line is exactly three double-quotes, are removed.
"""
import io
import sys

TRIPLE = '"' * 3

for path in sys.argv[1:]:
    lines = io.open(path, encoding="utf-8").read().split("\n")
    out = []
    removed = 0
    for ln in lines:
        if ln.strip() == ")" and out and out[-1].strip() == TRIPLE:
            removed += 1
            continue
        out.append(ln)
    io.open(path, "w", encoding="utf-8", newline="").write("\n".join(out))
    print("[strip] %s removed %d lines" % (path, removed))
