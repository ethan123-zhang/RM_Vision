"""Collapse the token-per-line PDF extraction into readable per-page paragraphs."""
import os
import re
import sys

SRC = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(SRC, "norm")
FILES = ["rules.txt", "build.txt", "entry.txt"]


def normalize(raw):
    parts = re.split(r"\n\n===== PAGE (\d+) =====\n", raw)
    pages = []
    for i in range(1, len(parts), 2):
        num, body = parts[i], parts[i + 1]
        lines = [ln.strip() for ln in body.split("\n")]
        text = "".join(ln for ln in lines if ln)
        text = re.sub(r"\s+", " ", text).strip()
        # break long paragraphs on sentence punctuation so reading/limits behave
        chunks, buf, cnt = [], "", 0
        for ch in text:
            buf += ch
            cnt += 1
            if ch in "。；！？" and cnt > 60:
                chunks.append(buf)
                buf, cnt = "", 0
        if buf:
            chunks.append(buf)
        pages.append((int(num), "\n".join(chunks)))
    return pages


def main():
    os.makedirs(OUT, exist_ok=True)
    for name in FILES:
        path = os.path.join(SRC, name)
        if not os.path.exists(path):
            continue
        with open(path, encoding="utf-8", errors="replace") as f:
            raw = f.read()
        pages = normalize(raw)
        dst = os.path.join(OUT, name.replace(".txt", ".norm.txt"))
        with open(dst, "w", encoding="utf-8") as f:
            for num, body in pages:
                f.write("\n===== PAGE %d =====\n" % num)
                f.write(body + "\n")
        print("%s: %d pages, %d chars -> %s" % (name, len(pages), sum(len(b) for _, b in pages), dst))


if __name__ == "__main__":
    main()