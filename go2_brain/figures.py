#!/usr/bin/env python3
"""3D figures of people he knows, for the app. One file for each person, only on Neo, beside the face data (faces/figures, never in git):
likeness of real people. The app gets one only when it is logged in and that person is in the picture. phone/figure.js draws it.

A figure is made elsewhere and comes as a file (pack). On Neo, for all files in a folder:
    python3 figures.py --take FOLDER            # each goes to the person of that name in faces/people.json; the files in FOLDER are removed
    python3 figures.py --list
"""
import argparse
import gzip
import hashlib
import json
import os
import struct

MAGIC, MOST = b"FIG1", 2_000_000                 # bytes of one file; unpacked at most four times as much


def pack(names, look, shape):
    """names: how this person may be called in the app. look: colours and the like. shape: the packed arrays. -> bytes of the file"""
    head = json.dumps({"names": list(names), "look": look}).encode()
    return gzip.compress(MAGIC + struct.pack("<I", len(head)) + head + shape, 9, mtime=0)


def unpack(data):
    """-> (names, look, shape). ValueError when it is no figure."""
    try:
        if len(data) > MOST:
            raise ValueError
        import io
        with gzip.GzipFile(fileobj=io.BytesIO(data)) as f:
            raw = f.read(4 * MOST + 1)
        if len(raw) > 4 * MOST or raw[:4] != MAGIC:
            raise ValueError
        n = struct.unpack("<I", raw[4:8])[0]
        head, shape = json.loads(raw[8:8 + n].decode()), raw[8 + n:]
        m = struct.unpack("<I", shape[:4])[0]
        if not isinstance(json.loads(shape[4:4 + m].decode())["parts"], dict) or not isinstance(head["look"], dict):
            raise ValueError
        return [str(q) for q in head["names"]], head["look"], shape
    except (OSError, EOFError, ValueError, KeyError, TypeError, struct.error):
        raise ValueError("That is no figure")


class Figures:
    def __init__(self, folder):
        self.folder = folder

    @classmethod
    def beside(cls, book):
        """book: path of faces/people.json"""
        return cls(os.path.join(os.path.dirname(book), "figures"))

    def _file(self, name):
        return os.path.join(self.folder, hashlib.sha256(name.encode()).hexdigest()[:20] + ".fig")

    def key(self, name):
        """What the app asks for: another one after every change, and no name in it. None: there is no figure."""
        try:
            s = os.stat(self._file(name))
        except OSError:
            return None
        return hashlib.sha256("{}|{}|{}".format(name, s.st_mtime_ns, s.st_size).encode()).hexdigest()[:20]

    def get(self, key, people):
        """people: the names he knows now. -> bytes of the file or None"""
        for name in list(people):
            if self.key(name) == key:
                try:
                    with open(self._file(name), "rb") as f:
                        return f.read()
                except OSError:
                    return None
        return None

    def put(self, name, data):
        unpack(data)
        os.makedirs(self.folder, mode=0o700, exist_ok=True)
        tmp = self._file(name) + ".tmp"
        with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "wb") as f:
            f.write(data)
        os.replace(tmp, self._file(name))

    def forget(self, name):
        """This person was deleted."""
        try:
            os.remove(self._file(name))
        except FileNotFoundError:
            pass

    def rename(self, name, new):
        if name != new:
            try:
                os.replace(self._file(name), self._file(new))
            except FileNotFoundError:
                self.forget(new)


def whose(names, people):
    """The one person of the book who is called like this, by the whole name or its first word. None: nobody, or more than one."""
    want = {q.casefold() for q in names}
    fit = [p for p in people if p.casefold() in want] or [p for p in people if p.split() and p.split()[0].casefold() in want]
    return fit[0] if len(fit) == 1 else None


def main():
    ap = argparse.ArgumentParser(description="3D figures of known people (no robot motion)")
    ap.add_argument("--take", metavar="FOLDER")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    from faces import BOOK, Book
    people, figs, bad = Book().people, Figures.beside(BOOK), 0
    if a.take:
        for f in sorted(q for q in os.listdir(a.take) if q.endswith(".fig")):
            path = os.path.join(a.take, f)
            with open(path, "rb") as h:
                data = h.read()
            os.remove(path)
            try:
                who = whose(unpack(data)[0], people)
                if who is None:
                    raise ValueError("nobody with exactly this name is known to him, or more than one. Teach him the face first, then send the figure again")
                figs.put(who, data)
                print("%s: stored for %s" % (f, who))
            except ValueError as e:
                bad += 1
                print("%s: NOT stored, %s" % (f, e))
    if a.list or a.take:
        for n in sorted(people):
            print("%-20s %s" % (n, "own figure" if figs.key(n) else "neutral figure"))
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
