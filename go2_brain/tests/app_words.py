"""Every English text the app can show: the pages, and the texts in its programs. For test_lang.py: each needs an Azerbaijani one in phone/az.js."""
import html, os, re
from html.parser import HTMLParser

PHONE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "phone")


class Page(HTMLParser):
    def __init__(self):
        super().__init__(); self.out, self.skip = [], 0
    def handle_starttag(self, tag, attrs):
        self.skip = tag in ("script", "style")
        self.out += [v for k, v in attrs if k in ("aria-label", "placeholder", "alt", "title") and v]
    def handle_endtag(self, tag):
        self.skip = 0
    def handle_data(self, d):
        if not self.skip and d.strip():
            self.out.append(" ".join(d.split()))


def words():
    out = {}
    for f in ("index.html", "login.html"):
        p = Page(); p.feed(open(os.path.join(PHONE, f), encoding="utf-8").read())
        for v in p.out:
            out.setdefault(v, f)
    for f in ("app.js", "faces.js", "wifi.js", "login.html"):
        s = open(os.path.join(PHONE, f), encoding="utf-8").read()
        if f == "login.html":
            s = s[s.index("<script>"):]
        s = "\n".join(re.sub(r"(^|\s)//.*$", "", l) for l in s.split("\n"))
        for v in re.findall(r'"((?:[^"\\\n]|\\.)*)"', s) + [re.sub(r"\$\{[^}]*\}", "{}", q) for q in re.findall(r"`([^`]*)`", s)]:
            v = v.strip()
            if re.match(r"[A-Z]?[a-z’]+[ ,.:?!]+[A-Za-z“]|[A-Z][a-z]+[.!?]?$", v) and not re.search(r"[<>=;{}#]|\bpx\b|/[a-z]", v):
                out.setdefault(v, f)
    return out


if __name__ == "__main__":
    for k, f in words().items():
        print(f.split(".")[0][:5], "|", k)
