"""English page (server/ui_lang_en.py): the tables hold together, and every Turkish message the robot can send
comes out in English through the page's own translator (run in node). No robot needed.

    python tools/test_ui_lang.py

Every Turkish string in the server modules (f-strings filled with sample values) must come out with no Turkish
letter left. A few texts the page builds from two messages are checked too. Needs node on the PATH.
"""
import ast
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SERVER = os.path.join(HERE, "..", "server")
sys.path.insert(0, SERVER)
import ui_lang_en  # noqa: E402

TR = re.compile(r"[çğıöşüÇĞİÖŞÜ]")
MODULES = ["encounter.py", "operator_mode.py", "motion_probe.py", "motion_est.py", "route_follow.py",
           "duckie_teleop_server.py"]
# Turkish strings that never reach the page (log lines, trace notes) or only as part of a longer message
NOT_SHOWN = {
    "Lütfen, siz geçin.", "Bekleyin lütfen, ben geçeceğim.",   # what the clips say (voice_clips.py)
}
fails = []


def check(name, ok, info=None):
    if not ok:
        fails.append(name + ("" if info is None else f"  [{info}]"))
    print(("PASS " if ok else "FAIL ") + name + ("" if ok or info is None else f"  [{info}]"))


# ---- 1. the tables
ph = re.compile(r"\{([#@]?)(\d)\}")
for tr, en in ui_lang_en.TEMPLATES:
    a = sorted(int(m.group(2)) for m in ph.finditer(tr))
    b = sorted(set(int(m.group(2)) for m in ph.finditer(en)))
    if a != list(range(len(a))) or b != a:
        check(f"template placeholders match: {tr!r}", False, en)
check("templates: every Turkish part has its English", not any(f.startswith("template") for f in fails))
check("no English left Turkish", not [e for e in list(ui_lang_en.EXACT.values()) + [t[1] for t in ui_lang_en.TEMPLATES]
                                      if TR.search(e) and "Dil" not in e and "Türkçe" not in e])
data = json.loads(ui_lang_en.page_json().replace("<\\/", "</"))
check("page tables parse", len(data["exact"]) == len(ui_lang_en.EXACT) and len(data["tpl"]) == len(ui_lang_en.TEMPLATES))
check("page tables cannot close the script", "</" not in ui_lang_en.page_json())


# ---- 2. the robot's messages, from the code
def sample(node):
    """A Turkish string as the robot would send it: names -> P07, formatted numbers -> 1.2, others -> 3."""
    if isinstance(node, ast.Constant):
        return node.value
    out = []
    for v in node.values:
        if isinstance(v, ast.Constant):
            out.append(v.value)
            continue
        src = ast.unparse(v.value)
        if v.format_spec is not None:
            out.append("1.2")
        elif re.search(r"name|who|code|person|lbl", src):
            out.append("P07" if "lbl" not in src else "İYİ")
        else:
            out.append("3")
    return "".join(out)


def docstrings(tree):
    out = set()
    for n in ast.walk(tree):
        if isinstance(n, (ast.Module, ast.FunctionDef, ast.ClassDef)) and n.body and isinstance(n.body[0], ast.Expr) \
                and isinstance(n.body[0].value, ast.Constant):
            out.add(id(n.body[0].value))
    return out


messages = set()
for mod in MODULES:
    src = open(os.path.join(SERVER, mod), encoding="utf-8").read()
    if mod == "duckie_teleop_server.py":          # the Python part only: the page is checked in the browser
        a = src.index('HTML_PAGE = r"""')
        b = src.index('"""', a + 20) + 3
        src = src[:a] + "HTML_PAGE = ''" + src[b:]
    tree = ast.parse(src)
    skip = docstrings(tree)
    inner = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.JoinedStr):
            inner.update(id(v) for v in n.values)
    for n in ast.walk(tree):
        if id(n) in skip or id(n) in inner:
            continue
        if isinstance(n, (ast.Constant, ast.JoinedStr)) and (not isinstance(n, ast.Constant) or isinstance(n.value, str)):
            s = " ".join(sample(n).split())
            if TR.search(s) and s not in NOT_SHOWN:
                messages.add(s)
# texts the page builds from two of them
messages.update({
    "Son 3/3 karşılaşma: 2 yol verdi, 1 yol vermedi. Robot yol verecek.",
    "Son 3/3 karşılaşma: 2 yol verdi, 1 yol vermedi. → İYİ.",
    "Son 4/5 karşılaşma: 1 yol verdi, 3 yol vermedi. → KÖTÜ. Tekerlek hareket etmedi.",
    "Robot kalkarken robota doğru yürüdü, önce o geçti: yol vermedi (0). Kişinin geçmesi bekleniyor.",
    "Yoldan kenara çekildi: yol verdi (+1). Robot geçerken kişi yürürse sonuç 'yol vermedi' olur.",
    "Duraklatıldı: sayfa cevap vermedi. Otonoma Al ile devam eder. Otonoma Al ile devam eder.",
    "Robot durdu: Tekerlekler durduruldu; robot karar vermeden önce her zaman durur.",
    "1. İnsan tespit edildi", "3 Kimlik",
    "Gözlem sonucu: Yerinde bekledi: yol verdi (+1).",
    "Simülasyon: Biri (sim: yielded) → yol verme oranı 0.67.",
})
check(f"found the robot's Turkish messages ({len(messages)})", len(messages) > 150, len(messages))

# ---- 3. through the page's translator
node = shutil.which("node")
if not node:
    print("SKIP translator run: node is not on the PATH")
else:
    page = open(os.path.join(SERVER, "duckie_teleop_server.py"), encoding="utf-8").read()
    a = page.index("const UI_EN = /*__UI_LANG_EN__*/null;")
    b = page.index("if (LANG === 'en') {", a)
    # the page is a raw string in Python, so the file holds the script exactly as the browser gets it
    js = page[a:b].replace("/*__UI_LANG_EN__*/null", ui_lang_en.page_json(), 1) \
        .replace("try { if (UI_EN && localStorage.getItem('uiLang') === 'en') LANG = 'en'; } catch (_) {}", "LANG = 'en';") \
        .replace("document.documentElement.lang = LANG;", "")
    js += "\nconst inp = JSON.parse(require('fs').readFileSync(0, 'utf8'));\n" \
          "process.stdout.write(JSON.stringify(inp.map((s) => [s, T(s)])));\n"
    with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False, encoding="utf-8") as f:
        f.write(js)
        path = f.name
    try:
        r = subprocess.run([node, path], input=json.dumps(sorted(messages)), capture_output=True, text=True,
                           encoding="utf-8", timeout=60)
    finally:
        os.unlink(path)
    check("translator runs in node", r.returncode == 0, r.stderr[-400:])
    if r.returncode == 0:
        left = [(s, e) for s, e in json.loads(r.stdout) if TR.search(e)]
        for s, e in left:
            print("   still Turkish:", s, "=>", e)
        check("every robot message comes out in English", not left, len(left))

print(f"\n{len(fails)} failed")
sys.exit(1 if fails else 0)
