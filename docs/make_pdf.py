"""
Build docs/HARDWARE_DESIGN.pdf from docs/HARDWARE_DESIGN.md.

    python docs/make_pdf.py

Markdown -> HTML (python-markdown), Mermaid diagrams and KaTeX maths rendered
in headless Chrome/Edge (libraries from cdnjs/jsDelivr, so network access is
needed), then printed to A4 PDF. Run make_figures.py first if figures changed.
"""
import html
import os
import re
import subprocess
import sys

import markdown

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "HARDWARE_DESIGN.md")
TMP = os.path.join(HERE, "_HARDWARE_DESIGN_print.html")
OUT = os.path.join(HERE, "HARDWARE_DESIGN.pdf")
BROWSERS = [
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
]

text = open(SRC, encoding="utf-8").read()
# python-markdown needs a blank line before a list that follows a paragraph
text = re.sub(r"(?m)^((?![-*] |\d+\. |\|)[^\n]*\S)\n(?=(?:[-*] |\d+\. ))", r"\1\n\n", text)

# Protect maths and mermaid from the markdown parser
stash = []


def keep(fragment):
    stash.append(fragment)
    return f"@@STASH{len(stash) - 1}@@"


text = re.sub(r"```mermaid\n(.*?)```",
              lambda m: keep(f'<div class="diagram"><pre class="mermaid">{html.escape(m.group(1))}</pre></div>'),
              text, flags=re.S)
text = re.sub(r"\$\$(.+?)\$\$", lambda m: keep(f'<div class="math">\\[{html.escape(m.group(1))}\\]</div>'), text, flags=re.S)
text = re.sub(r"(?<![\\$])\$(?!\s)([^$\n]+?)(?<!\s)\$", lambda m: keep(f"\\({html.escape(m.group(1))}\\)"), text)

body = markdown.markdown(text, extensions=["tables", "fenced_code", "sane_lists"])
body = re.sub(r"<p>(@@STASH\d+@@)</p>", r"\1", body)
body = re.sub(r"@@STASH(\d+)@@", lambda m: stash[int(m.group(1))], body)
# Images on their own line become captioned figures
body = re.sub(r'<p><img alt="([^"]*)" src="([^"]+)" ?/?></p>',
              r'<figure><img src="\2" alt="\1"><figcaption>\1</figcaption></figure>', body)
# Links to other repo files are meaningless in a PDF: keep the text
body = re.sub(r'<a href="(?!http)[^"]*">(.*?)</a>', r"\1", body)

page = f"""<!doctype html><html><head><meta charset="utf-8">
<title>ThumbLine Hardware and Signal-Processing Design</title>
<link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/KaTeX/0.16.9/katex.min.css">
<script src="https://cdnjs.cloudflare.com/ajax/libs/KaTeX/0.16.9/katex.min.js"></script>
<script src="https://cdnjs.cloudflare.com/ajax/libs/KaTeX/0.16.9/contrib/auto-render.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/mermaid@10.9.1/dist/mermaid.min.js"></script>
<style>
@page {{ size: A4; margin: 16mm 15mm 18mm 15mm; }}
body {{ font: 10pt/1.45 "Segoe UI", Arial, sans-serif; color: #1d2329; }}
h1 {{ font-size: 20pt; margin: 0 0 4mm; color: #123c69; border-bottom: 2px solid #123c69; padding-bottom: 2mm; }}
h2 {{ font-size: 14pt; color: #123c69; margin-top: 7mm; break-after: avoid; }}
h3 {{ font-size: 11.5pt; color: #1f4e79; margin-top: 5mm; break-after: avoid; }}
hr {{ display: none; }}
table {{ border-collapse: collapse; width: 100%; margin: 3mm 0; font-size: 8.8pt; break-inside: avoid; }}
th, td {{ border: 1px solid #c9d1d9; padding: 1.4mm 2mm; text-align: left; vertical-align: top; }}
th {{ background: #e8eef5; }}
tr:nth-child(even) td {{ background: #f7f9fb; }}
code {{ font: 8.8pt Consolas, monospace; background: #f0f3f6; padding: 0 1mm; border-radius: 2px; }}
pre {{ font: 7pt/1.3 Consolas, monospace; background: #f6f8fa; border: 1px solid #d8dee4; padding: 3mm;
       white-space: pre; overflow: hidden; break-inside: avoid; }}
pre code {{ background: none; padding: 0; font: inherit; }}
figure {{ margin: 4mm 0; text-align: center; break-inside: avoid; }}
figure img {{ max-width: 100%; }}
figcaption {{ font-size: 8.5pt; color: #57606a; margin-top: 1mm; font-style: italic; }}
.diagram {{ text-align: center; break-inside: avoid; margin: 4mm 0; }}
.diagram pre.mermaid {{ background: none; border: none; font: inherit; white-space: normal; }}
.diagram svg {{ max-width: 100% !important; max-height: 150mm; }}
.math {{ margin: 2mm 0; break-inside: avoid; }}
p, li {{ orphans: 3; widows: 3; }}
</style></head><body>
{body}
<script>
renderMathInElement(document.body, {{delimiters: [
  {{left: "\\\\[", right: "\\\\]", display: true}},
  {{left: "\\\\(", right: "\\\\)", display: false}}], throwOnError: false}});
mermaid.initialize({{startOnLoad: false, theme: "neutral", flowchart: {{htmlLabels: true}}}});
mermaid.run();
</script></body></html>"""

open(TMP, "w", encoding="utf-8").write(page)

browser = next((b for b in BROWSERS if os.path.exists(b)), None)
if not browser:
    sys.exit("Chrome or Edge not found")
url = "file:///" + TMP.replace("\\", "/")
subprocess.run([browser, "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
                "--virtual-time-budget=20000", "--run-all-compositor-stages-before-draw",
                f"--print-to-pdf={OUT}", url], check=True, timeout=180,
               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
os.remove(TMP)
print("Wrote", OUT, f"({os.path.getsize(OUT) // 1024} KB)")
