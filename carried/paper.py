"""Build the paper from the research notes, source design and paired results."""

import json
import re
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from .minimal import masks

root = Path(__file__).resolve().parent


def tex(s):
    s = s.replace("\n\n$$\n", "\n$$\n").replace("\n$$\n\n", "\n$$\n")
    return subprocess.check_output(
        ["pandoc", "-f", "markdown+tex_math_dollars", "-t", "latex", "--wrap=none"],
        text=True,
        input=s,
    )


pre = r"""\documentclass[10pt,a4paper]{article}
\usepackage[left=22mm,right=22mm,top=22mm,bottom=22mm,headheight=14pt]{geometry}
\usepackage[T1]{fontenc}
\usepackage{amsmath,amssymb,newtxtext,newtxmath,sourcesanspro,microtype,tikz,booktabs,longtable,array,fancyhdr,titlesec}
\definecolor{sea}{HTML}{006D67}\definecolor{ink}{HTML}{122F44}\definecolor{slate}{HTML}{496274}
\definecolor{rust}{HTML}{B84C1E}\definecolor{light}{HTML}{DCE9EC}
\usepackage[colorlinks=true,urlcolor=sea,linkcolor=sea,pdftitle={Learning a surface while it carries a load}]{hyperref}
\setcounter{secnumdepth}{-1}\setlength{\parindent}{0pt}\setlength{\parskip}{4.4pt}
\pagestyle{fancy}\fancyhf{}
\fancyhead[L]{\sffamily\bfseries\color{sea} KINETAPE\quad / \quad LOADED IDENTIFICATION}
\fancyhead[R]{\sffamily\small\color{slate}PHYSICAL AI\quad / \quad RESEARCH NOTE}
\fancyfoot[L]{\sffamily\small\color{slate}Research draft\quad / \quad Model-specific results and simulation}
\fancyfoot[R]{\sffamily\bfseries\color{sea}\thepage}
\renewcommand{\headrulewidth}{.3pt}\renewcommand{\footrulewidth}{.3pt}
\titleformat{\section}{\sffamily\bfseries\Large\color{ink}}{}{}{}
\titleformat{\subsection}{\sffamily\bfseries\large\color{sea}}{}{}{}
\titlespacing*{\section}{0pt}{10pt}{3pt}\titlespacing*{\subsection}{0pt}{7pt}{1pt}
\raggedbottom\begin{document}\color{ink}\setlength{\parskip}{2.8pt}\setlength{\baselineskip}{11.4pt}
\setlength{\abovedisplayskip}{4pt}\setlength{\belowdisplayskip}{4pt}
\setlength{\abovedisplayshortskip}{3pt}\setlength{\belowdisplayshortskip}{3pt}
{\sffamily\bfseries\fontsize{23}{27}\selectfont Learning a surface while it carries a load\par}
{\sffamily\large\color{sea}Four configurations, three heights and a sharp sensing budget under contact erasures\par}
"""


def codes():
    s = [r"\begin{center}\begin{tikzpicture}[x=.325cm,y=.325cm]"]
    for i, row in enumerate(masks(8)):
        for t, h in enumerate(row):
            color = {0: "light", 0.5: "rust", 1: "sea"}[h]
            s.append(
                rf"\fill[{color},rounded corners=.6pt] ({i % 8 + 11 * t},{-(i // 8)}) rectangle +(.88,.88);"
            )
    for t in range(4):
        s.append(
            rf"\node[font=\sffamily\small] at ({11 * t + 3.9},-8) {{Pose {t + 1}}};"
        )
    s.append(r"""\end{tikzpicture}\end{center}
{\sffamily\small\color{slate}Figure 1.\quad Ternary construction on an eight-by-eight crop. Each site serves once in \textcolor{sea}{teal}, takes one \textcolor{rust}{half-height} reading, and uses two zero slots for incident edge equations. Teal measurements are erased.\par}""")
    return "\n".join(s)


def paired():
    s = [r"\begin{center}\begin{tikzpicture}[x=.34cm,y=.36cm]"]
    for g, name in enumerate(["guard", "corners"]):
        pairs = json.loads((root / "data" / (name + ".json")).read_text())
        for i, pair in enumerate(pairs):
            for j, row in enumerate(pair):
                c = "sea" if row["success"] else "rust"
                x = i + int(i >= 32)
                y = -1.4 * j - 3.6 * g
                s.append(rf"\fill[{c}] ({x},{y}) rectangle +(.85,1);")
    for k, title in enumerate(["A / First", "A / Level", "B / First", "B / Corners"]):
        s.append(
            rf"\node[left,font=\sffamily\small] at (0,{0.45 - 1.4 * (k % 2) - 3.6 * (k // 2)}) {{{title}}};"
        )
    s.append(r"""\end{tikzpicture}\end{center}
{\sffamily\small\color{slate}Figure 2.\quad Each column within a cohort is one paired comparison. \textcolor{sea}{Teal} passes the whole task. \textcolor{rust}{Orange} fails. The rightmost eight pairs use correlated ground changes.\par}""")
    return "\n".join(s)


theory = (root / "THEORY.md").read_text()
results = (root / "RESULTS.md").read_text()
pre += r"""\providecommand{\tightlist}{\setlength{\itemsep}{0pt}\setlength{\parskip}{0pt}}
\providecommand{\real}[1]{#1}
"""
intro = theory[theory.index("Can each") :]
a, b, c, d, e = re.split(r"(?=^## \d\.)", intro, flags=re.MULTILINE)
f, g = results.split("## 6.")
g = "## 6." + g
before, after = b.split("Order corners")
body = (
    pre
    + tex(a + before)
    + codes()
    + r"\newpage "
    + tex("### Decoding and boundary budget\n\nOrder corners" + after)
)
body += r"\newpage " + tex(c) + r"\newpage " + tex(d + e)
body += (
    r"\newpage "
    + tex(f)
    + r"\newpage "
    + tex(g.split("### Position")[0])
    + paired()
    + tex("### Position" + g.split("### Position")[1])
    + r"\end{document}"
)
with TemporaryDirectory() as tmp:
    work = Path(tmp)
    (work / "relay.tex").write_text(body)
    result = subprocess.run(
        ["pdflatex", "-interaction=nonstopmode", "-halt-on-error", "relay.tex"],
        check=False,
        cwd=tmp,
        capture_output=True,
        text=True,
    )
    if result.returncode:
        raise RuntimeError(result.stdout[-1400:])
    for line in result.stdout.splitlines():
        if "Overfull" in line or "Output written" in line:
            print(line)
    (root / "loaded.pdf").write_bytes((work / "relay.pdf").read_bytes())
