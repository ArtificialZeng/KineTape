"""Build the paper from the research notes, source design and paired results."""

import json
import re
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from .motion import assignment

root = Path(__file__).resolve().parent


def tex(s):
    s = s.replace("\n\n$$\n", "\n$$\n").replace("\n$$\n\n", "\n$$\n")
    return subprocess.check_output(
        ["pandoc", "-f", "markdown+tex_math_dollars", "-t", "latex", "--wrap=none"],
        text=True,
        input=s,
    )


pre = r"""\documentclass[11pt,a4paper]{article}
\usepackage[left=22mm,right=22mm,top=22mm,bottom=22mm,headheight=14pt]{geometry}
\usepackage[T1]{fontenc}
\usepackage{amsmath,amssymb,newtxtext,newtxmath,sourcesanspro,microtype,tikz,booktabs,longtable,array,fancyhdr,titlesec}
\definecolor{sea}{HTML}{006D67}\definecolor{ink}{HTML}{122F44}\definecolor{slate}{HTML}{496274}
\definecolor{rust}{HTML}{B84C1E}\definecolor{light}{HTML}{DCE9EC}
\usepackage[colorlinks=true,urlcolor=sea,linkcolor=sea,pdftitle={What can a robot learn in one handoff?}]{hyperref}
\setcounter{secnumdepth}{-1}\setlength{\parindent}{0pt}\setlength{\parskip}{4.4pt}
\pagestyle{fancy}\fancyhf{}
\fancyhead[L]{\sffamily\bfseries\color{sea} KINETAPE\quad / \quad ONE TRANSFER}
\fancyhead[R]{\sffamily\small\color{slate}PHYSICAL AI\quad / \quad RESEARCH NOTE}
\fancyfoot[L]{\sffamily\small\color{slate}Research draft\quad / \quad Model-specific results and simulation}
\fancyfoot[R]{\sffamily\bfseries\color{sea}\thepage}
\renewcommand{\headrulewidth}{.3pt}\renewcommand{\footrulewidth}{.3pt}
\titleformat{\section}{\sffamily\bfseries\Large\color{ink}}{}{}{}
\titleformat{\subsection}{\sffamily\bfseries\large\color{sea}}{}{}{}
\titlespacing*{\section}{0pt}{10pt}{3pt}\titlespacing*{\subsection}{0pt}{7pt}{1pt}
\raggedbottom\begin{document}\color{ink}\setlength{\parskip}{3.2pt}\setlength{\baselineskip}{12.75pt}
\setlength{\abovedisplayskip}{4pt}\setlength{\belowdisplayskip}{4pt}
\setlength{\abovedisplayshortskip}{3pt}\setlength{\belowdisplayshortskip}{3pt}
{\sffamily\bfseries\fontsize{23}{27}\selectfont What can a robot learn in one handoff?\par}
{\sffamily\large\color{sea}Task-dependent identification at matched travel, duration and motion histograms\par}
"""


def maps():
    p = [r"\begin{center}\begin{tikzpicture}[x=.32cm,y=.32cm]"]
    for j, (mode, title) in enumerate(
        [("aligned", "Aligned"), (73000 + 970, "Shuffled"), ("coded", "Separated")]
    ):
        for i, k in enumerate(assignment(9, mode)):
            color = ["sea", "rust", "slate"][k]
            p.append(
                rf"\fill[{color}] ({i % 9 + 15 * j},{-i // 9 if i % 9 == 0 else -(i // 9)}) rectangle +(.87,.87);"
            )
        for k in (1, 3, 5, 7):
            p.append(
                rf"\draw[ink,line width=.8pt] ({15 * j + k - 0.06},1.13)--({15 * j + k - 0.06},-8.2);"
            )
        p.append(rf"\node[font=\small\sffamily] at ({15 * j + 4.4},-9.2) {{{title}}};")
    p.append(r"""\end{tikzpicture}\end{center}
{\sffamily\small\color{slate}Figure 1.\quad Three assignments of the same motion profiles on the first array. Colors identify time profiles, and the vertical lines separate alternating carrier groups. In the aligned schedule the two columns inside a band move together. Such an edge never changes length in ideal tracking.\par}""")
    return "\n".join(p)


def pareto():
    pairs = json.loads((root / "data/goals.json").read_text())
    p = [
        r"""\begin{center}\begin{tikzpicture}[x=.30cm,y=.56cm]
\draw[slate] (-.8,0)--(48,0);
\foreach \y in {2,4,6,8}{\draw[light] (-.8,\y/2)--(48,\y/2);
\node[left,font=\scriptsize\sffamily] at (-1,\y/2) {\y\%};}"""
    ]
    for i, r in enumerate(pairs):
        saving = 100 * (
            1
            - r["goal"]["exchange"]["positive_work_J"]
            / r["full"]["exchange"]["positive_work_J"]
        )
        col = "sea" if i < 24 else "slate"
        p.append(rf"\fill[{col}] ({i},0) rectangle +(.78,{saving / 2:.5f});")
    p.append(r"""\node[below,font=\small\sffamily] at (11.8,-.08) {9 by 9};\node[below,font=\small\sffamily] at (35.8,-.08) {12 by 12};
\end{tikzpicture}\end{center}
{\sffamily\small\color{slate}Figure 2.\quad Reduction in positive work for each target-aware exchange relative to its full-identification pair. Trials appear in seed order. Four assignments coincide.\par}""")
    return "\n".join(p)


source = (root / "STUDY.md").read_text()
pages = re.split(r"(?=^## \d\.)", source, flags=re.MULTILINE)[1:]
body = (
    pre
    + r"""\providecommand{\tightlist}{\setlength{\itemsep}{0pt}\setlength{\parskip}{0pt}}
\providecommand{\real}[1]{#1}
"""
)
for j, page in enumerate(pages, 1):
    if j != 1:
        body += r"\newpage "
    if j == 6:
        before, after = page.split("**How far")
        body += tex(before) + pareto() + tex("**How far" + after)
    else:
        body += tex(page)
    if j == 1:
        body += maps()
body += r"\end{document}"
with TemporaryDirectory() as tmp:
    work = Path(tmp)
    (work / "transfer.tex").write_text(body)
    result = subprocess.run(
        ["pdflatex", "-interaction=nonstopmode", "-halt-on-error", "transfer.tex"],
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
    (root / "one-transfer.pdf").write_bytes((work / "transfer.pdf").read_bytes())
