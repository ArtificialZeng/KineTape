"""Assemble the technical note from PROOF.md and saved outcomes. Needs Pandoc and TeX Live."""

import json
import re
import subprocess
from pathlib import Path
from statistics import median
from tempfile import TemporaryDirectory

root = Path(__file__).resolve().parent
proof = (root / "PROOF.md").read_text()
proof = proof[proof.index("How many") :]
proof = re.sub(r"\[([^\]]+)\]\((?!https:)[^)]+\)", r"\1", proof)
sections = re.split(r"(?=^## \d\.)", proof, flags=re.MULTILINE)


def tex(source):
    source = source.replace("\n\n$$\n", "\n$$\n").replace("\n$$\n\n", "\n$$\n")
    return subprocess.check_output(
        ["pandoc", "-f", "markdown+tex_math_dollars", "-t", "latex", "--wrap=none"],
        input=source,
        text=True,
    )


def rows(name, items):
    records = json.loads((root / "data" / (name + ".json")).read_text())
    lines = []
    for key, label in items:
        a = [r["outcomes"][key] for r in records]
        h = [e["peak_height_error_mm"] for e in a]
        t = [e["peak_tilt_deg"] for e in a]
        n = sum(
            x <= 0.1 and y <= 0.1 and all(e["keyframes"]) for x, y, e in zip(h, t, a)
        )
        lines.append(
            f"{label} & {n}/{len(a)} & {median(h):.5f} & {max(h):.5f} & {median(t):.5f} & {max(t):.5f} "
            + r"\\"
        )
    return "\n".join(lines)


pre = r"""\documentclass[10pt,a4paper]{article}
\usepackage[left=22mm,right=22mm,top=22mm,bottom=22mm,headheight=14pt]{geometry}
\usepackage[T1]{fontenc}
\usepackage{amsmath,amssymb,newtxtext,newtxmath,sourcesanspro,microtype,tikz,booktabs,fancyhdr,titlesec}
\definecolor{sea}{HTML}{006D67}\definecolor{ink}{HTML}{122F44}\definecolor{slate}{HTML}{496274}
\definecolor{rust}{HTML}{B84C1E}\definecolor{light}{HTML}{DCE9EC}
\usepackage[colorlinks=true,urlcolor=sea,linkcolor=sea,pdftitle={One more pose for stable embodied control}]{hyperref}
\setcounter{secnumdepth}{-1}\setlength{\parindent}{0pt}\setlength{\parskip}{4.4pt}
\pagestyle{fancy}\fancyhf{}
\fancyhead[L]{\sffamily\bfseries\color{sea} KINETAPE\quad / \quad RELAY}
\fancyhead[R]{\sffamily\small\color{slate}PHYSICAL AI\quad / \quad RESEARCH NOTE}
\fancyfoot[L]{\sffamily\small\color{slate}Research draft\quad / \quad Model-specific results and simulation}
\fancyfoot[R]{\sffamily\bfseries\color{sea}\thepage}
\renewcommand{\headrulewidth}{.3pt}\renewcommand{\footrulewidth}{.3pt}
\titleformat{\section}{\sffamily\bfseries\Large\color{ink}}{}{}{}
\titleformat{\subsection}{\sffamily\bfseries\large\color{sea}}{}{}{}
\titlespacing*{\section}{0pt}{10pt}{3pt}\titlespacing*{\subsection}{0pt}{7pt}{1pt}
\raggedbottom\begin{document}\color{ink}\begingroup\setlength{\parskip}{2.8pt}\setlength{\baselineskip}{11.4pt}
\setlength{\abovedisplayskip}{4pt}\setlength{\belowdisplayskip}{4pt}
\setlength{\abovedisplayshortskip}{3pt}\setlength{\belowdisplayshortskip}{3pt}
{\sffamily\bfseries\fontsize{23}{27}\selectfont One more pose for stable embodied control\par}
{\sffamily\large\color{sea}Sharp calibration thresholds and damage diagnosis on grounded actuator grids\par}
"""
marker = r"""
\begin{center}
\begin{tikzpicture}[x=.34cm,y=.34cm]
\foreach \a in {0,1,2,3}{
 \foreach \i in {0,...,6}{\foreach \j in {0,...,6}{
  \pgfmathtruncatemacro{\bit}{ifthenelse(\a==0,1,ifthenelse(\a==1,1-mod(\i,2),ifthenelse(\a==2,1-mod(\j,2),ifthenelse(mod(\i+2*\j,5)==0,1,2))))}
  \ifnum\bit=0\def\col{rust}\else\ifnum\bit=1\def\col{sea}\else\def\col{light}\fi\fi
  \fill[\col,rounded corners=.6pt] (10*\a+\i,-\j) rectangle +(0.82,0.82);
 }}
}
\foreach \a/\lab in {0/Uniform,1/Column stripe,2/Row stripe,3/Markers}
\node[font=\sffamily\small] at (10*\a+3.4,-7) {\lab};
\end{tikzpicture}
\end{center}
{\small\sffamily\color{slate}Figure 1.\quad General construction for $d=2$ on a $7\times7$ crop. \textcolor{sea}{Teal} is $+1$, \textcolor{rust}{orange} is $-1$ and pale cells are stationary. The fourth pose limits error propagation. The dynamic study uses the fully signed variant on page 2.\par}
"""
stages = r"""
\begin{center}
\begin{tikzpicture}[x=1cm,y=1cm]
\foreach \a/\lab in {0/Initial,1/Close,2/Transfer,3/Withdraw}{
 \begin{scope}[shift={(\a*3.98,0)}]
 \fill[light] (-.3,1.65) rectangle (2.7,1.97);
 \draw[ink,line width=.7pt] (-.3,1.65)--(2.7,1.65);
 \foreach \x in {0,.8,1.6,2.4}{
  \pgfmathtruncatemacro{\old}{ifthenelse(\x==0 || \x>2,1,0)}
  \pgfmathtruncatemacro{\load}{ifthenelse(\a<2,\old,1-\old)}
  \pgfmathsetmacro{\level}{ifthenelse((\a==0 && \old==0)||(\a==3 && \old==1),.92,1.56)}
  \ifnum\load=1\def\col{sea}\else\def\col{slate!55}\fi
  \draw[line width=3pt,\col] (\x,0)--(\x,\level);
  \fill[\col] (\x,\level) circle (.09);
  \ifnum\load=1\draw[->,sea,line width=1.2pt] (\x,1.78)--(\x,2.43);\fi
 }
 \node[font=\small\sffamily] at (1.2,-.35){\lab};
 \end{scope}
}
\end{tikzpicture}
\end{center}
{\small\sffamily\color{slate}Figure 2.\quad A section through a symmetric example. Arrows show positive pressure. Both groups touch during transfer. Only the incoming group carries the payload before the old group retracts.\par}
"""
exper = (
    r"""
\newpage
\section{5. Dynamic experiment in MuJoCo}
Each trial lifts a free rigid payload by 18 mm and hands it between four disjoint groups of four tips. Across layouts, each group has a positive load distribution balancing the known mass and center of mass. Vertical sliders have mass 34 g and damping 8 N\,s/m. Fixed tendons couple nearest neighbors. We draw grounds uniformly from 125--275 N/m, links from 60--245 N/m with 13\% missing independently, and payload masses from 0.70--1.15 kg.

Unloaded inverse dynamics returns static holding forces at imposed 10 mm signed displacements. We inject independent uniform errors of at most 10 mN per reading. The protocol assumes position control and calibrated force sensing during this step. Probe transients and removal of the payload are outside the experiment.

The feedforward controller integrates a passive copy using the identified matrix, with quintic targets on driven tips, viscous and inertial compensation, and a load correction for vertical acceleration. It receives no trajectory feedback. Native contact simulation runs at 1 ms for 2.75 s, with a 250 ms lift, three 750 ms exchanges and a 250 ms hold. Each exchange comprises three equal phases. All four prescribed contact sets must match at 0.25, 1.00, 1.75 and 2.50 s. After the lift both absolute height error and tilt must stay within 0.1 mm and 0.1 degree.

\subsection{Held-out layouts and changed mechanics}
The first batch has 32 grids of side 8 and 16 of side 12. The second batch uses 16 and 8 fresh layouts, respectively. After initial calibration each ground is multiplied by a factor drawn independently from 0.82--1.18. A random greedy matching weakens 16 or 36 existing links by 40--100\%. Both policies then face exactly the same altered plant.

\begin{center}\sffamily\small
\renewcommand{\arraystretch}{1.16}
\begin{tabular*}{\linewidth}{@{\extracolsep{\fill}}lrrrrr@{}}
\toprule
& & \multicolumn{2}{c}{Peak height error (mm)} & \multicolumn{2}{c}{Peak tilt (degrees)}\\
\cmidrule(lr){3-4}\cmidrule(lr){5-6}
Control condition & Pass & Median & Maximum & Median & Maximum\\
\midrule
"""
    + rows(
        "runs",
        [
            ("nominal", "Mean parameters"),
            ("three", "Three poses"),
            ("four", r"\textbf{Four poses}"),
            ("five", "Five poses"),
            ("oracle", "Exact matrix"),
            ("blend", "Direct force blend"),
            ("staged", "Staged static forces"),
            ("drift", "Grounds +10\\% after probing"),
        ],
    )
    + r"""
\midrule
"""
    + rows(
        "damage",
        [
            ("stale", "Damaged, old matrix"),
            ("two", r"\textbf{Damaged, two new stripes}"),
        ],
    )
    + r"""
\bottomrule
\end{tabular*}
\end{center}
{\small\sffamily\color{slate}Table 1.\quad Per-run peaks summarized across platforms. Direct blend and staged static forces use the four-pose calibration without dynamic compensation. The first three calibrated designs have equal peak displacement per tip but different numbers of poses.}\par
\subsection{Interpretation}
All three calibrated designs passed the finite intact batch. Five gave the lowest median peak errors among those three. Four is distinguished by a worst-case guarantee as size grows. The force-blend and static controls show that accurate endpoint estimates alone were inadequate for this schedule.

The stripe method identified all 544 changed links with no extra edges on the matching batch. Both old and updated models use the same motion compiler. The ratio of the two median peak height errors was about 158. This comparison measures a specified mechanical shift with unloaded remeasurement. The phase certificate on page 4 is a separate mathematical experiment.
"""
)


def plot():
    from math import log10

    points = []
    for i, row in enumerate(json.loads((root / "data" / "damage.json").read_text())):
        y = 0.39 + 0.151 * i
        a, b = [
            4.6 * (2 + log10(row["outcomes"][k]["peak_height_error_mm"]))
            for k in ("two", "stale")
        ]
        points.append(
            rf"\draw[slate!24] ({a:.4f},{y:.4f})--({b:.4f},{y:.4f}); \fill[sea] ({a:.4f},{y:.4f}) circle (.055); \fill[rust] ({b:.4f},{y:.4f}) circle (.055);"
        )
    return (
        r"""
\subsection{Paired evidence on changed platforms}
\begin{center}
\begin{tikzpicture}[font=\sffamily\small]
\foreach \x/\t in {0/0.01,4.6/0.1,9.2/1,13.8/10}{
\draw[light] (\x,.1)--(\x,4.15);
\node[below,slate] at (\x,.1){\t};}
\draw[sea!75,dashed] (4.6,.1)--(4.6,4.15);
\node[above,sea] at (1.2,4.17) {Two stripes};
\node[above,slate] at (4.6,4.17) {Height threshold};
\node[above,rust] at (11.2,4.17) {Old matrix};
"""
        + "\n".join(points)
        + r"""
\node[below,slate] at (6.9,-.3) {Peak height error after lift, mm (log scale)};
\end{tikzpicture}
\end{center}
{\small\sffamily\color{slate}Figure 3.\quad Each segment joins the two outcomes on one changed platform. Seeds 42000--42023 run from bottom to top. The paired comparison keeps the payload, damaged mechanics and target sequence fixed.}\par
"""
    )


end = r"""
\subsection{What remains open}
The theory does not bound a continuum, a plate with unmodeled internal states, a frictional contact transition, or the calibration cost with serial sensing. It assumes exact command positions and known geometry. Hidden unilateral links can stay dormant throughout calibration and then change the required intervention. The static stability proof does not certify the nonlinear MuJoCo trajectories.

A discriminating physical experiment would independently measure force bias, imposed position errors and connector drift. The next comparison would include a feedback controller and an online identification baseline with matched force, time and sensing budgets. An independent review should also check the adjoint argument, the relation to sparse Hessian compression and the limits of two-pose diagnosis.

\subsection{Evidence and reproducibility}
The accompanying source tree contains \texttt{relay/PROOF.md}, the calibration and motion algorithms, and per-layout records in \texttt{relay/data/}. The first simulation protocol was committed as \texttt{3a3e521} and the separate damage protocol as \texttt{6fddc30}. These are local development checkpoints. The computational study has no external preregistration or independent certification.
\end{document}
"""
first, second = sections[2].split("### Why")
body = (
    pre
    + tex("".join(sections[:2]) + first)
    + marker
    + r"\newpage\endgroup "
    + tex("### Why" + second)
)
body += (
    r"\newpage " + tex(sections[3]) + stages + r"\newpage " + tex(sections[4]) + exper
)
body += (
    r"\newpage " + tex(sections[5].replace("5. Position", "6. Position")) + plot() + end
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
    (root / "relay.pdf").write_bytes((work / "relay.pdf").read_bytes())
