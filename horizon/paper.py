"""Render the research note from stored evidence. Requires ReportLab and DejaVu."""

import json
import os
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from reportlab.platypus import Paragraph

ROOT = Path(__file__).parent
fonts = Path(os.environ.get("DEJAVU_DIR", "/usr/share/fonts/truetype/dejavu"))
for name, file in [
    ("Body", "Serif"),
    ("Sans", "Sans"),
    ("Bold", "Sans-Bold"),
    ("BStrong", "Serif-Bold"),
]:
    pdfmetrics.registerFont(TTFont(name, str(fonts / f"DejaVu{file}.ttf")))
pdfmetrics.registerFontFamily("Body", normal="Body", bold="BStrong")
c = canvas.Canvas(str(ROOT / "local-risk.pdf"), pagesize=(600, 816), invariant=True)
c.setTitle("When local predictions agree and fleet risks diverge")
c.setAuthor("KineTape research draft")
ink = "#112C40"
green = "#027864"
red = "#B74724"
grey = "#516679"
pale = "#EAF4F3"
W = 500


def rect(x, y, w, h, color):
    c.setFillColor(HexColor(color))
    c.rect(x, y, w, h, fill=1, stroke=0)


def line(x, y, s, font="Sans", size=10, color=ink):
    c.setFillColor(HexColor(color))
    c.setFont(font, size)
    c.drawString(x, y, s)


def page(n, tag, title=None):
    global y
    line(50, 776, "KineTape", "Bold", 12)
    line(126, 777, "/    CONDITIONAL WORLD MODELS", "Sans", 8, grey)
    line(410, 777, tag, "Bold", 8, green)
    rect(50, 762, W, 1, green)
    rect(50, 42, W, 0.5, "#B1C7C8")
    line(
        50,
        26,
        "RESEARCH DRAFT     /     FINITE MODELS     /     NO HARDWARE CLAIM",
        size=7.5,
        color=grey,
    )
    line(508, 25, f"{n:02d} / 06", "Bold", 9, ink)
    y = 743
    if title:
        y -= 22
        line(50, y, title, "Bold", 19)
        y -= 16


def paragraph(s, sz=10.45, style="Body", col=ink, gap=9):
    global y
    p = Paragraph(
        s,
        ParagraphStyle(
            "p",
            fontName=style,
            fontSize=sz,
            leading=1.415 * sz,
            textColor=HexColor(col),
        ),
    )
    _, height = p.wrap(W, 740)
    y -= height
    p.drawOn(c, 50, y)
    y -= gap


def head(s):
    global y
    y -= 17
    line(50, y, s, "Bold", 12.5, green)
    y -= 8


def eq(s):
    global y
    y -= 32
    rect(50, y, W, 30, pale)
    line(61, y + 10, s, "Sans", 11, ink)
    y -= 10


def table(rows, dx):
    global y
    for j, row in enumerate(rows):
        y -= 22
        rect(50, y, W, 22, ink if not j else ("#EEF4F6" if j % 2 else "#F9FBFB"))
        for x, s in zip(dx, row):
            line(
                58 + x,
                y + 7,
                s,
                "Bold" if not j else "Sans",
                9,
                "#FFFFFF" if not j else ink,
            )
    y -= 12


def end():
    print(c.getPageNumber(), "clearance", int(y - 42))
    if y < 43:
        print("overflow")
    c.showPage()


page(1, "01    /    THE QUESTION")
line(50, 706, "When local predictions agree", "Bold", 26)
line(50, 674, "and fleet risks diverge", "Bold", 26)
y = 654
paragraph(
    "Sharp identification bounds and minimax control for a first-contact model",
    12,
    "Sans",
    green,
    18,
)
paragraph(
    "A predictor gives the exact joint law of the emergency responses of every eight consecutive vehicles. Can it estimate the chance of any contact along one line of 64? We exhibit two laws with identical answers at all 57 positions. In one, a single trajectory out of nine hits. In the other, every trajectory hits. This gap is the largest possible for this interface.",
    11.1,
)
head("A physical witness with the same local distributions")
rows = json.loads((ROOT / "data/witness.json").read_text())
for idx, law in enumerate(["low", "high"]):
    x = 50 + idx * 258
    line(
        x,
        y - 11,
        ["A    /    1 of 9 hit", "B    /    9 of 9 hit"][idx],
        "Bold",
        10,
        red if idx else green,
    )
    for j, r in enumerate(rows[law]):
        for i, a in enumerate(r["plan"]):
            rect(
                x + i * 3.45,
                y - 28 - j * 10,
                3.12,
                8,
                "#D2E0E6" if not a else "#146987",
            )
        rect(x + 226, y - 28 - j * 10, 11, 8, red if r["native"] >= 0 else "#58B49C")
    for i in (0, 16, 32, 48, 63):
        line(x + 3.45 * i - 1, y - 120, str(i), "Sans", 7, grey)
y -= 129
paragraph(
    "One equally likely response vector per row. Dark cells indicate a delayed stop. The last tile marks contact (orange) or no contact (green). The order of rows has no statistical meaning. Columns are car IDs.",
    9,
    "Sans",
    grey,
)
head("Three distinct questions")
paragraph(
    "<b>Prediction.</b> A directed graph gives an exact worst-case gap. Two maximum flows recover the entire risk interval for the particular local data presented to the predictor."
)
paragraph(
    "<b>Control.</b> When overrides are scarce, the missing dependence can force a policy to lose up to 80 percentage points of safety probability in a specified 32-site game. Randomizing reduces the sharp loss to 70 points."
)
paragraph(
    "<b>Representation.</b> A deterministic response plan needs at most 18 predictive states at any cut of this table. Under an unrestricted latent law, a family of interventions on the same physical line requires exponentially many additional scalar probability readings for exact identification."
)
paragraph(
    "These results concern local marginals of uncensored potential responses. Exact joint samples retaining a common scenario ID provide more information. The model stops at first contact.",
    9.5,
    "Sans",
    grey,
)
end()

page(2, "02    /    IDENTIFICATION", "How much uncertainty can a window hide?")
paragraph(
    "Let a path in a finite directed acyclic multigraph run from s to t. A marked arc makes a path unsafe. We observe the probability of using each arc, without the coupling that assembles arcs into complete paths. The risk is the probability of at least one marked arc."
)
head("Theorem 1   /   Exact worst-case diameter")
paragraph(
    "Call a vertex live if it lies on a safe s–t path. Charge one for an arc leaving a live vertex if it is marked or its head is not live. Let M be the maximum total charge of a path. If all paths are safe or all are unsafe the risk is fixed. Otherwise the greatest risk difference between two path laws with the same arc marginals is"
)
eq(
    "Δ = 1 − 1/M.     Live vertices and M take two reachability passes and a longest path."
)
paragraph(
    "<b>Upper bound.</b> A safe path has zero charge. Starting at s, an uncharged walk stays live and takes no marked arc. Thus an unsafe path has between one and M charges. For any two matching laws the expected charge is the same. Writing their risks as p ≤ q gives q ≤ E[charge] ≤ Mp. Hence q − p ≤ 1 − 1/M."
)
paragraph(
    "<b>Attainment.</b> Take a path of charge M. At the tail of each charged arc after the first, select a safe s–t path through that live vertex. These M paths with equal weights have risk 1/M. Process the selected vertices in order. Exchange the suffix of the current charged path with that of its corresponding safe path at the shared vertex. The detached prefix plus safe suffix contains the preceding charge. Carry forward the safe prefix plus remaining charged suffix. All M resulting paths are unsafe. Each swap preserves every arc count, including for parallel arcs. This proves equality."
)
head("From arcs to observable windows")
paragraph(
    "For n ordered vehicles a symbol is one local stop profile. Retain the last k−1 symbols at each cut, or the whole prefix when shorter. An arc appends one symbol. Arc probabilities are exactly the positioned k-window laws and their prefix marginals. Mark the arc when the newest adjacent pair would hit. The graph theorem applies for k ≥ 2."
)
paragraph(
    "If every equal-profile neighbor pair is safe, a full overlap is live exactly when it has no internal hit. Extend a clean overlap by repeating its endpoints. A charged edge is therefore a hit with no hit in the previous k−2 edges. Counting these starts needs only a capped clean-run counter and the previous symbol. This avoids constructing exponentially many overlap states."
)
eq("M ≤ ⌈(n − 1)/(k − 1)⌉.     Here n = 64, k = 8 and M = 9, so Δ = 8/9.")
paragraph(
    "The physical witness attains both endpoints. A single estimate from these local data has worst absolute error at least 4/9. This is a population statement, independent of sample size.",
    9.4,
    "Sans",
    grey,
)
end()

page(3, "03    /    INFERENCE", "Exact bounds and a control algorithm")
paragraph(
    "Fix consistent local probabilities, or integer counts with common total T. Use them as arc capacities f. Overlap consistency is precisely flow conservation. In a DAG, every decomposition into weighted s–t paths defines a compatible joint law, and every compatible law defines such a decomposition."
)
head("Theorem 2   /   Two maximum flows")
paragraph(
    "Let G be the maximum s–t flow using unmarked arcs alone. Let B be the maximum flow from s to a new hit sink after redirecting each marked arc into that sink. Use the original capacities in both networks."
)
eq("Achievable hit probabilities = [ 1 − G/T,  B/T ].")
paragraph(
    "<b>Proof.</b> Safe paths induce an unmarked flow. Subtract a maximum such flow from f and decompose the residual. It cannot contain another positive safe path. This realizes the left endpoint. For the right endpoint truncate each unsafe path at its first mark to get a feasible flow into the hit sink. Conversely decompose a maximum sink flow into prefixes and restore each final marked arc to its original head. Subtract these prefixes from f. The remaining flow starts at s and at the heads of those restored arcs, with exactly the supplies needed to complete the prefixes. Complete them in topological order. No additional path from s can hit, by maximality. Convex mixtures fill the interval."
)
head("Choosing interventions without reconstructing the joint law")
paragraph(
    "Force up to b cars to apply zero wheel targets immediately. Keep the original arc labels and capacities. Only the predicate on the last two symbols changes. For a fixed policy, the worst risk is the smallest failure cut divided by T. Minimize over the override decisions and the cut jointly. At each layer retain the previous override bit, the set of contexts on the source side and budget spent."
)
paragraph(
    "Charge an arc its capacity when its tail is on the source side and either its head is outside or the modified pair hits. Begin with s inside. The hit sink stays outside. At the last layer all clean heads may stay inside. This is exact for deterministic interventions fixed before the draw. Enumeration scales exponentially in the supported layer width w, with up to 4 to the power w mask transitions. The example has w = 6."
)
table(
    [
        ("Overrides", "Selected IDs", "Sharp risk interval", "World A", "World B"),
        ("0", "—", "[1/9, 1]", "1/9", "9/9"),
        ("1", "01", "[8/9, 8/9]", "8/9", "8/9"),
        ("2", "08, 15", "[5/9, 7/9]", "5/9", "7/9"),
    ],
    [0, 87, 200, 345, 426],
)
paragraph(
    "ID 01 improves the worst case and makes A much worse. In seven previously safe rows of A, cars 01 and 02 now make contact. The two-override row uses the pair table. The other two rows also have full-world replay.",
    9.3,
    "Sans",
    grey,
)
end()

page(4, "04    /    MINIMAX REGRET", "What does the missing dependence cost?")
paragraph(
    "Take m eligible followers spaced at least k positions apart. Each has response 0 or 24. All other cars have response 0. The table shows a contact exactly when at least one eligible follower remains late. An override cancels that follower’s delay. Before seeing the draw, choose at most b overrides. Even after any fixed overrides, each k-window reveals at most one unforced bit."
)
head("Theorem 3   /   Sharp regret under equal activation probabilities")
paragraph(
    "Suppose each site has activation probability p = 1/(b+1), all couplings are possible, b ≥ 1 and m ≥ b(b+2). Regret is hit probability minus that of the best b-site decision that knows the law but still acts before the draw. The minimax values over compatible laws are"
)
eq("Deterministic     b/(b+1)                 Randomized     [b/(b+1)] · [1 − b/m]")
paragraph(
    "<b>Lower bounds.</b> Hide a b-subset A. Put mass p on each of the b singleton activations in A and mass p on the simultaneous activation of its complement. All laws give identical positioned windows, even under fixed sitewise response maps. The complement has more than b elements, so its draw cannot be rescued. The oracle chooses A and achieves risk p. A deterministic policy may be disjoint from A. For any randomized policy, averaging A uniformly gives expected overlap with its choices at most b²/m. Some A therefore forces at least the indicated regret."
)
paragraph(
    "<b>Upper bounds.</b> The oracle leaves at least one site uncovered, so its risk q is at least p. This proves the deterministic upper bound. For randomization, choose a uniform b-subset. With j active sites the rescue probability is f(j) = C(b,j)/C(m,j), zero when j exceeds b. Set R = bp(1−b/m). Then"
)
eq("1 − f(j) ≤ R(1 + j/b).")
paragraph(
    "This holds at zero, with equality at one, and the right side is at least one for j ≥ 2 by the size assumption. On the event that the oracle succeeds, the expected number of active sites multiplied by that event’s indicator is at most bp, since all such sites lie in its b choices. On oracle failures our excess loss is nonpositive. Hence regret is at most R(1−q+p) ≤ R. This proves sharpness."
)
table(
    [
        ("Window", "Sites", "Budget", "Oracle risk*", "Fixed regret", "Random regret"),
        ("8 cars", "8", "2", "1/3", "2/3", "1/2"),
        ("2 cars", "32", "4", "1/5", "4/5", "7/10"),
    ],
    [0, 80, 140, 213, 310, 405],
)
paragraph(
    "*Oracle risk on the lower-bound family. In the second row even randomized control can be forced to 90% risk against an oracle at 20%. These are separate constructed laws from the 18 trajectories on page 1. They are implications of local contact entries, not empirical accident rates.",
    9.25,
    "Sans",
    grey,
)
end()

page(5, "05    /    REPRESENTATION", "Small dynamics, large intervention laws")
paragraph(
    "The previous results separate two kinds of knowledge. One concerns what happens for a fixed action word. The other concerns which words occur together under a latent stochastic mechanism. The difference can be exponential."
)
head("A finite predictor for a specified action sequence")
paragraph(
    "For a known cut, two prefixes are equivalent exactly when every suffix gives the same final contact flag. A sufficient raw state is the last delay or an absorbing failure symbol. Starting at the terminal decision, merge identical successor rows backwards, then remove unreachable states. Distinct rows admit a distinguishing continuation by induction. Thus the resulting widths are individually minimal for deterministic exact prediction with the cut known."
)
paragraph(
    "The contact table needs at most <b>18 states</b> at any cut. The algorithm stores transitions, and the compact state does not encode the complete stochastic law or the time of impact."
)
head("Theorem 4   /   Identifying every override probability")
paragraph(
    "Place a binary gate at each odd car ID from 1 to 63 and let all even cars brake immediately. Let X be the random set of late gates with an arbitrary distribution. To leave a subset S unforced, override every gate outside S. Success requires X and S to be disjoint. Equivalently, for any override set A we can ask"
)
eq("F(A) = P(X ⊆ A) = sum of P(X = B) over B ⊆ A.")
paragraph(
    "These functions are a basis on subsets. Ordering by cardinality makes the transform triangular with unit diagonal. The exact answers recover every atom recursively. For the 32 gates a width-eight window sees at most four consecutive gates, and every consecutive block of four is seen. Window laws span exactly those basis functions testing absence on a subset of some four-gate block. Inclusion and exclusion convert absence tests to every local bit pattern."
)
paragraph(
    "Count subsets by rightmost site. Including the constant, the first four sites give 16 functions. Every further site contributes eight more. The 57 local laws therefore have rank 240. In the worst case the number of additional exact scalar success queries needed to identify the whole family is"
)
eq("2³² − 240 = 4,294,967,056.")
paragraph(
    "<b>Necessity.</b> Follow any deterministic adaptive query strategy on an interior law. With fewer additional answers, a nonzero null direction preserves all measured rows and normalization. Small positive and negative perturbations stay feasible, follow the same query path and disagree on some answer. <b>Sufficiency.</b> Ask exactly the missing basis functions."
)
paragraph(
    "This lower bound concerns unrestricted dependence and exact scalar linear measurements. It does not apply to approximate modeling, structured generators, joint samples, bounded intervention families or a single robust decision. No billions of queries were executed.",
    9.4,
    "Sans",
    grey,
)
end()

page(6, "06    /    METHODS", "Physical model and scope")
paragraph(
    "<b>Initial condition.</b> One lane of 64 identical MuJoCo 4.2.0 carts, IDs 00–63, lead first. The pitch at edge i is 0.60 + ((37i+11) mod 21)/100 metres. A single cart drives at a requested 0.85 m/s for 2 s. Copy its pose, velocity and warm start with translated positions. Once the emergency starts each cart holds the prior wheel targets for d × 40 ms, d in 0…24, then sets them to zero. Observe 720 integration steps of 2 ms, including both endpoints."
)
paragraph(
    "<b>First contact.</b> Given the delays, motion is independent up to the first inter-cart contact. Store 25 free trajectories. For each of 21 pitches and ordered response pair, apply MuJoCo contact detection on the translated poses, skipping samples whose x separation exceeds the sum of the two bounding radii. Use the earliest nonnegative pair time. Of 39,375 positioned entries, 5,481 have a contact within the horizon."
)
paragraph(
    "<b>Why neighbors suffice.</b> Across the finite library the smallest pre-contact adjacent gap exceeds 0.3000 m. One step closes at most 0.001677 m. Thus at a candidate first contact any non-neighbor gap exceeds 0.5966 m, larger than the 0.3772 m upper bound on the sum of body radii. This is a sampled geometric check on stored doubles. It supplies no interval proof of the solver or continuous-time guarantee."
)
paragraph(
    "<b>Coupled replay.</b> For the 18 equal-weight atoms on page 1 and their 18 single-override responses, one common-floor simulation per input gives exactly the predicted first sample or no hit. After a collision there is no independence assumption. We compare laws of potential free responses, not the distribution of windows in a globally truncated recording."
)
head("Boundaries and relation to existing work")
paragraph(
    "Joint motion forecasting addresses multi-agent consistency [1]. Tree-marginal optimization [2] and robust influence decisions [3] study related dependence uncertainty. Learned action-conditioned video prediction [4] is a motivation. We assume no learned encoder and make no comparison to its accuracy. Matching local laws does not imply that a model with a shared global latent must fail. No priority or hardware validation is claimed.",
    10.1,
)
refs = [
    (
        "1",
        "Luo et al.  Joint Future Prediction with Interactive Multi-Agent Modeling.  CoRL, 2023.",
        "https://proceedings.mlr.press/v205/luo23a.html",
    ),
    (
        "2",
        "Padmanabhan and Natarajan.  Tree Bounds for Sums of Bernoulli Random Variables.",
        "https://arxiv.org/abs/1910.06321",
    ),
    (
        "3",
        "Correlation Robust Influence Maximization.  NeurIPS, 2020.",
        "https://proceedings.neurips.cc/paper_files/paper/2020/file/4ee78d4122ef8503fe01cdad3e9ea4ee-Paper.pdf",
    ),
    (
        "4",
        "Assran et al.  V-JEPA 2.  arXiv:2506.09985, 2025.",
        "https://arxiv.org/abs/2506.09985",
    ),
]
for num, title, url in refs:
    y -= 14
    line(50, y, "[" + num + "]  " + title, "Sans", 8.7, green)
    c.linkURL(url, (50, y - 2, 550, y + 10), relative=0)
y -= 13
paragraph(
    "Evidence   /   horizon/data/plant.npz, witness.json, override.json, results.json. The code implements path packing, flow bounds, control synthesis and exact rational certificates.",
    9,
    "Sans",
    grey,
)
end()
c.save()
