"""Build the research note from its text and published data. Requires ReportLab."""

import json
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from reportlab.platypus import Paragraph

ROOT = Path(__file__).resolve().parent
BASE = "https://github.com/ArtificialZeng/KineTape"
fonts = Path("/System/Library/Fonts/Supplemental")
if (fonts / "Georgia.ttf").exists():
    for name, f in zip(
        ("Body", "Head", "Bold"),
        ("Georgia.ttf", "Arial.ttf", "Arial Bold.ttf"),
        strict=True,
    ):
        pdfmetrics.registerFont(TTFont(name, str(fonts / f)))
    body, head, bold = "Body", "Head", "Bold"
else:
    body, head, bold = "Times-Roman", "Helvetica", "Helvetica-Bold"
ink = "#122C42"
dim = "#486074"
teal = "#007F75"
orange = "#C05B23"
pale = "#E9F5F2"
line = "#C9D9DC"
W, H = 595, 842
X = 48
B = W - X * 2


def label(x, y, s, size=10, f=head, color=ink, side="left"):
    c.setFillColor(HexColor(color))
    c.setFont(f, size)
    getattr(
        c,
        {
            "left": "drawString",
            "right": "drawRightString",
            "center": "drawCentredString",
        }[side],
    )(x, H - y, s)


def box(x, y, w, h, color):
    c.setFillColor(HexColor(color))
    c.rect(x, H - y - h, w, h, fill=1, stroke=0)


def rule(y):
    box(X, y, B, 0.6, line)


def page(n, subject):
    global cursor
    if n > 1:
        c.showPage()
    label(X, 39, "KINETAPE    /    RESEARCH NOTE", 9, bold, teal)
    label(W - X, 39, subject.upper(), 9, bold, dim, "right")
    rule(51)
    rule(790)
    label(
        X,
        808,
        "Research draft    /    Simulation and exact arithmetic    /    Independent review pending",
        8.5,
        head,
        dim,
    )
    label(W - X, 808, f"{n}   /   {page_count}", 9, bold, teal, "right")
    cursor = 68


def title(s, size=25):
    global cursor
    for row in s.split("|"):
        label(X, cursor + size, row, size, bold, ink)
        assert pdfmetrics.stringWidth(row, bold, size) < B + 1, row
        cursor += size * 1.14
    cursor += 12


def text(s, small=False):
    global cursor
    p = Paragraph(
        s,
        ParagraphStyle(
            "text",
            fontName=head if small else body,
            fontSize=9.8 if small else 10.85,
            leading=14 if small else 16.35,
            textColor=HexColor(dim if small else ink),
        ),
    )
    _, h = p.wrap(B, 700)
    p.drawOn(c, X, H - cursor - h)
    cursor += h + 9


def section(s):
    global cursor
    label(X, cursor + 16, s, 13.6, bold, teal)
    cursor += 24


def equation(s):
    global cursor
    box(X, cursor + 2, B, 31, pale)
    label(W / 2, cursor + 22, s, 11.6, bold, ink, "center")
    cursor += 43


def table(rows, cols):
    global cursor
    for j, row in enumerate(rows):
        if j % 2 == 0:
            box(X, cursor, B, 23, pale if j == 0 else "#F3F7F9")
        for i, v in enumerate(row):
            label(
                X + cols[i],
                cursor + 15,
                v,
                9.6,
                bold if j == 0 else head,
                teal if j == 0 else ink,
                "left" if i == 0 else "right",
            )
        cursor += 23
    cursor += 10


def link(s, url):
    global cursor
    label(X, cursor + 11, s, 9.7, bold, teal)
    c.linkURL(url, (X, H - cursor - 15, X + B, H - cursor), relative=0, thickness=0)
    cursor += 18


def done():
    print("Body ends at", round(cursor, 1))
    assert cursor < 794


def tree():
    global cursor
    y = cursor
    box(X, y, B, 130, "#F1F7F8")
    for j, (n, t) in enumerate([(4, "4 joints"), (9, "9 joints"), (20, "20 joints")]):
        x = X + 14 + 164 * j
        label(x, y + 20, t, 11, bold)
        for k in range(n):
            level = (k + 1).bit_length() - 1
            gap = 136 / 2**level
            at = x + gap * (k + 1.5 - 2**level)
            by = y + 33 + level * 14
            if k:
                above = x + gap * 2 * ((k - 1) // 2 + 1.5 - 2 ** (level - 1))
                c.setStrokeColor(HexColor("#799CA4"))
                c.setLineWidth(1.3)
                c.line(above, H - by + 14, at, H - by)
            c.setFillColor(HexColor(orange if k == 0 else teal))
            c.circle(at, H - by, 3.6, fill=1, stroke=0)
        for z in range(10):
            box(x + z * 13.75, y + 102, 11.5, 6, teal)
        label(x, y + 121, f"10 vectors  /  {10 * n} scalars", 8.5, head, dim)
    cursor += 143


def build(extra=None, dest=None, total=5):
    global c, page_count
    page_count = total
    c = canvas.Canvas(
        str(dest or ROOT / "ten-measurements.pdf"), pagesize=(W, H), invariant=1
    )
    c.setTitle("Ten simultaneous measurements for inverse dynamics on rigid trees")
    c.setAuthor("KineTape")
    page(1, "Question and result")
    title("Ten simultaneous measurements|for inverse dynamics on rigid trees", 27)
    text(
        "How many observations determine the motor efforts for every future maneuver of an unfamiliar robot? For a fixed-base tree with known geometry, independent hinges or slides, and the drive model below, ten generic state and effort vectors suffice in exact arithmetic. We give a six-hinge example in which nine never suffice. Both statements concern the function mapping motion to effort. Many physical parameter vectors can represent that same function."
    )
    tree()
    text(
        "Figure 1. The same ten states can excite every local system. Each observation contains a reading at every motor. The total number of scalar measurements grows with the size of the tree.",
        True,
    )
    section("One query and its limits")
    text(
        "A query specifies all joint coordinates, their velocities and their accelerations. It returns the simultaneous vector of required motor efforts. The state is freely chosen from an open subset of state space. Gravity and the base frame are fixed. Each moving body has arbitrary rigid mass moments. Each port adds a constant diagonal rotor inertia, linear viscous drag and a linear spring at a known zero. The model excludes contacts, unknown external forces and hidden actuator states."
    )
    section("Why this matters for first use")
    text(
        "A controller need only identify the predictions required by its next maneuver. The ten-vector result is a worst-case limit for learning the whole function. With a known visibility pattern, a separate geometric argument recovers the tree from an incomplete home cloud plus clouds at two of the queried states. We also test a continuous controller that uses many more measurements, infers the tree while moving and turns feedback off for the final 950 ms."
    )
    text(
        "The exact count, the partial-view reconstruction and the simulated controller are distinct results. None establishes hardware reliability. All trials and failed decisions are available for inspection."
    )
    if extra is not None:
        link(
            "Extension on pages 6-8   /   One landmark, branch counts and the same-body test",
            BASE + "/tree/main/orbit",
        )
    link("Source, reproducible protocols and raw observations", BASE)
    done()
    page(2, "Upper bound")
    title("Eliminate one leaf at a time")
    section("1   A 13-dimensional local coordinate system")
    text(
        "For a point of unit mass at local position x, its world acceleration a and the columns of its translational Jacobian J are affine in x. Its generalized force is J transposed times (a - g), where g is gravitational acceleration. This is quadratic in x. Integration over a body needs the mass, three first moments and six independent second moments. The ten point evaluations at zero, the six signed coordinate vectors and the three pairwise sums of positive coordinate vectors span the quadratic polynomials by elementary interpolation. Signed weights at those nodes represent every inertia linearly. Three motor coefficients complete a 13-column block."
    )
    section("2   Local effort dimension is at most ten")
    text(
        "A leaf motor moves only its link. For a hinge, place point masses at three distinct positions along its axis. Their positions do not depend on the hinge angle. Each produces zero force at this motor. Their moment vectors are independent since restricting the moments to the line includes the constant, linear and quadratic powers of distance along it. The local function space therefore has dimension at most 13 - 3 = 10. For a slide the local Jacobian column is constant in x, so mass and first moments plus the three motor terms give at most seven."
    )
    section("3   One generic batch works at every elimination step")
    text(
        "If r analytic functions are linearly independent, their evaluation rows span r dimensions. Otherwise a nonzero common annihilator would give a dependence of functions. Thus some r-row minor is a nonzero analytic function of the states. Its zero set has measure zero. Since r is at most ten, ten generic evaluations recover the whole local function. Projection onto a smaller tree preserves openness. Only finitely many local tests are required for any fixed tree, so one batch works for all of them simultaneously."
    )
    section("4   Transfer the unobservable difference to the parent")
    text(
        "Take a signed parameter difference giving identically zero effort at leaf j. Write its kinetic energy as half the quadratic form with symmetric mass matrix M(q), its potential as U(q), and its viscous coefficient as b. The coefficients of arbitrary accelerations in the leaf equation force row j of M to vanish identically. The derivative of the leaf momentum therefore vanishes. The residual equation is"
    )
    equation("- (1/2) v^T (dM / dq_j) v  +  dU / dq_j  +  b v_j  =  0")
    text(
        "The quadratic, constant and linear terms vanish separately. Thus M and U are independent of the leaf coordinate, and M has zero column j by symmetry. Freeze the leaf at zero. Its remaining effect is a signed rigid inertia attached to the parent. The motor terms leave no effect. Subtract any locally matching block from every measured motor vector. The residual is a smaller tree in the same linear class. Induction completes the proof."
    )
    done()
    page(3, "Lower bound")
    title("Nine queries cannot suffice uniformly")
    text(
        "Fix a chain of six unit-gain hinges in a common home frame. Divide each axis triple below by three to obtain a unit vector. Each anchor is a point on the corresponding line. The order is from base to tip."
    )
    table(
        [
            ["Joint", "Axis numerator", "Anchor"],
            ["1", "(1, 2, 2)", "(0, 0, 0)"],
            ["2", "(2, -1, 2)", "(2, 1, 0)"],
            ["3", "(2, 2, 1)", "(1, 3, 0)"],
            ["4", "(1, -2, 2)", "(2, 3, 4)"],
            ["5", "(2, 1, 2)", "(3, 1, 5)"],
            ["6", "(2, 2, -1)", "(5, 2, 5)"],
        ],
        [10, 270, 480],
    )
    section("An exact rank witness")
    text(
        "The accompanying program fixes ten states using a deterministic integer sequence. Joint angles are multiples of a quarter turn and the velocities and accelerations are integers. Gravity has magnitude 981/100. Rotation matrices are rational at these states. Dividing each spring column by the quarter-turn angle is an invertible change of units. Point positions, derivatives and generalized forces can now be computed using rational numbers alone."
    )
    equation("rank of the 60 × 78 evaluation matrix  =  55  >  9 × 6")
    text(
        "The witness propagates point derivatives from the distal end back to the base. This is a separate implementation from the controller's floating-point world twists. Gaussian elimination over rational numbers gives 55 independent directions in the space of effort functions."
    )
    section("The unresolved direction can be physical")
    text(
        "Take an interior system with positive weight at all ten interpolation nodes on each body and strictly positive motor coefficients. Nine queries constrain at most 54 directions. Some perturbation is invisible to these queries but changes the required effort at another state. Scale it down to preserve all positive weights and motor terms. This constructs two physically admissible systems with the same answers and different future efforts. For an adaptive deterministic policy, identical answers force the same subsequent queries."
    )
    text(
        "The nonzero rank minor persists for generic states by analyticity. Restricting queries to a nonempty open region does not remove the lower bound. Extra sensors, constrained parameter families or observations between queries change the oracle."
    )
    link(
        "Exact witness   /   python -m glide.witness",
        BASE + "/blob/main/glide/witness.py",
    )
    done()
    page(4, "Experimental separation")
    title("From an unknown tree to a first reach")
    section("Recovering the geometry")
    text(
        "There are six unknown material points on every link. At home and at two other configurations their visible pairs are AB, AC and BC. Each view is an unordered union over bodies. Matching repeated segment lengths gives candidate pairs. The three views then contain all 15 distances of a proposed six-point shape. A rank-three Gram test and exact covers reject inconsistent groupings and endpoint flips. Distinct relative motions and the absence of false three-link cycles are needed. The geometric proof and exceptions are linked below."
    )
    text(
        "From the recovered relative motions, test each joint screw against every port's excursion. A matched tree and the simultaneous effort states supply the regressors. With ten noiseless queries, the largest absolute discrepancy over twenty additional states per model was below 0.000000001 on eight modified external models. A generated 24-link chain reached 0.001089. Postorder fitting can amplify roundoff."
    )
    section("Continuous first attempts in MuJoCo")
    text(
        "The live state starts at rest. A shared multisine servo excites the unlabelled ports. If a target posture is available but force information remains insufficient, the controller biases its motion toward that posture. It commits to a fixed 750 ms approach and a further 200 ms hold. The scorer checks point identity, the directed motor tree, a 2 mm peak position limit from arrival through holding, and a 0.055 peak nominal effort limit across 1,900 steps."
    )
    table(
        [
            ["Cohort", "Passed", "Declined", "Launched and failed"],
            ["Exact servo encoders", "48 / 48", "0", "0"],
            ["Identification velocity jitter", "6 / 16", "10", "0"],
            ["No velocity channel", "31 / 32", "1", "0"],
            ["Fivefold position noise", "6 / 16", "9", "1"],
        ],
        [9, 251, 332, 489],
    )
    text(
        "Table 1. Separate internal cohorts. Each uses eight modified models. All have synthetic point noise up to 5 micrometers and effort noise up to 0.00020. Measurement rates differ between the two controller versions. These rows cannot establish a paired effect of removing velocity sensing.",
        True,
    )
    text(
        "The 48 primary launches with exact encoders used 40 to 135 motor vectors and had median peak position error 0.088 mm. In the position-only version, 2 kHz positions and efforts are logged. A 98 ms window averages both sides of the inverse dynamics equations. Model-estimated accelerations correct recent displacements for the velocity at launch."
    )
    link("Geometry and failure conditions", BASE + "/blob/main/nameless/THEORY.md")
    link("First reach records and position-only follow-up", BASE + "/tree/main/sweep")
    done()
    page(5, "Decision and evidence")
    title("When does the controller know enough?")
    text(
        "Let X be the stacked measured regression matrix and Y the rows needed for a proposed future maneuver. All solutions of a consistent linear identification problem agree on Y exactly when the kernel of X is contained in the kernel of Y. A controller can therefore test a proposed maneuver without resolving every physical coefficient. In practice we estimate the projection residual and amplification of meter errors with a truncated singular value decomposition."
    )
    section("A force prediction can miss the point")
    text(
        "The force test concerns nominal states. Actual state errors accumulate in open loop. On the 48 primary trials with exact servo encoders, six executed plans exceeded a meter-only uncertainty estimate. In position-only case 95005, peak nominal effort error was 0.02308, within tolerance. The actual point error reached 11.727 mm. The measured discrepancy motivated a prospective test of task-space sensitivity."
    )
    risk = json.loads((ROOT / "data" / "summary.json").read_text())
    text(
        "We linearized the inferred dynamics along the continuation, propagated initial state and coefficient perturbations and projected through the endpoint Jacobian. A cutoff selected on earlier data delayed high-scoring launches in 48 new paired scenarios. Identical decisions shared one physical simulation. The scorer forked only at the first changed decision."
    )
    rows = [["Rule", "Passed", "Declined", "Launched and failed"]]
    for key, name in [
        ("old", "Original effort gate"),
        ("new", "Additional sensitivity test"),
    ]:
        z = risk[key]
        rows.append([name, str(z["pass"]), str(z["decline"]), str(z["failure"])])
    table(rows, [10, 250, 330, 485])
    text(
        "Table 2. The sensitivity score is an empirical diagnostic. The paired comparison counts the loss of executable actions as well as any reduction of bad launches. See the branch records for each changed decision.",
        True,
    )
    text(
        "The predicted sensitivity ranked the 29 original launches by peak hold error with Spearman correlation 0.827. The corresponding meter width gave 0.132. At 0.600 mm the extra screen changed four decisions. Case 96009 improved from 2.753 mm to 0.331 mm after 380 ms of extra sensing. One successful and one failed action were declined. The fourth passed under both rules. Total successes were unchanged."
    )
    section("Scope and prior work")
    text(
        "Prior work established inertial transfer and data informativity. This note gives a finite simultaneous measurement argument for a particular motor model. It has no independent priority assessment. External XMLs were stripped of contact and native actuation. Simulations exclude computation time, latency and hardware disturbances. No controller here has been tested on hardware."
    )
    link(
        "Wensing, Niemeyer and Slotine   /   Observability in inertial parameter identification",
        "https://arxiv.org/abs/1711.03896",
    )
    link(
        "van Waarde et al.   /   Data informativity for analysis and control",
        "https://arxiv.org/abs/1908.00468",
    )
    link(
        "Google DeepMind   /   MuJoCo Menagerie, pinned external models",
        "https://github.com/google-deepmind/mujoco_menagerie/tree/75baad4273c9baa79bbafd158a96098831a96b3a",
    )
    link(
        "KineTape   /   Frozen decision rules, paired outcomes and code",
        BASE + "/tree/main/handoff",
    )
    done()
    if extra is not None:
        extra()
    c.save()


if __name__ == "__main__":
    build()
