"""Build the short contact study from the outcome logs and trace samples."""

import json
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.pdfgen import canvas

from handoff import paper as p
from handoff.paper import BASE, done, equation, link, page, section, table, text, title

ROOT = Path(__file__).resolve().parent
STUDY = ROOT / "watch_data"


def diagram(row):
    c = p.c
    top = p.cursor
    p.box(p.X, top, p.B, 166, "#edf4f6")
    c.saveState()
    paths = [row["trace"], row["watch_trace"]]
    a, b = row["destination"][:2]

    def project(x, y):
        return p.X + 98 + 1.38 * 1000 * (x - a), p.H - top - 122 + 1.38 * 1000 * (y - b)

    c.setLineWidth(1)
    c.setStrokeColor(HexColor(p.dim))
    c.circle(*project(a, b), 1.38 * 5)
    for j, path in enumerate(paths):
        points = [project(*v[4:6]) for v in path if v[0] >= row["start"] * 0.0005]
        path = c.beginPath()
        path.moveTo(*points[0])
        for xy in points[1:]:
            path.lineTo(*xy)
        c.setStrokeColor(HexColor(p.orange if not j else p.teal))
        c.setFillColor(HexColor(p.orange if not j else p.teal))
        c.setLineWidth(2.0)
        if not j:
            c.setDash([4, 3], 0)
        else:
            c.setDash()
        c.drawPath(path)
        c.circle(*points[-1], 3.3, stroke=0, fill=1)
    c.restoreState()
    p.label(p.X + 18, top + 19, "START", 8, p.bold, p.dim)
    p.label(p.X + 39, top + 129, "GOAL", 8, p.bold, p.dim)
    p.label(
        p.X + 195,
        top + 25,
        "UR5e     /     Late disturbance     /     Trial 109023",
        10,
        p.bold,
        p.ink,
    )
    p.label(p.X + 195, top + 49, "Peak error through 200 ms of hold", 10, p.head, p.dim)
    for k, (rule, color, name) in enumerate(
        [
            ("nominal", p.orange, "Original plan"),
            ("reactive", p.dim, "Act at first shift"),
            ("watch", p.teal, "Wait for a consistent fit"),
        ]
    ):
        y = top + 73 + k * 21
        p.label(p.X + 195, y, name, 10, p.bold, color)
        error = row["rules"][rule]["peak"] * 1000
        p.label(p.X + 472, y, f"{error:.2f} mm", 11, p.bold, color, "right")
    p.label(
        p.X + 195,
        top + 145,
        "Both the monitor and the last-clock rule acted at 1.51 s.",
        9,
        p.head,
        p.dim,
    )
    p.cursor += 175


def build():
    p.page_count = 3
    p.c = canvas.Canvas(
        str(ROOT / "blind-transport.pdf"), pagesize=(p.W, p.H), invariant=1
    )
    p.c.setTitle("A slip out of sight | First-use manipulation from joint measurements")
    p.c.setAuthor("KineTape")
    page(1, "Contact   /   Question and experiment")
    title("A slip out of sight", 29)
    text(
        "An unfamiliar robot learns its arm, takes a box on an open tray and gets one chance to change the route. It cannot see the load. A lateral push can move it after the robot has already decided its plan is adequate. Can the joints tell when that decision needs to change?"
    )
    row = json.loads((STUDY / "outcomes.jsonl").read_text().splitlines()[-1])
    assert row["seed"] == 109023 and row["case"] == "late"
    diagram(row)
    text(
        "Figure 1. Recorded horizontal center paths of a free box on the same simulated arm. Teal follows the monitor. Dashed orange keeps the original trajectory. The lines overlap before the correction. The circle has a 5 mm radius. The score also includes tray height.",
        True,
    )
    section("One episode, no reset of the arm")
    text(
        "Seven modified MuJoCo Menagerie arms have scrambled motor order, direction and scale. A level tray is attached at a marked point. Six shuffled 3D views include one persistent point per moving link with fresh clutter. During 1.6 s of initial excitation the robot fits the hinge tree, signed axes and the inverse dynamics it will need. It uses a generated leveling reach to get to a loading site 30 mm above home."
    )
    text(
        "An unknown free box is released from 1 mm above the tray. Only position and applied effort at all motor ports remain available, with noise and a 2 kHz servo. The controller estimates mass and horizontal offset from the difference between support effort and predicted empty-arm effort. The box may slide, rotate or lose contact."
    )
    section("The stronger comparator changed the conclusion")
    text(
        "The monitor passed 62 of 63 matched continuations. A retrospective point estimate at the last allowed clock passed all 63. The monitor reduced median error on disturbed trials but missed one late event. These simulations support blind recovery in this setting. They do not establish superiority over fixed timing or transfer to hardware."
    )
    link(
        "Interactive recorded paths   /   All 63 continuations",
        "https://artificialzeng.github.io/KineTape/results/tray.html?lang=en",
    )
    done()
    page(2, "Contact   /   Inference and falsification")
    title("When a rigid load stops fitting")
    text(
        "The arm estimates its empty inverse dynamics from finite differences of noisy positions and measured efforts. Apply five overlapping sine-fourth windows to the complete dynamics rows on the latest 160 ms of movement. Subtract the predicted empty effort from each measured row. Denote the residual vector by y and the ten payload coefficient columns by Z."
    )
    section("A falsifiable local assumption")
    text(
        "A load moving rigidly with the plate would satisfy y = Z z up to error. Its coefficients are mass times [1, center coordinates, six normalized inertia entries]. Divide by positive mass. The unknowns are now inverse mass and the nine normalized terms. With bounded independent coordinates this yields linear inequalities for each allowed unscaled error. The interval policy optimizes each horizontal coordinate in both directions."
    )
    text(
        "The timing challenge instead fits one bounded least-squares point in the normalized equations. Every 90 ms from 340 to 1,510 ms, the monitor checks the largest absolute residual back in motor coordinates. Above 0.009 it waits. Otherwise, an estimated shift beyond 5 mm triggers the only permitted correction. The trajectory smoothly changes which material point is to arrive at the target. The deadline stays fixed."
    )
    section("Can any admissible fixed load explain these rows?")
    text(
        "A poor fit alone cannot answer this question. Let P be the box model before dividing by mass, and h its support function. For any signed row combination a with sum of absolute weights at most one, the following bounds hold for every feasible candidate z."
    )
    equation(
        "a · y − h(Z transposed a)   ≤   minimum peak residual   ≤   max |y − Z z|"
    )
    text(
        "The left inequality follows from the triangle inequality and maximization over P. Compute h by choosing each normalized interval endpoint according to the coefficient sign, then the more favorable mass endpoint. This relaxation includes nonphysical inertias. Exclusion is stronger than fitting one representative poorly."
    )
    table(
        [
            ["109000, late push", "1.15 s", "1.24 s", "1.33 s", "1.42 s", "1.51 s"],
            [
                "Minimum peak residual",
                "0.00041",
                "0.18516",
                "0.66950",
                "0.21514",
                "0.00104",
            ],
            ["At 0.009", "Fits", "Excluded", "Excluded", "Excluded", "Fits"],
        ],
        [10, 198, 270, 342, 414, 487],
    )
    text(
        "Table 1. An independent arithmetic check of the saved decimals brackets each minimum to less than 0.0000001. The push starts at 1.201 s. These are retrospective statements about fitted matrices. Sensor and model errors outside the assumed envelope can also cause exclusion. A feasible fit alone cannot prove sticking.",
        True,
    )
    link(
        "Numeric witness and exact rational checker", BASE + "/blob/main/tray/verify.py"
    )
    done()
    page(3, "Contact   /   Outcomes and limits")
    title("How late should the robot decide?")
    text(
        "Carry the object 60–100 mm horizontally in 1.84 s. At every 0.5 ms tick from arrival through 200 ms of hold, require the norm of object XY error and tray height error to stay within 5 mm. Require the recovered graph and marker identities and a loading reach within 2 mm. Each matching group shares the same exploration and deposit."
    )
    section("First experiment   /   28 pairs")
    text(
        "All pushes finished before the first check. Initial planning alone passed zero disturbed cases. Fitting once at 520 ms passed 10 pairs. The adaptive interval policy passed 24. One arm fit failed, one plan exceeded a coordinate limit and two cases remained unresolved. The point estimate at 1,060 ms passed 26 pairs. This result motivated the second study."
    )
    section("Timing challenge   /   21 new triples")
    a = json.loads((STUDY / "with_last.json").read_text())
    labels = [
        ("nominal", "Initial plan"),
        ("reactive", "First shift over 5 mm"),
        ("fixed1060", "Fixed 1,060 ms"),
        ("fixed1420", "Fixed 1,420 ms"),
        ("watch", "Monitor and wait"),
        ("last", "Fixed 1,510 ms *"),
    ]
    table(
        [["Rule", "Quiet", "Early push", "Late push", "Total", "Triples"]]
        + [
            [
                name,
                *[str(a[k][c]["passed"]) for c in ("quiet", "early", "late")],
                str(a[k]["passed"]),
                str(a[k]["triples"]),
            ]
            for k, name in labels
        ],
        [10, 207, 290, 367, 425, 484],
    )
    text(
        "Table 2. The three conditions shift only the presence or timing of a single 20 ms push. * Added after the other outcomes were seen. Reused 28 identical outcomes. All 35 new branches matched every stored sensor reading up to the fork. A triple requires three successes. Conditions within a scene are dependent.",
        True,
    )
    text(
        "Across 42 disturbed branches the median peak error was 0.756 mm for the monitor and 1.289 mm for the last clock. In 109013 the monitor never accepted a new fit and missed by 44.44 mm. Acting on the final estimate still worked at 3.85 mm. An inconsistent load model can coexist with a useful position estimate."
    )
    text(
        "Assumptions include a known hinge family, a calibrated level mount, selected starting postures, accurate sensing, a single early or late disturbance, no computation delay and only box-to-tray contacts. Related research covers contact localization and transport under sticking constraints. This study evaluates a particular first-use controller and makes no priority claim.",
        True,
    )
    link(
        "Contact localization for robot arms in motion",
        "https://arxiv.org/abs/2011.03142",
    )
    link(
        "Non-prehensile object transportation with non-sliding constraints",
        "https://ieeexplore.ieee.org/abstract/document/10169079",
    )
    link(
        "Protocol, source, control comparisons and all failures",
        BASE + "/tree/main/tray",
    )
    done()
    p.c.save()


if __name__ == "__main__":
    build()
