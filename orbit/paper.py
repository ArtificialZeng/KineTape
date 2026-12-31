"""Extend the five-page note with geometry, a count theorem and the paired test."""

import json
from collections import Counter
from pathlib import Path

from handoff import paper as p
from handoff.paper import BASE, done, equation, link, page, section, table, text, title

HERE = Path(__file__).resolve().parent


def extra():
    p.c.setTitle(
        "First contact | Geometry, simultaneous dynamics measurements and task selection"
    )
    page(6, "Extension   /   Three views")
    title("One unnamed landmark on each link")
    text(
        "Can a robot reconstruct a moving body without recognizing parts or tracking markers across images? Consider a fixed base and independent hinges with unknown axes, parent links and signed motor scales. At home and two later poses we see a single fixed material point on each moving link. Every point is visible in all three calibrated 3D clouds. Point order changes freely. Each view includes fresh, independently drawn clutter with a continuous density."
    )
    section("A constructive identification claim")
    text(
        "For each port the two exact readings s and t have opposite signs. The absolute ratios |s| / |t| differ across ports. Each physical excursion has magnitude below a quarter turn. For generic points, scales and excitations these three views determine the tree, correspondence, port assignments, axis lines and scales. With just two views, even a known angle and a matched point leave a family of possible axes related by rotations around the observed chord."
    )
    text(
        "Begin at the fixed base. Undo a known parent's motion on the unused points of each cloud. A true immediate child rotates about one line. For a candidate triple a, b, c in time order, let B and C be the interior angles at b and c. The inscribed-angle theorem gives a common positive scale g. The sign of the axis absorbs the motor polarity."
    )
    equation("2 C / |s|   =   2 B / |t|   =   g")
    text(
        "The circle center and oriented normal give the axis. Remove the matching triple and its motor, extend the known tree and repeat. At least one true child is available at each unfinished step. The geometric argument requires an off-axis point and exact data."
    )
    section("Why a false edge generically fails")
    text(
        "A triple with mixed identities has at least one independently variable observation. The angle ratio is nonconstant as that point varies. For one true identity but a wrong edge or motor, the relative path contains another joint. Suppose the tested ratio is P/Q in lowest terms. A necessary equality is cos(2 Q C) = cos(2 P B). By Chebyshev polynomials in the double-angle cosines it becomes analytic after clearing squared-length denominators."
    )
    text(
        "Set all relative path gains except the other joint's to zero as a witness. The two cosines now differ for some small gain because its excursion ratio differs. Thus the cleared expression is nontrivial. For real ratios the original relation is analytic off degenerate triangles. Any open set of solutions would contain rational ratios and contradict the witness. Taking the finite union of exceptional sets completes the argument."
    )
    text(
        "The numerical solver uses narrower angle and gain limits. Missing landmarks, persistent clutter and small arcs can defeat it. The two-view obstruction concerns geometry alone.",
        True,
    )
    link(
        "Axis reconstruction, genericity argument and prior work",
        BASE + "/blob/main/orbit/THEORY.md",
    )
    done()
    page(7, "Extension   /   Exact query count")
    title("Which part of the robot must be known?")
    text(
        "Delete the fixed base. Let m count all moving links of one remaining component, including side branches. For generic spatial hinges in the drive model on page 1, the dimension D of its full effort function space and the least sufficient number K of simultaneous queries are"
    )
    equation("D(m) = 10m - 5                K(m) = ceil(D / m) = 10 - floor(5 / m)")
    counts = Counter(
        len(r["parents"]) for r in json.loads((HERE / "data/ranks.json").read_text())
    )
    table(
        [["Component size", "Dimension", "Queries", "Shapes checked"]]
        + [
            [str(i), str(10 * i - 5), str(10 - 5 // i), str(counts[i])]
            for i in range(1, 7)
        ],
        [10, 215, 320, 480],
    )
    text(
        "Table 3. All 37 rooted shapes through six links. For larger components the count stays at ten by the dimension lower bound and the elimination argument on page 2.",
        True,
    )
    section("Why the dimension is additive")
    text(
        "Project the space of effort functions onto the leaf motor. By transfer, the kernel is exactly the space of functions on the smaller tree with a zero leaf row. At the root, acceleration, speed, displacement and two gravity harmonics give at most five independent terms. The exact one- and two-link ranks are 5 and 15. Thus the second leaf attains the local upper bound of ten. Any non-root leaf contains this two-joint test when all but its immediate parent and itself are held fixed. The corresponding nonzero minor persists generically. Each new leaf therefore adds ten dimensions."
    )
    section("Can simultaneous rows attain the ceiling?")
    text(
        "Each query adds at most m independent scalar constraints on this component. The argument on page 3 gives necessity. For sufficiency below six links we enumerate all parent-before-child arrays, identifying isomorphic trees by sorted recursive child signatures. On each shape, rational elimination using the first m axes of page 3 gives rank D at K states. The nonzero minors extend to generic states and geometries. From six links onward the ten-state upper bound suffices."
    )
    text(
        "Independent components can share observations. For any selected set the answer is its largest K. This concerns the whole inverse dynamics function on those components. An individual reach can need less. Parallel axes and alignment with gravity can reduce the count. With calibrated encoder readings two queried poses can also supply the two moving clouds on page 6."
    )
    link("Exact theorem, proof and falsifiers", BASE + "/blob/main/orbit/COUNT.md")
    link(
        "Enumerate the rational witnesses   /   python -m orbit.count",
        BASE + "/blob/main/orbit/count.py",
    )
    done()
    page(8, "Extension   /   Paired interventions")
    title("One observation history, three decisions")
    rep = json.loads((HERE / "data/report.json").read_text())
    text(
        "Each of 16 new simulated mechanisms has ten shuffled ports. Three independent root branches carry one, two and seven links. We change the point to be moved while keeping the exact prefix of exploration fixed. The controller receives one point index and a 3D destination. It discovers the tree, extracts the entire relevant component and tests a candidate trajectory against the observed row space. It never reads the count formula."
    )
    rows = [["Target component", "Observations", "Launch time", "Passed", "Worst hold"]]
    for j, z in enumerate(rep["paired"]["by_task"]):
        rows.append(
            [
                ["One link", "Two links", "Seven links"][j],
                str(z["samples"][0]),
                f"{z['commit'][0]:.4f} s",
                f"{z['passed']} / {z['count']}",
                f"{z['hold'][2] * 1e3:.5f} mm",
            ]
        )
    table(rows, [10, 219, 322, 391, 487])
    text(
        "Table 4. All 16 bodies gave the same triplet. The simulator forks only on commitment. Non-task branches receive zero effort and may swing freely. Their peak absolute encoder reading reached 1.60 port units. These alternatives share histories and are statistically dependent.",
        True,
    )
    text(
        "On body 102000 at observation five, the single-joint plan had normalized projection residual 4.79e-15. For the seven-joint plan a coefficient direction affecting past readings by at most 4.77e-13 changed a future prediction by 5.82. This is an algebraic ambiguity witness. Physical indistinguishability of the full servo history does not follow."
    )
    section("Separate whole-body cohorts")
    rows = [["One point per link", "Passed", "Declined", "Failed launch"]]
    for key, name in [
        ("precise", "Precise positions, noisy effort"),
        ("noise", "Noisy positions and effort"),
        ("ten", "Ten exact observations"),
        ("approach", "Seven plus three during approach"),
        ("adaptive", "Adaptive full-body program"),
    ]:
        z = rep[key]
        rows.append(
            [
                name,
                f"{z['passed']} / {z['count']}",
                str(z["declined"]),
                str(z["bad_launches"]),
            ]
        )
    table(rows, [10, 300, 386, 483])
    text(
        "Table 5. Unpaired protocols. The first two read position and effort histories at 2 kHz. The last three use exact state and effort snapshots at the planner, with 2 kHz velocity and position feedback during exploration. The adaptive group includes 16 generated bodies alongside 32 modified external-model trials.",
        True,
    )
    text(
        "The adaptive controller waited 210 times, then executed 48 complete programs. In 45 trials the point moved closer to its goal while gathering the remaining evidence. The clock excludes computation. Each program lasts 950 ms. The experiments use synthetic landmarks and no contact. The count theorem was derived after the paired test."
    )
    link(
        "Interactive record   /   Change the requested point on the same history",
        "https://artificialzeng.github.io/KineTape/results/orbit.html?lang=en",
    )
    link("Frozen protocols and observations", BASE + "/tree/main/orbit")
    done()


if __name__ == "__main__":
    p.build(extra, HERE / "first-contact.pdf", 8)
