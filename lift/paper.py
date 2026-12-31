"""Append the integrated first-lift evidence to the previous research note."""

import json
from pathlib import Path

from handoff import paper as p
from handoff.paper import BASE, done, equation, link, page, section, table, text, title
from turn.paper import extra as earlier

HERE = Path(__file__).resolve().parent


def extra():
    earlier()
    p.c.setTitle("First contact | An unfamiliar arm carries an unknown load")
    page(15, "Integration   /   Joint limits and an unknown load")
    title("The first lift with an unfamiliar arm")
    text(
        "Can a jointed arm discover its own structure, pick up an unknown rigid object and reach a prescribed pose in a single episode? We tested seven modified serial arms in MuJoCo. The input describes a point to move to a dock and then a destination with a change of orientation relative to home. A hidden reachable posture supplies the goal."
    )
    section("Before loading")
    text(
        "The controller sees three shuffled clouds, each with a persistent point per moving link and fresh clutter. It recovers the tree and signed joint axes. Of ten unloaded vector samples of position, speed, acceleration and effort, seven precede the directed approach and three occur during it. A 2 kHz servo runs throughout this exploration. The next 1,900 efforts are fixed before reaching the dock."
    )
    section("When to stop measuring")
    text(
        "The fixture stops residual motion at the actual pose and attaches an offset load. After measuring static support, send a 0.5 ms command toward a solution of the pose equations. For the first candidate path, center each effort within its physically admissible interval. Require maximum radius 0.055 in port units and check fit, coordinate and drive limits."
    )
    text(
        "The first cohort exposed a failure. Small effort errors can accumulate into large pose errors. Later versions also propagate local state sensitivity to the remaining inertia through the planned path. Carry the six output intervals into position and orientation boxes. Ask for another reading if the respective corner norms exceed 0.8 mm or 0.08 degrees. This screen uses a local linearization."
    )
    section("How to move with incomplete information")
    text(
        "When needed, the very next command excites the transverse part of the requested turn. There is no brake between observations. Approximate the load equations by rank nine, retaining an uncertain inertia direction along n. Fit a smooth bend of the joint path to reduce incremental rotation about that axis, holding both endpoints fixed."
    )
    equation("residual at tick i   =   n · log( R(i) transposed R(i+1) ) / h")
    text(
        "Select the admitted path with smaller predicted effort ambiguity before scoring. Execute 750 ms of motion and 200 ms of hold open loop. Finite steps, joint constraints and the truncated fit make this transfer numerical. The free-body guarantee on pages 12 and 13 does not apply.",
        True,
    )
    link("Planner and stopping rule", BASE + "/tree/main/lift")
    done()
    page(16, "Integration   /   Three frozen cohorts")
    title("Which decisions changed the outcome?")
    text(
        "Each task pairs two physical load distributions. Both must stay within 2 mm and 0.2 degrees from arrival through the hold and within 0.055 nominal effort error on every port. A declined plan or a missed pickup counts as a failure. Different rows use different tasks."
    )
    first, second, last = [
        json.loads((HERE / "data" / d / "summary.json").read_text())
        for d in (".", "pose", "robust")
    ]
    table(
        [["Cohort", "One read", "Two reads", "Declined", "Passed pairs"]]
        + [
            [
                label,
                str(z["decisions"]["one"]),
                str(z["decisions"]["lift"] + z["decisions"].get("direct", 0)),
                str(z["denied"]),
                f"{z['passes']} / {z['trials']}",
            ]
            for label, z in [
                ("Effort screen", first),
                ("Add pose screen", second),
                ("Revised solvers", last),
            ]
        ],
        [10, 205, 295, 378, 486],
    )
    text(
        "Table 10. Read counts classify launched plans by loaded acceleration samples. Static support, the unloaded observations and servo traffic are additional. Seeds and changes to the protocol were recorded in successive commits before their respective runs.",
        True,
    )
    section("Four early commitments and three refusals")
    text(
        "All four first-cohort misses followed one reading. We chose the pose screen threshold using that cohort. On the next 28 tasks it changed two decisions, recovering one pair. In case 106012 the worst attitude error fell from 0.251 degrees to below 0.000002 degrees. Without the screen 24 pairs passed, with it 25 passed."
    )
    text(
        "One pose solve failed and two requested pulses exceeded the drive limit. Alternative solver starts and damped pulses recovered all three from stored docks. These retrospective continuations do not alter the table."
    )
    section("A fresh matched comparison")
    z = last["selected"]
    text(
        f"On the last cohort the rules with and without the pose screen each passed {last['passes']} pairs. The screen cost two extra readings. Those observations distinguished the two objects, which then received separate programs. The other 26 pairs shared commands. Worst hold errors were {1000 * z['point'][2]:.3f} mm and {z['angle'][2]:.4f} degrees."
    )
    text(
        f"On the 20 common-program two-read tasks, direct interpolation and the bent path both passed every pair. The median ratio of their predicted effort radii was {last['gap_reduction'][1]:.2f}. The reduction describes model uncertainty. It did not increase this pass count."
    )
    text(
        "Exact sensors, known gravity, fixed bases, independent hinges and rigid docking are assumed. No realistic gripping, contacts, planning delay or hardware trial is included.",
        True,
    )
    link(
        "Interactive replay of all 28 latest tasks",
        "https://artificialzeng.github.io/KineTape/results/lift.html?lang=en",
    )
    link(
        "Earlier misses, matched controls and planner inputs",
        BASE + "/tree/main/lift/data",
    )
    done()


if __name__ == "__main__":
    p.build(extra, HERE / "first-lift.pdf", 16)
