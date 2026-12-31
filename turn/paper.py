"""Full note with the distinction between universal pose control and prediction."""

import json
from pathlib import Path

from handoff import paper as p
from handoff.paper import BASE, done, equation, link, page, section, table, text, title
from transport.paper import extra as earlier

HERE = Path(__file__).resolve().parent


def extra():
    earlier()
    p.c.setTitle(
        "First contact | When action requires less information than prediction"
    )
    page(12, "Extension   /   Pose control")
    title("Can the robot reach every pose before|it can predict every effort?")
    text(
        "Yes, in a particular free-body experiment. Give an unknown rigid body a force and moment at a marked point, in its own axes. Supply one static balance reading. Two selected acceleration responses from rest suffice to prescribe a common trajectory for every compatible body to any requested position and orientation. A third independent response is needed to recover the entire inertia in this interface."
    )
    text(
        "This extension isolates the load. It assumes full wrench authority, no joint or torque limits, no noise and a known semi-implicit integration rule. It does not put a six-axis actuator on the previously simulated arms.",
        True,
    )
    section("Use the measurements to discover two directions")
    text(
        "At identity orientation the static reading determines mass m and the horizontal components of the offset c from marker to center. Apply that equilibrium wrench plus a couple b. The center stays still. The measured angular acceleration u satisfies J u = b for central inertia J. The marker acceleration is -u × c, so a nonvertical u determines the remaining offset. A horizontal nonzero b guarantees this since u and b have positive inner product."
    )
    text(
        "Let h be the time step. The first command leaves angular velocity h u and a small known rotation. Use the balance wrench in the new axes. The additional braking couple below cancels the speed in a single unmeasured step, with the gyroscopic term accounted for."
    )
    equation("brake = -b + h² (u × b)")
    text(
        "The orientation change remains. If the target needs a second direction, take the component of the remaining rotation vector perpendicular to u as the next couple direction. It cannot be collinear with b. The second response v is independent of u. Apply the corresponding brake. The action of J is now known on the plane spanned by u and v."
    )
    section("What is still unknowable?")
    text(
        "Let n be a unit normal to the measured plane. Every symmetric inertia difference annihilating the two observed directions has form k n n transposed. Small nonzero k preserve physical feasibility at an interior central moment. These bodies have identical pulse and brake histories. Acceleration along n at rest needs a different couple. Therefore complete prediction is still impossible. Three independent couples determine J."
    )
    link(
        "Pulse interface and executable controller", BASE + "/blob/main/turn/control.py"
    )
    done()
    page(13, "Extension   /   Common trajectories")
    title("The two measured directions are enough")
    text(
        "For angular speed w and acceleration a in body coordinates, changing the central inertia by k n n transposed changes the moment at the center by"
    )
    equation("k [ n (n · a) + (n · w) (w × n) ]")
    text(
        "This vanishes whenever speed and acceleration lie in the measured plane. Select orthonormal directions X and Y in that plane. Factor the remaining rotation into intrinsic turns about X, then Y, then X. Every rotation admits this classical Euler decomposition. The axes move with the body. The net rotation axis can point out of their plane."
    )
    section("A discrete construction")
    text(
        "Prescribe scalar angle increments along one of these directions, ending each segment at zero speed. Set the next angular speed to the increment divided by the time step. Set acceleration to the finite difference of angular speeds. The required couple J a + w × (J w) is fully determined, including at axis switches. The semi-implicit rotation update then reproduces each chosen increment."
    )
    text(
        "Choose a center trajectory with endpoints adjusted for the rotating offset from the marker. Convert its force to the planned body axes, add c × F to the commanded moment, and apply both at the marker. Induction gives the same trajectory on every compatible body. For vertical motion with fixed attitude the unmeasured vertical offset drops out. A displacement restoring initial orientation uses one measured direction to undo the initial pulse rotation."
    )
    section("Why one direction cannot suffice for all orientation goals")
    text(
        "With only one measured acceleration u, any small symmetric difference D annihilating u is possible. At rest, common acceleration a must satisfy D a = 0 for every such D. This forces a to lie along u. If angular velocity is already along u, the uncertain gyroscopic term vanishes. The next acceleration is forced along u as well. Induction confines common rotations to one axis."
    )
    text(
        "Even a goal-dependent first couple cannot guarantee the axis. For a given nonzero couple, a generic unknown positive inertia sends the response away from the requested rotation axis. This establishes a worst-case lower bound for common exact trajectories. It leaves open policies that reach the same endpoint by different trajectories on different bodies."
    )
    text(
        "Two-axis factorization is classical. The information question here asks what can be executed after measuring the action of an unknown inertia on a plane.",
        True,
    )
    link(
        "Billig   /   Optimal attitude control with two rotation axes",
        "https://epubs.siam.org/doi/10.1137/140986438",
    )
    link(
        "Detailed separation argument and comparator",
        BASE + "/blob/main/turn/THEORY.md",
    )
    done()
    page(14, "Extension   /   Paired pose trials")
    title("Changing the path of a turn")
    text(
        "A free rigid body receives a target pose at its marked point. Each measured pulse takes 1 ms and its computed brake takes 1 ms. After that the body has 1.95 s to move and 200 ms to hold. Both physically distinct bodies must stay within 2 mm and 0.2 degrees of the requested pose from arrival through the hold. No new readings enter during the final 2,150 commands."
    )
    r = json.loads((HERE / "data/summary.json").read_text())
    table(
        [["Task", "Dynamic reads", "Direct turn", "Composed plan"]]
        + [
            [
                label,
                str(r[k]["reads"][0]),
                str(r[k]["direct"]["both"]) + " / " + str(r[k]["attempts"])
                if "direct" in r[k]
                else "n/a",
                str(r[k]["passes"]) + " / " + str(r[k]["attempts"]),
            ]
            for k, label in [
                ("lift", "Vertical translation"),
                ("translate", "General translation"),
                ("random", "Uniform orientation"),
                ("half", "Half turn"),
            ]
        ],
        [10, 257, 367, 486],
    )
    text(
        "Table 8. All trials include a static support reading. In the 36 rotation cases the second inertia was displaced 85 percent toward the more distant physical interval boundary. The initial measurement discrepancies were below 1.2e-14. These pairs deliberately expose the remaining ambiguity.",
        True,
    )
    section("The cost of avoiding the unknown component")
    text(
        "The direct program rotates along a shortest arc. Its estimate uses the midpoint of the physically possible inertia interval. That choice minimizes the maximum nominal torque ambiguity for the prescribed direct path. It does not optimize actual endpoint error. Both programs have the same duration."
    )
    table(
        [
            ["Median over 36 pairs", "Direct turn", "Composed plan"],
            ["Angular travel", "155.85 degrees", "177.25 degrees"],
            ["Peak marker moment", "1.382 N m", "1.482 N m"],
            ["Larger position error", "27.79 mm", "Below 1e-8 mm"],
            ["Larger attitude error", "1.086 degrees", "Below 1e-9 degrees"],
        ],
        [10, 310, 480],
    )
    text(
        "Table 9. The median of paired peak moment ratios was 1.07. The composed plan stops at intermediate turns. Its near-zero errors reflect a matched integrator and ideal arithmetic up to floating-point roundoff. They do not estimate laboratory precision.",
        True,
    )
    text(
        "The free-body and serial-arm studies use different action interfaces. An arm must also realize the computed wrench path under its joint, workspace and actuator constraints. That transfer has not been demonstrated for arbitrary pose targets."
    )
    link(
        "Interactive pose traces   /   Switch between the two physical alternatives",
        "https://artificialzeng.github.io/KineTape/results/turn.html?lang=en",
    )
    link(
        "All pulse histories, frozen design, results and code", BASE + "/tree/main/turn"
    )
    done()


if __name__ == "__main__":
    p.build(extra, HERE / "action-and-prediction.pdf", 14)
