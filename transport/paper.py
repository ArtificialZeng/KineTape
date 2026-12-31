"""Publish the full note, including the two-observation load result."""

import json
from pathlib import Path

from handoff import paper as p
from handoff.paper import BASE, done, equation, link, page, section, table, text, title
from orbit.paper import extra as earlier

HERE = Path(__file__).resolve().parent


def extra():
    earlier()
    p.c.setTitle("First contact | Unknown arms and indistinguishable payloads")
    page(9, "Extension   /   A moving load")
    title("Design a motion that does not need|the missing inertia")
    text(
        "A fixed-base arm discovers its body and reaches the pickup point as on page 8. At a simulated dock the support arrests residual joint speeds without repositioning the arm. Attach an unknown rigid load. Read its static balancing effort, then take the first 0.5 ms step toward a new point goal. What can the arm decide now, before any further feedback?"
    )
    section("Two simultaneous readings recover seven combinations")
    text(
        "Assume an exact unloaded inverse model and a full-rank spatial Jacobian at the attachment, so motor readings determine the residual wrench. Use body coordinates. Let m, h and J denote mass, first moment and symmetric rotational inertia about the indicated point. Let f denote point acceleration minus gravity, w angular velocity and a angular acceleration. Integration over material points gives"
    )
    equation("F = m f + a × h + w × (w × h)            T = h × f + J a + w × (J w)")
    text(
        "At static support, gravity gives m and the two transverse components of h. The first step starts at zero angular velocity. If a is nonzero and oblique to gravity, the force equation recovers the last component of h. Torque gives J a. Write e for the unit direction of a. All remaining inertia differences are symmetric matrices D satisfying D e = 0. They form a three-dimensional space."
    )
    section("Which motions give identical effort for every compatible load?")
    text(
        "For interior physical moments, assume small changes in every missing direction are feasible. Two loads disagree in moment by D a + w × (D w). Write w as an axial component plus transverse u. The axial moment difference is the axial component of u × (D u). For nonzero u some symmetric transverse matrix sends u to a nonparallel vector. Hence agreement forces u to vanish. Now D a must vanish for every such D, so angular acceleration is axial too. These conditions are also sufficient."
    )
    equation(
        "Every translation is admissible. Rotation is confined to the measured axis."
    )
    text(
        "This statement concerns information in continuous time. Joint feasibility, collisions and torque limits must be handled separately. At a singular Jacobian a difference in wrench may be invisible at the motors. The planner chooses an endpoint with a free turn about the observed axis and corrects intermediate orientations using the angular Jacobian. A discrete path needs a separate numerical check."
    )
    link(
        "Derivation, physical assumptions and exceptional cases",
        BASE + "/blob/main/transport/THEORY.md",
    )
    done()

    page(10, "Extension   /   Sharp bounds")
    title("How far apart can two commands be?")
    text(
        "A numerical trajectory may leave the ideal rotation family. We can still compute an exact interval for each required motor effort over all compatible loads supported in a ball of radius R. This calculation uses the learned nominal path. It does not bound the actual tracking error after the robot deviates from that path."
    )
    section("All physical second moments inside a ball")
    text(
        "Divide moments by mass. Write c for the center, M for the raw second moment and S for its covariance. Then J/m = tr(M) Id - M. The necessary and sufficient constraints for a supported nonnegative mass distribution are positive semidefinite S and tr(M) at most R squared."
    )
    text(
        "To see sufficiency, factor the positive semidefinite moment matrix with first row (1, c transposed) and lower block M as Z times its transpose. The form with diagonal (-tr(M), 1, 1, 1) pulls back through Z to a trace-zero matrix. Combine its extreme eigenvectors to find a unit direction of zero quadratic form. Restrict to the orthogonal complement and repeat. Every rotated column (r, x) now gives weight r squared at x/r with squared radius tr(M). Discard zero columns. At most four points are needed."
    )
    section("One scalar maximum")
    text(
        "In axes with e last, write S in blocks A, b and s. The measured data fix b and t = tr(A). The Schur complement restricts s to the interval from b squared norm divided by t up to R squared minus c squared norm minus t. For positive s the matrix A is b b transposed divided by s plus a positive semidefinite block with the remaining trace."
    )
    text(
        "Take the varying part of one effort row as a Frobenius product with S. Write its coefficient in blocks L, l and d. Assign the free trace to a top eigenvector of L with eigenvalue k. The largest possible value at fixed s becomes"
    )
    equation("k t + 2 l^T b + d s - g / s                 g = k ||b||² - b^T L b")
    text(
        "Here g is nonnegative. For nonnegative d choose the upper endpoint. For negative d clip the square root of g divided by negative d to the interval. At s = 0 the vector b must vanish and its quotient is taken as zero. Negating the functional gives the minimum. The implementation assumes positive t and a positive upper endpoint."
    )
    section("A necessary and sufficient test on the prescribed path")
    text(
        "Use every interval midpoint as the commanded effort. The largest half-width is achievable simultaneously in maximum absolute error. No other program on this nominal path can improve it since two feasible loads force the opposite ends of a widest interval. This assumes no binding command clipping."
    )
    link(
        "Executable interval solver and constructive witnesses",
        BASE + "/blob/main/transport/bounds.py",
    )
    done()

    page(11, "Extension   /   Physical alternatives")
    title("Two loads share the first step")
    rep = json.loads((HERE / "data/summary.json").read_text())
    text(
        "We used seven modified serial arms with four fresh trials each. Each arm first recovered its geometry and reached a pickup pose. At a dock it took a load without a model of its mass distribution. To construct a second load, split the first into two half-density copies translated by 250 mm in opposite directions along the observed acceleration axis. Mass and center are unchanged. The inertia difference annihilates this axis, so the same applied torque produces the same initial acceleration."
    )
    text(
        "Across 28 pairs the static effort differences were zero and the largest first-step acceleration discrepancy was below 3.5e-9 in port units. The simulator executed each continuation on both loads with identical commands. The original and alternative share a history. They are not independent trials."
    )
    rows = [["Motion", "Admitted", "Pair passed", "Fixed program", "Best program"]]
    for k, name in [
        ("free", "Point goal only"),
        ("endpoint", "Final turn constrained"),
        ("project", "Whole path projected"),
    ]:
        r = rep[k]
        rows.append(
            [name]
            + [
                str(r[z]) + " / 28"
                for z in ["allowed", "both", "sharp_original", "sharp_minimax"]
            ]
        )
    table(rows, [9, 209, 299, 395, 489])
    text(
        "Table 6. The first column counts advance permission under the frozen conservative screen. Pair passed includes forced simulations of declined plans. The final two columns count paths meeting the 0.055 nominal tolerance for every compatible load in a 0.52 m ball under a retrospective analysis.",
        True,
    )
    section("Why testing the original pair was insufficient")
    text(
        "Constraining only the final rotation passed on all 28 selected pairs. Yet seven plans were denied by the conservative screen. Of those, three already covered every compatible load. Two more could pass by changing the commands on the same nominal path. For the remaining two, even optimal commands could not meet the tolerance. We constructed three-point payloads at each end of the disputed intervals and evaluated them in MuJoCo."
    )
    table(
        [
            ["Case", "Best final-pose error", "Best full-path error", "Limit"],
            ["103010", "0.074692", "0.000152", "0.055"],
            ["103017", "0.085065", "0.000209", "0.055"],
        ],
        [10, 204, 378, 482],
    )
    text(
        "Table 7. Best worst-case motor effort errors over the entire compatible family. On the four constructed loads the earlier commands failed twice on effort, while all four still met the point tolerance. The projected plans passed all four tests.",
        True,
    )
    text(
        "Across the 28 primary pairs the largest projected hold error was 0.00755 mm. Exact simulated sensing, an ideal docking support, rigid attachment and zero computation delay are material assumptions. No general hardware guarantee follows."
    )
    link(
        "Inspect the paired tests and nominal ambiguity curves",
        "https://artificialzeng.github.io/KineTape/results/transport.html?lang=en",
    )
    link("Protocol, raw observations and full reports", BASE + "/tree/main/transport")
    done()


if __name__ == "__main__":
    p.build(extra, HERE / "unknown-loads.pdf", 11)
