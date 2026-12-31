"""Append the common-path criterion and the information cost of angular travel."""

import json
from pathlib import Path

from handoff import paper as p
from handoff.paper import BASE, done, equation, link, page, section, table, text, title
from lift.paper import extra as earlier

HERE = Path(__file__).resolve().parent


def extra():
    earlier()
    p.c.setTitle("First contact | How much must a robot know before it acts?")
    page(17, "Theory   /   Jointed mechanisms")
    title("When every posture is still reachable")
    text(
        "A jointed arm can lose a direction of instantaneous rotation without losing a single reachable configuration. The claim below concerns continuous paths with arbitrary duration. The observation model on the next page is stronger than the consecutive finite steps used in the preceding simulation."
    )
    section("What do all compatible loads agree on?")
    text(
        "Take a connected open region of a fully actuated mechanism with known unloaded dynamics. For each of k rigid loads the mass and center are known. In each mount frame let K be the intersection of the kernels of all feasible inertia differences D. Assume the stacked map from joint rates to the k body angular velocities has full row rank 3k throughout."
    )
    text(
        "Starting from rest, a joint path requires identical commands on all compatible bodies exactly when each body angular velocity w stays in its own K. Indeed the difference in required moment at one mount, with orientation R, is"
    )
    equation("D w' + w × (D w)   =   R transposed d(R D w)/dt")
    text(
        "The transpose of the stacked rate map is injective, so equal commands force every moment difference to vanish. The vector R D w then remains zero. The converse follows from the same identity. If K is a line only axial rotations are available. If K is zero the orientation cannot change."
    )
    section("Two dimensions suffice at every mount")
    text(
        "Suppose every K contains a plane. Full row rank allows the orientations and remaining coordinates to be varied independently in a local chart. At each mount choose a normal n to the plane. For any small relative rotation R, first turn n to R n along the short arc. The turn axis lies in the plane. The remaining rotation is about n."
    )
    text(
        "Page 19 gives a path for this remaining turn using only the plane. Its length tends to zero with the requested angle. Thus nearby postures can be joined within the chart. Interpolate the spare coordinates and stop smoothly at each join. Reversibility makes reachability an equivalence relation. Every class is open. Connectedness leaves only one class."
    )
    text(
        "We assume smooth dynamics with unique solutions and no unmodeled forces or effort limits. A specified finite deadline or a singularity can change the answer. This result concerns identical trajectories, leaving open strategies whose transients differ between bodies.",
        True,
    )
    link("Complete hypotheses and proof", BASE + "/blob/main/budget/THEORY.md")
    done()
    page(18, "Theory   /   Simultaneous queries")
    title("Two readings across many mounts")
    text(
        "At the query posture assume the stacked linear and angular velocity map B has 6k independent rows. Measure static effort and subtract empty support. Solving through the transpose of B separates the mount wrenches. Each gives mass m and two components of first moment h from known gravity."
    )
    text(
        "A query gives the entire joint acceleration a under excess effort p at this same rest state. Subtract the empty mass matrix times a from p. Separate the mount wrenches again. If v and u are the linear and angular acceleration entries of B a, each wrench satisfies"
    )
    equation("force = m v + u × h                 moment = h × v + J u")
    text(
        "A nonvertical u gives the last component of h. Two independent directions give the action of the inertia J on a plane. Independent continuous random inputs with a density produce these directions at all mounts almost surely, since the loaded mass matrix is invertible and each angular map has rank three."
    )
    section("Prediction still distinguishes the alternatives")
    text(
        "A small inertia change along the missing normal preserves both readings for an interior physical moment. It changes the required command for an acceleration along that normal. A third independent response determines the full inertia. With a single query, common rotations are at most axial. Perturbing the unknown inertia can misalign the response even with a known goal."
    )
    rows = json.loads((HERE / "example.json").read_text())["witnesses"]
    table(
        [["Loads", "Ports", "Response gap", "Moment gap", "Off-plane effort gap"]]
        + [
            [
                str(r["loads"]),
                str(r["ports"]),
                f"{r['max_abs_residuals']['same_query']:.2e}",
                f"{r['max_abs_residuals']['common_moment']:.2e}",
                f"{r['outside_plane_effort_difference']:.5f}",
            ]
            for r in rows
        ],
        [10, 110, 225, 333, 482],
    )
    text(
        "Table 11. Algebraic examples with a shared carrier joint and independent ideal wrists. The first two gaps are maximum absolute component differences for two responses and 301 samples of a common turn. The last is a generalized effort vector norm for a different acceleration. Values use the example’s coordinates. These are equation checks without time integration.",
        True,
    )
    text(
        "The width of each query grows with the mechanism. An instantaneous rest response is an ideal sensing operation. The arm simulation on page 16 does not have this oracle.",
        True,
    )
    link("Witness data and observation code", BASE + "/tree/main/budget")
    done()
    page(19, "Theory   /   Exact stopping boundary")
    title("One target, two stopping decisions")
    text(
        "After two readings, let the missing inertia vary by plus or minus r along unit normal n. Request a turn of angle t about n. Measure total angular travel by the integral of speed. Let X be the integral of the absolute component of body angular velocity along n. The smallest worst integrated angular momentum error along a prescribed path is r X."
    )
    section("A sharp frontier for a travel cap C")
    text(
        "Use radians, with t between zero and pi. A cap below t is impossible. Otherwise, for an unrestricted orientation and a common trajectory from rest, the horizontal distance d and the smallest attainable X are"
    )
    equation("d² = t (4π − t)               minimum X = max(0, (d² − C²) / (4π − 2t))")
    text(
        "To see the lower bound, remove the integrated axial spin by rotating the moving frame back about n. Its new rate is transverse. For X at most t, at least t minus X of axial rotation remains at the endpoint. The classical horizontal distance formula and the integral triangle inequality give squared travel at least d(t minus X) squared plus X squared."
    )
    section("An attaining motion")
    text(
        "Let x be that minimum, h the horizontal distance for angle t minus x, k equal to 2π minus t and e a unit transverse direction. For scalar phase s from zero to one use rotation vector exponentials"
    )
    equation("R(s) = exp( s [h e + (k + x)n] ) exp(−s k n)")
    text(
        "The first factor turns through 2π. The axial rate per unit phase is x and transverse speed is h. The path can start and end at rest. Exact agreement for the whole inertia interval is possible precisely when x is zero. For positive x this is a nominal optimum. One additional independent reading enables the direct turn."
    )
    text(
        "A 30 degree turn requires 143.875 degrees of shared travel, rounded. A cap of 150 suffices. A cap of 90 forces at least 19.091 degrees of axial travel. At duration T the peak moment ambiguity is at least 4 r x divided by T squared. This last bound need not be tight. A jointed mechanism still needs a feasible lift of the path.",
        True,
    )
    link(
        "Interactive stopping decision",
        "https://artificialzeng.github.io/KineTape/results/budget.html?lang=en",
    )
    link("Proof including both quaternion lifts", BASE + "/blob/main/budget/THEORY.md")
    link(
        "Berestovskii and Zubareva   /   Sub-Riemannian distance on SU(2) and SO(3)",
        "https://arxiv.org/abs/1411.4718",
    )
    done()


if __name__ == "__main__":
    p.build(extra, HERE / "knowledge-and-motion.pdf", 19)
