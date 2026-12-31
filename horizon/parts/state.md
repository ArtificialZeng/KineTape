# Minimal predictive widths

`minimal_widths(H)` returns a list indexed by the number of cars read, from 0 through n. `widths, transitions, terminal = minimal_widths(H, return_model=True)` also gives the minimal layered predictor. Start at state 0. At cut `t`, reading action `b` sets `state = transitions[t][state, b]`. After n actions, `terminal[state]` is the safe flag. State IDs are local to each cut.

Assume n, D ≥ 1, all words over the D profiles are admissible, and safety is exactly the conjunction of selected negative entries of the integer array H of shape `(n-1, D, D)`. Only the signs matter. Unsafe prefixes remain in the domain.

For prefix p of length t define its residual by `R_p(s) = safe(ps)` for **every** suffix of length n−t. A nonempty prefix has raw state ⊥ if an edge already failed, otherwise its last profile a. At cut n, ⊥ rejects and every a accepts the empty suffix. Working backwards at cut t ≥ 1, form one row per raw state, indexed by the next action b:

- ⊥ always leads to the next ⊥ class.
- a leads to the next b class if `H[t-1,a,b] < 0`, otherwise to the next ⊥ class.

Group identical rows. By induction these classes are exactly the residuals: split any nonempty suffix into its first action and remainder. In particular a prefix with no safe completion merges with ⊥ even if no edge has failed yet. The empty prefix maps the first action directly to its profile class. A forward pass from this root removes unreachable classes and renumbers the rest. Hence each interior width is at most D+1, with no automatic extra rejecting state.

Any deterministic action-conditioned latent predictor exact for the final Boolean under all continuations must separate unequal residuals, since the same latent and suffix produce the same output. Equal residuals have equal successors under each action, so the constructed abstraction attains this lower bound at every cut. `distinguishing_suffix(transitions, cut, left, right)` follows differing successors to opposite labels, returning `()` at distinct terminal states or `None` for equal states.

The cut is known. Minimality concerns discrete predictive states, not latent vector dimension, violation time, trajectories, or post-contact dynamics.
