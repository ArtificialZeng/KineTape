Before reading test_counts: grid only, global radius 1, per-template half nearest
cross-label separation (rounded down after subtracting one), and the proposed
one-step dilation of clean margin >= 3 restricted to drift <= 4. The cutoff is
the worst same-label interpolation error on three leave-middle-plane-out checks
(4,2,1). All physical count symbols 0..64 permitted; no continuous prior claimed.
Unbounded unique label NN is a diagnostic, not a bounded baseline. Core-only is
reported as membership, not a one-error decoder. Evaluate clean, all nonidentity
one-count replacements, and all two-position moves toward one closest rival of
the grid-predicted class (first sorted rival template breaks ties, no truth).
Report correct, wrong, rejected and per-trace worst case. No test tuning.
Public aggregate baseline in the local probe documentation is already known.
