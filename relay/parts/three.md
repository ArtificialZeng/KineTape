# Three unit-amplitude poses

Index pads by row `y` and column `x`, starting at zero. Pose `r=0,1,2` displaces exactly pads of color `c=(x+2y) mod 3` by one, leaving others at zero. Assume the same linear, symmetric nearest-neighbor response in all poses, zero baseline and no active stops. Each pad moves once. Its own-color reading gives `d=K_ii`; each negated other-color reading sums incident weights to that color.

## Open paths and decoding

Write `t=x-y`, so `c=t mod 3`. Neighbors lie on `t±1`, with distinct colors for the two sides. Thus each off-color equation belongs to just one pair of consecutive integer diagonals. For `k=0,…,L-2`, diagonals `k,k+1` form one path starting at `(y,x)=(0,k)`, stepping right then down repeatedly to `(L-1-k,L-1)`. Transposing gives the negative half, reversing colors modulo three. These paths partition candidate edges, not pads. Missing edges simply have weight zero.

On an `n`-vertex path let `b_i=w_i+w_{i+1}` for `0≤i<n`, with fictitious `w_0=w_n=0`. Set `z_i=(-1)^i b_i`. Its sum telescopes to zero. Subtracting its mean orthogonally removes the sole inconsistency under noise. The unique least-squares decoder is

`w_j=(-1)^(j-1) sum_{i<j}(z_i-mean(z))`, `1≤j<n`.

`recover(Y)` returns the diagonal stored as an `L×L` grid (matrix `diag(d.ravel())` in row-major order), right weights `L×(L-1)` and down weights `(L-1)×L`. Work is `O(L²)` with `O(L)` path scratch. No positivity projection is applied.

## Sharp conditioning for these poses

Stack each diagonal and undirected weight once. Up to signs and permutations the forward map consists of identity, path blocks `B` and unused zero rows. `BᵀB` has diagonal 2 and adjacent entries 1. Its extreme modes are `sin(πj/n)` and `(-1)^(j-1)sin(πj/n)`: alternating weights nearly cancel at interior pads. For `L≥2` the longest paths have `m=2L-1` vertices. Thus with `α=π/(2m)`, the forward 2-norm is `2 cos α`, decoder 2-norm `1/(2 sin α)` and condition number `cot α`. The alternating mode attains the linear inverse growth; small perturbations about positive weights and anchors remain feasible by adjusting anchors at fixed diagonal.

The forward infinity norm is 2. For entrywise noise ≤`ε`, the centered prefix has `j` coefficients `1-j/n` and `n-j` coefficients `-j/n` before sign flips. Its absolute row sum is `2j(n-j)/n`, giving sharp maximum edge error `E=2L(L-1)ε/(2L-1)` and diagonal error ≤`ε`. Alternating signed noise with one phase reversal at the middle attains `E`. Recover `a_i=d_i-Σ_j w_ij`; both maximum anchor error and matrix spectral error are ≤`ε+4E` by absolute row sums. For measurement noise tensor `η`, duplicating edges gives `‖ΔK‖_F ≤ √2 ‖η‖_F/(2 sin α)`.

At the two extreme diagonals outward readings are unused. `L=2` gives two three-vertex paths. `L=1` uses only pose zero, has empty edge arrays and unit conditioning.
