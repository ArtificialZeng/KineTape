# Mandatory queries before any readings

Fix the public data and feasible triangle menu. A query reveals one item exactly. No other observation distinguishes its possible values. Let $A(c)$ be the set of triangles within additive $\epsilon$ of optimal on completion $c$.

Before observing any answers, mark item $i$ if two admissible completions $c,c'$ agree everywhere except at $i$ and satisfy
$$
A(c)\cap A(c')=\varnothing.
$$
Any fixed query set omitting $i$ produces identical answers on these bodies. Its output must therefore be the same, contradicting safety on both. Thus the number of **distinct marked items** lower-bounds the nonadaptive query budget. Different marks may use different witnesses. This argument alone neither forces one adaptive path to query them all nor proves the bound tight. A change of exact optimizer alone is insufficient.

## One bit per item

In an abstract menu, give a known fallback triangle peak $K+D$ and $m$ alternatives peaks $K+x_i$, with independent $x_i\in[0,2D]$ and $0\le\epsilon<D$. Each alternative has one uncertain vertex score and two known scores at most $K$. No other triangles are allowed.

With all items at $2D$, only the fallback is safe. Changing just $x_i$ to zero makes only alternative $i$ safe. Even on this binary subfamily, every endpoint bit must be distinguished on the all-high path, including by adaptive rules.

Now independently put each item at zero with probability $0.99$, otherwise at $2D$. Scan until the first zero, which attains the universal lower bound $K$. If none appears, read all and minimize exactly. This remains safe on the entire box, yet the expected count is $\sum_{k=0}^{m-1}0.01^k<1.011$.
