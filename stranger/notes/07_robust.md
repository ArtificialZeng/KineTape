# Minimax radius for one nominal effort

Let $\theta=(m,K)$ lie in a known finite physical box $|\theta-c|\le d$. Assume exact regressors $X$ and target row $a$, with observations $y=X\theta+\eta$. Allow every error satisfying $|\eta|\le\epsilon$ componentwise. The target is the noiseless scalar $a\theta$ under absolute loss.

For the observed transcript, form

$$
F=\{\theta:|\theta-c|\le d,\ |y-X\theta|\le\epsilon\}.
$$

An empty $F$ signals inconsistent assumptions. Otherwise, two linear programs give $L=\min_F a\theta$ and $U=\max_F a\theta$. Both extrema are attained. Each endpoint has an admissible explanation of the same data, taking $\eta=y-X\theta$. Thus any prediction $p$ incurs worst-case error $\max(|p-L|,|p-U|)$. The minimax prediction and tight radius are

$$
p_*=(L+U)/2,\qquad r_*=(U-L)/2.
$$

No rank condition is needed. Equivalently, for any row $b$, linear programming duality gives

$$
\max_F b\theta=\min_w\{wy+(b-wX)c+|w|\epsilon+|b-wX|d\}.
$$

The bound follows by expanding $b\theta=wy-w\eta+(b-wX)\theta$. The two endpoints can use different minimizing rows.

When $w=aX^\dagger$ satisfies $wX=a$, least squares predicts $wy$ with uniform error bound $|w|\epsilon$. This allows error signs that the transcript and box may jointly exclude.

For example, measure one coefficient $\theta\in[1,3]$ twice with unit regressors, readings $2.2,3.8$ and unit error bounds. For $a=1$,

$$
F=[1,3]\cap[1.2,3.2]\cap[2.8,4.8]=[2.8,3].
$$

Least squares predicts $3$ with uniform bound $1$ and conditional worst-case error $0.2$. Predicting $2.9$ reduces the tight radius to $0.1$.
