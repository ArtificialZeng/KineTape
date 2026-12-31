# Isolated gates: prediction versus repair

Let $m\ge3$, $X_i=1$ mean active, and $P(X_i=1)=p$. Probes reveal bits of **one fixed draw** without changing it. After at most $b$ free probes, force one bit (observed or not) to zero, leaving all others unchanged. Reward is one iff all resulting bits are zero.

## Two causal generators

Draw a hidden mode: all zero, all one, or a uniformly located singleton, with respective masses

$$z=1-p-(m-1)q/m,\qquad a=p-q/m,\qquad q.$$

Use $q=0$ for the common shock C and $q=Q=\min\{mp,m(1-p)/(m-1)\}$ for the dispersed law D. Three states suffice with public gate index $i=1,\ldots,m$: constant states emit their bit forever; singleton-pending emits one with probability $1/(m-i+1)$ and then enters constant-zero, otherwise emits zero and stays pending. Fix the random tape before querying; repair masks the output, not the state transition.

Every gate has marginal $a+q/m=p$, hence every stipulated window agrees in law. The union bound and containment give

$$\max(0,1-mp)\le P(\text{safe})\le1-p.$$

D and C attain the respective endpoints. The largest gap occurs at $p=1/m$: D always has exactly one active gate; C is safe with probability $1-1/m$.

## Bayes control

Probe distinct gates until a hit or $r=\min(b,m-1)$ misses. Repair the hit, otherwise any unprobed gate. All-zero draws always win; all-one draws never win. On singleton draws, fix policy randomness. Only locations probed on the all-miss path or guessed at its end can win: at most $\min(b+1,m)=r+1$ locations. Thus the policy attains

$$V_q(b)=z+q(r+1)/m=1-p-q(m-2-r)/m.$$

At $p=1/m$, $V_C=1-1/m$ and $V_D=(r+1)/m$. With prior weight $w$ on D, both revealed-law and hidden-law optima equal $V_{wQ}(b)$ because the same policy maximizes both. **Law revelation adds zero control value**; probing adds $wQr/m$ over blind repair.

## Identification is different

One probe conveys no law information. For $s=\min(b,m)\ge2$ distinct probes, mixed strings certify D. Under C the probabilities of constant strings (zeros, ones) are $(1-p,p)$; under D they are $(1-p-Q(s-1)/m,p-Q/m)$. Choose the larger prior-weighted likelihood per string. With equal priors, optimal identification accuracy is $(1+sQ/m)/2$ by summing the larger likelihoods. Exchangeability makes adaptive ordering immaterial. These values concern the specified generators, not arbitrary couplings with the same marginals.
