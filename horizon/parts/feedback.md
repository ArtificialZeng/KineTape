# One-sided feedback: exact window width

Number cars from 1 (front) to 64. Fix the initial scene, boundary inputs and any exogenous noise. Let the first local response be `x_j^0 = f_j(d_j)`. Each of the next `h` synchronous updates reads only car `j` and its leader `j−1` at the preceding layer, plus `d_j`. The front car has no leader. Test edge `(i,i+1)` using only the two cars’ histories through layer `h`.

**Bound.** The smallest universally sufficient single consecutive window for the edge’s first unsafe sample (including “never”) is

`[max(1,i−h), i+1]`, of width `min(i+1,h+2)`.

The worst edge requires `min(64,h+2)` cars. Indeed, induction on `r` places the inputs of `x_j^r` in `[max(1,j−r),j]`: a synchronous update extends the left endpoint by at most one. Taking the union over both histories gives the stated interval. Taking the earliest unsafe sample adds no inputs. Depth counts leader transmissions **after** local decision injection; if the first of `T` ticks only injects decisions, use `h=T−1`.

**Sharpness.** Let `L=min(h,i−1)`, `s=i−L`. Start at common speed `V>(h+1)b`, with `b>0`. Over a tick of duration `τ`, interpolate speed linearly between endpoints and integrate for distance. In tick 0, brake to `V−b` for delay 0 or coast at `V` for delay 1. Subsequently use the scalar braking rule

`v_j^{r+1} = min(v_j^r, v_{j−1}^r) − b`

(front: subtract `b` only). Start edge `i` at clearance `τb/4` above the unsafe threshold; give other edges ample clearance.

All delay 1 gives constant gaps. Switch only `s` to delay 0. The extra speed deficit `b` advances one car per update, first reaching `i` at tick `L`, not yet `i+1`. That tick closes `τb/2`, giving the first unsafe endpoint. Now switch `i+1` to delay 0 too: it stays at least as slow as `i`, preventing the hit. Both extreme inputs are essential, forcing the entire span in one consecutive window.

**Limit.** This is causal support, not statistical identification. Window laws determine individual edge risks, not generally their union probability without joint information. Evaluate uncensored pre-contact edge predicates; deciding whether another edge stopped the fleet earlier is global.
