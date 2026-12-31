# Balancing two-column bands

Use zero-based rows and columns, unit pitch, and center coordinate $h=(L-1)/2$. Compare assignments separately on each moving side; identical held contributions cancel. For each label $p$, form

$$v_p=\sum_{i:\ell_i=p}(1,c_i-h,r_i-h).$$

For actual height profiles $f_p(t)$ the exact test is $\sum_p f_p(t)\Delta v_p=0$ throughout the stroke. Thus preserving each label’s count and two coordinate sums suffices, and is necessary for profile-independent matching or linearly independent profiles. Smooth monotonicity alone does not imply independence.

More explicitly, suppose each four-row tile of each band uses a permutation in each column. Counts and horizontal moments are then fixed. Write $u_{T,d}(p)$ for the row offset of label $p$ in tile $T$, column $d=0,1$. Precisely the permutations preserving $\sum_{T,d}u_{T,d}(p)$ for every $p$ guarantee balance. For local contrast require $u_{T,0}(p)\ne u_{T,1}(p)$ and forbid offset 3 followed by 0 for the same label down a column. These exhaust moving adjacencies because bands are separated.

**Keeping the proposed good schedule.** Strings run top to bottom. Good columns `0123 | 2301` give paired offset sums $(2,4,2,4)$, versus $(0,2,4,6)$ for identical `0123` columns. The original comparison therefore generally misses the vertical moment.

For $L\ge8$, write $L=8a+12b$ with $a\ge0$ and $b\in\{0,1\}$ (choose $b$ by parity of $L/4$). In both poor columns concatenate $a$ copies of `0123 2301` then $b$ copies of `0231 0123 2310`. Summing offsets within one column gives $(2,4,2,4)$ and $(3,6,3,6)$ per respective block. Doubling matches two and three good tiles respectively. Every horizontal pair coincides; vertical neighbors still differ.

**At $L=4$**, counts and horizontal moments force column permutations. Matching the proposed good schedule forces the two sum-2 labels into the top row and the two sum-4 labels into the bottom row, fixing their other rows at 2 and 1 respectively. No repeated neighbor is possible. Conversely, identical poor columns force a top-row tie in any match (offset sum zero). Instead use good `0123 | 2310` and poor `0231 | 1230`: both yield $(3,3,2,4)$, with horizontal ties only in the poor middle rows.
