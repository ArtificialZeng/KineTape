//! Exact max-sum elimination in ascending switch order.
//!
//! A bucket contains the factors whose lowest remaining bit is its pivot.
//! Eliminating that bit produces a message on the higher bits and a decision
//! table for reconstructing a maximizing mask in reverse order.

use crate::{Program, Result};
use std::collections::BTreeMap;

#[derive(Default)]
struct Bucket {
    rows: Vec<(u64, u64, i128)>,
    messages: Vec<(u64, Vec<i128>)>,
}

// Compress a subset to a table index, preserving least-to-most significant
// bit order. This also works for non-contiguous scopes and bit 63 on Wasm32.
fn pack(x: u64, mut scope: u64) -> usize {
    let mut index = 0;
    let mut pos = 0;
    while scope != 0 {
        let bit = scope & scope.wrapping_neg();
        if x & bit != 0 {
            index |= 1usize << pos;
        }
        pos += 1;
        scope ^= bit;
    }
    index
}

// Broadcast a sparse reward row or one message entry across its free bits.
fn add(scores: &mut [i128], fixed: usize, free: usize, value: i128) {
    let mut subset = free;
    loop {
        scores[fixed | subset] += value;
        if subset == 0 {
            break;
        }
        subset = (subset - 1) & free;
    }
}

/// Return the smallest maximizing mask, its score and the widest bucket
/// including its pivot. Width is measured after aggregating duplicate rows
/// and dropping zero coefficients. A constant objective can have width zero.
/// Memory is exponential in width. Supply a small max_width on constrained
/// targets. A width error is specific to this fixed elimination order.
pub fn optimize(p: &Program, max_width: u32) -> Result<(u64, i128, u32)> {
    if p.k > 64 {
        return Err("expected at most 64 switches".into());
    }

    let mut total = 0i128;
    let mut rows = BTreeMap::<(u64, u64), i128>::new();
    for &crate::Row(care, on, value) in p.rewards.iter().flatten().flatten() {
        if on & !care != 0 || (p.k < 64 && care >> p.k != 0) {
            return Err("invalid reward mask".into());
        }
        if care == 0 {
            total += i128::from(value);
        } else if value != 0 {
            *rows.entry((care, on)).or_default() += i128::from(value);
        }
    }

    let mut buckets: Vec<Bucket> = (0..p.k).map(|_| Bucket::default()).collect();
    for ((care, on), value) in rows {
        if value != 0 {
            buckets[care.trailing_zeros() as usize]
                .rows
                .push((care, on, value));
        }
    }

    let mut peak = 0;
    let mut decisions = Vec::new();
    for i in 0..p.k {
        let bucket = std::mem::take(&mut buckets[i]);
        let mut scope = 0;
        for &(care, _, _) in &bucket.rows {
            scope |= care;
        }
        for &(care, _) in &bucket.messages {
            scope |= care;
        }
        if scope == 0 {
            continue;
        }
        let width = scope.count_ones();
        if width > max_width {
            return Err(format!(
                "bucket {i} width {width} exceeds max_width={max_width}"
            ));
        }
        peak = peak.max(width);
        let size = 1usize
            .checked_shl(width)
            .ok_or("bucket exceeds index width")?;
        let mut scores = Vec::new();
        scores
            .try_reserve_exact(size)
            .map_err(|_| "bucket allocation failed")?;
        scores.resize(size, 0i128);
        for (care, on, value) in bucket.rows {
            add(
                &mut scores,
                pack(on, scope),
                pack(scope ^ care, scope),
                value,
            );
        }
        for (care, message) in bucket.messages {
            let fixed_bits = pack(care, scope);
            let free = (size - 1) ^ fixed_bits;
            let mut fixed = 0usize;
            for value in message {
                add(&mut scores, fixed, free, value);
                // Next subset of fixed_bits in increasing numeric order.
                fixed = fixed.wrapping_sub(fixed_bits) & fixed_bits;
            }
        }

        // The pivot is the lowest bit, so adjacent entries differ only
        // there. Reuse the first half of the score buffer for the message.
        let bit = 1u64 << i;
        let rest = scope ^ bit;
        let mut take = Vec::new();
        take.try_reserve_exact(size / 2)
            .map_err(|_| "decision allocation failed")?;
        for j in 0..size / 2 {
            let low = scores[2 * j];
            let high = scores[2 * j + 1];
            take.push(high > low);
            scores[j] = low.max(high);
        }
        decisions.push((bit, rest, take));
        scores.truncate(size / 2);
        if scores.iter().all(|s| *s == scores[0]) {
            total += scores[0];
        } else {
            buckets[rest.trailing_zeros() as usize]
                .messages
                .push((rest, scores));
        }
    }
    let mut mask = 0;
    for (bit, rest, take) in decisions.into_iter().rev() {
        if take[pack(mask, rest)] {
            mask |= bit;
        }
    }
    Ok((mask, total, peak))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Row;

    fn game(k: usize, terms: Vec<Row<i64>>) -> Program {
        Program {
            k,
            frames: vec![],
            rewards: vec![vec![terms]],
            stats: Default::default(),
        }
    }

    #[test]
    fn constants_and_wide_scores() {
        let p = game(0, vec![Row(0, 0, i64::MIN), Row(0, 0, -1)]);
        assert_eq!(optimize(&p, 0).unwrap(), (0, i128::from(i64::MIN) - 1, 0));
        let p = game(64, vec![Row(1, 1, i64::MAX), Row(1, 1, i64::MAX)]);
        assert_eq!(optimize(&p, 1).unwrap(), (1, 2 * i128::from(i64::MAX), 1));
    }

    #[test]
    fn chain_of_64_switches() {
        let mut terms = vec![Row(1, 1, 2)];
        for i in 0..63 {
            terms.push(Row(3 << i, 1 << i, 1));
            terms.push(Row(3 << i, 2 << i, 1));
        }
        let p = game(64, terms);
        assert_eq!(optimize(&p, 2).unwrap(), (0x5555555555555555, 65, 2));
    }

    #[test]
    fn separated_bits_and_multiple_messages() {
        let top = 1 << 63;
        let mid = 1 << 17;
        let p = game(
            64,
            vec![
                Row(1 | top, 1, 3),
                Row(2 | top, 2 | top, 9),
                Row(mid | top, mid | top, 6),
                Row(2 | mid, mid, 2),
                Row(2 | mid, 2 | mid, 4),
            ],
        );
        assert_eq!(optimize(&p, 3).unwrap(), (top | mid | 2, 19, 3));
    }

    #[test]
    fn invalid_masks_and_excessive_width() {
        assert!(optimize(&game(65, vec![]), 1).is_err());
        assert!(optimize(&game(2, vec![Row(1, 2, 5)]), 2).is_err());
        assert!(optimize(&game(2, vec![Row(4, 0, 5)]), 2).is_err());
        assert!(optimize(&game(64, vec![Row(u64::MAX, 0, 5)]), 64).is_err());
        let p = game(4, vec![Row(3, 1, 1), Row(5, 1, 2), Row(9, 1, 3)]);
        assert!(optimize(&p, 3).unwrap_err().contains("width 4"));
        assert_eq!(optimize(&p, 4).unwrap(), (1, 6, 4));
    }

    #[test]
    fn exhaustive_small_instances() {
        let mut rng = 7919u64;
        let mut next = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            rng
        };
        for k in 0..=9 {
            for _ in 0..24 {
                let n = 1u64 << k;
                let mut terms = Vec::new();
                for _ in 0..40 {
                    let care = next() & (n - 1);
                    terms.push(Row(care, next() & care, (next() % 17) as i64 - 8));
                }
                let p = game(k, terms);
                let best = (0..n).max_by_key(|&x| (p.score(x), !x)).unwrap();
                let (mask, score, width) = optimize(&p, k as u32).unwrap();
                assert_eq!((mask, score), (best, p.score(best)));
                assert!(width <= k as u32);
            }
        }
    }
}
