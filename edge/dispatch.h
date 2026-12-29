#ifndef KINETAPE_DISPATCH_H
#define KINETAPE_DISPATCH_H
#include <stdint.h>

#define KT_CARTS 64
#define KT_BYTES 4016
/* A row stores signed forward displacement and nonnegative spacing loss.
 * Both are little-endian 32-bit integers in the verified platoon export. */
typedef struct { uint64_t loss, slow_mask; } kt_plan;

static uint32_t kt_word(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Trusted fixed table, 64 new forward-displacement targets in micrometers.
 * No allocator, libc call, floating point or external simulator. The least
 * significant bit is the leading cart. Equal scores prefer the lower mask. */
static kt_plan kt_dispatch(const uint8_t model[KT_BYTES],
                           const int32_t goals[KT_CARTS]) {
    kt_plan cells[2][4];
    kt_plan *cur = cells[0], *next = cells[1];
    cur[0].loss = 0;
    cur[0].slow_mask = 0;
    unsigned offset = 0;
    uint64_t bit = 1;
    for (unsigned i = 0; i < KT_CARTS; ++i) {
        unsigned count = i == 0 ? 1 : (i == 1 ? 2 : 4);
        for (unsigned z = 0; z < 4; ++z) {
            next[z].loss = UINT64_MAX;
            next[z].slow_mask = 0;
        }
        for (unsigned prev = 0; prev < count; ++prev) {
            for (unsigned slow = 0; slow < 2; ++slow) {
                unsigned key = prev + count * slow;
                const uint8_t *p = model + 8 * (offset + key);
                uint32_t u = kt_word(p);
                int64_t advance = (int64_t)u;
                if (u > INT32_MAX) advance -= INT64_C(4294967296);
                int64_t delta = advance - (int64_t)goals[i];
                uint64_t v = cur[prev].loss + kt_word(p+4) +
                             12 * (uint64_t)(delta < 0 ? -delta : delta);
                uint64_t mask = cur[prev].slow_mask | (slow ? bit : 0);
                unsigned child = i < 2 ? key : key >> 1;
                kt_plan *slot = next + child;
                if (v < slot->loss || (v == slot->loss && mask < slot->slow_mask)) {
                    slot->loss = v;
                    slot->slow_mask = mask;
                }
            }
        }
        kt_plan *temp = cur;
        cur = next;
        next = temp;
        offset += 2 * count;
        bit <<= 1;
    }
    kt_plan best = cur[0];
    for (unsigned i = 1; i < 4; ++i) {
        if (cur[i].loss < best.loss ||
            (cur[i].loss == best.loss && cur[i].slow_mask < best.slow_mask))
            best = cur[i];
    }
    return best;
}
#endif
