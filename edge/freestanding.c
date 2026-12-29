#include "dispatch.h"
/* Tiny ABI for targets without an operating system. */
void plan64(const uint8_t *data, const int32_t *goals, uint64_t *out) {
    const kt_plan p=kt_dispatch(data,goals);
    out[0]=p.slow_mask;
    out[1]=p.loss;
}
