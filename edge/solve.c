/* Hosted command-line test driver. Only dispatch.h is needed on a device. */
#include "dispatch.h"
#include <inttypes.h>
#include <stdio.h>

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    FILE *stream = fopen(argv[1], "rb");
    if (!stream) return 3;
    uint8_t model[KT_BYTES];
    if (fread(model, 1, sizeof model, stream) != sizeof model ||
        fgetc(stream) != EOF || ferror(stream)) { fclose(stream); return 4; }
    fclose(stream);
    for (;;) {
        int32_t goal[KT_CARTS];
        for (unsigned i=0; i<KT_CARTS; ++i) {
            int64_t x;
            int rc = scanf("%" SCNd64, &x);
            if (i == 0 && rc == EOF && !ferror(stdin)) return 0;
            if (rc != 1 || x < INT32_MIN || x > INT32_MAX) return 5;
            goal[i] = (int32_t)x;
        }
        kt_plan plan = kt_dispatch(model, goal);
        printf("%016" PRIx64 " %" PRIu64 "\n",plan.slow_mask,plan.loss);
    }
}
