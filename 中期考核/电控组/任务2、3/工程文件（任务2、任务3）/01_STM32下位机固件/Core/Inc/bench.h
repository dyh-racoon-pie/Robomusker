#ifndef EC_BENCH_H
#define EC_BENCH_H

#include <stdint.h>

#define BENCH_BANNER "BOOT EC_Bench v1 115200 8N1\r\n"
#define BENCH_REPLY_SIZE 112u

typedef struct {
    uint32_t good;
    uint32_t errors;
    char line[24];
    uint8_t used;
    uint8_t bad;
} Bench;

/* Zero-initialize Bench. One request per line. Return 1 only for a complete reply. */
int bench_input(Bench *state, uint8_t byte, uint32_t ms,
                int key1, int key2, char reply[BENCH_REPLY_SIZE]);

#endif
