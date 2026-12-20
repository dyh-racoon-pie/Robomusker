#include "bench.h"
#include <stdio.h>
#include <string.h>

/* The parser is independent of HAL, so its exact source also runs on the PC. */
int bench_input(Bench *b, uint8_t c, uint32_t ms,
                int key1, int key2, char reply[BENCH_REPLY_SIZE])
{
    if (c != '\r' && c != '\n') {
        if (c < 32 || c > 126 || b->used >= sizeof b->line - 1u) {
            b->bad = 1;
        } else if (!b->bad) {
            b->line[b->used++] = (char)c;
        }
        return 0;
    }
    if (!b->bad && !b->used) return 0;   /* empty lines, including LF after CR */
    b->line[b->used] = '\0';
    if (b->bad) {
        ++b->errors;
        strcpy(reply, "ERR FORMAT\r\n");
    } else if (strcmp(b->line, "PING") == 0) {
        ++b->good;
        snprintf(reply, BENCH_REPLY_SIZE, "PONG %lu\r\n", (unsigned long)b->good);
    } else if (strcmp(b->line, "STATUS") == 0) {
        ++b->good;
        snprintf(reply, BENCH_REPLY_SIZE,
                 "STATUS ms=%lu KEY1=%d KEY2=%d ok=%lu err=%lu\r\n",
                 (unsigned long)ms, key1 != 0, key2 != 0,
                 (unsigned long)b->good, (unsigned long)b->errors);
    } else {
        ++b->errors;
        strcpy(reply, "ERR COMMAND\r\n");
    }
    b->used = b->bad = 0;
    return 1;
}
