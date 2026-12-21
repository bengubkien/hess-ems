/**
 * @file   vec_io.c
 * @brief  Implementation of binary test-vector loader for host Unity tests.
 */
#include "vec_io.h"
#include "unity.h"
#include <stdio.h>
#include <stdlib.h>

size_t vec_load(const char *path, size_t rec_size, void **out)
{
    char msg[256];
    FILE *f = fopen(path, "rb");

    if (f == NULL) {
        snprintf(msg, sizeof msg, "Cannot open %s (run from test/)", path);
        TEST_FAIL_MESSAGE(msg);
    }

    fseek(f, 0, SEEK_END);
    const long size = ftell(f);
    fseek(f, 0, SEEK_SET);

    if (size <= 0 || ((size_t)size % rec_size) != 0u) {
        fclose(f);
        snprintf(msg, sizeof msg, "%s is %ld bytes, not a multiple of %zu-byte record", path, size,
                 rec_size);
        TEST_FAIL_MESSAGE(msg);
    }

    void *buf = malloc((size_t)size);
    if (buf == NULL) {
        fclose(f);
        TEST_FAIL_MESSAGE("Out of memory loading test vectors");
    }

    const size_t got = fread(buf, 1, (size_t)size, f);
    fclose(f);
    if (got != (size_t)size) {
        free(buf);
        snprintf(msg, sizeof msg, "Short read on %s: %zu of %ld bytes", path, got, size);
        TEST_FAIL_MESSAGE(msg);
    }

    *out = buf;
    return (size_t)size / rec_size;
}
