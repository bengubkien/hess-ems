/**
 * @file   vec_io.h
 * @brief  Binary test-vector loader and bit-exact float comparison helpers.
 */
#ifndef VEC_IO_H
#define VEC_IO_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/**
 * @brief  Load a flat binary test-vector file into heap memory.
 *
 * Fails the active Unity test if the file is missing, empty, or not an exact
 * multiple of @p rec_size. The caller must free @p *out.
 *
 * @param  path      Path to the .bin file (relative to test/).
 * @param  rec_size  Size of one record in bytes.
 * @param  out       Receives pointer to allocated record buffer.
 * @return           Number of records loaded.
 */
size_t vec_load(const char *path, size_t rec_size, void **out);

/** @brief True when a and b have identical IEEE-754 binary32 bit patterns. */
static inline int vec_bit_equal(float a, float b)
{
    uint32_t ua;
    uint32_t ub;

    memcpy(&ua, &a, sizeof ua);
    memcpy(&ub, &b, sizeof ub);
    return ua == ub;
}

#endif /* VEC_IO_H */
