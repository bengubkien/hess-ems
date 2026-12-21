# C11 Coding & Documentation Style Guide

Short, practical rules for all hand-written C code in `hess-ems` (`firmware/App/` and `test/`).
Generated files in `firmware/App/generated/` and vendored libraries (`test/unity/`, `firmware/Drivers/`) are excluded.

---

## 1. Core C11 & Embedded Rules

- **Standard & warnings:** Strictly portable C11 (`-std=c11 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion`). Host tests run under `-fsanitize=address,undefined`.
- **Single-precision only:** Always use `float` with explicit `f` suffixes (`0.5f`, `1.0f`) and single-precision math functions (`sqrtf`, `fabsf`). Never trigger implicit `double` promotion.
- **Zero dynamic allocation:** No `malloc`, `calloc`, `realloc`, or `free` in `firmware/App/`. All state is caller-owned or statically allocated.
- **Fixed-width integers:** Use `<stdint.h>` (`int32_t`, `uint16_t`, `uint8_t`) for wire formats, bitfields, counters, and hardware registers; `size_t` for sizes and byte lengths.
- **Encapsulation & `const`-correctness:** Mark all file-private helpers and globals `static`. Pass read-only pointers as `const T *`.
- **Strict aliasing:** Never reinterpret float/int bits via pointer casts (`*(uint32_t *)&x`); use `memcpy` into a local variable (GCC compiles it to a single register move).
- **Layout checks:** Guard wire-protocol and ABI assumptions with `_Static_assert`.
- **Formatting:** Run `clang-format` using the root `.clang-format` (4-space indent, 100-col limit, Linux braces).
- **Small files:** Keep modules focused (~40–150 lines). Split responsibilities instead of stacking `#ifdef` modes.

---

## 2. Naming Conventions

| Kind | Convention | Example |
|---|---|---|
| Public functions & types | `<module>_<name>` / `<name>_t` | `fast_expf`, `ocv_cell`, `pmp_in_t` |
| Private (`static`) symbols | Short, descriptive `snake_case` | `eval_candidate`, `pack_u16_le` |
| Macros & enum constants | `UPPER_SNAKE` (prefix when scoped) | `N_CAND`, `LUT_SIZE`, `PIL_ERR_CRC` |
| Struct fields with units | Include unit suffix when helpful | `p_req_w`, `temp_c`, `f_kw` |
| Include guards | `<FILENAME_H>` | `#ifndef FAST_MATH_H` |

---

## 3. Commenting Rules

1. **Contracts in `.h`, rationale in `.c`:**
   - Every public function, type, and struct field in `.h` documents **units** (`[V]`, `[W]`, `[A]`, `[degC]`, `[-]`), valid input domains, and accuracy/error bounds.
   - Short `static inline` helpers in `.h` only need a 1-line `/** @brief ... */` comment; private `static` helpers in `.c` only need plain `/* ... */` comments when non-obvious.
   - Inside `.c`, comment **why** (numerical stability choices, complexity invariants, hardware quirks) — never narrate obvious C syntax.
2. **No heavy ASCII boxes or Git-duplicated boilerplate:** Skip `@author`, `@date`, `@version`, and right-walled ASCII borders that drift on edits. Use lightweight Doxygen blocks (`/** ... */`) and single-line 80-column section dividers.

---

## 4. File Templates

### Header (`.h`)

```c
/**
 * @file   fast_math.h
 * @brief  Single-precision math primitives and fast IEEE-754 transcendentals.
 *
 * Pure C11, zero dynamic allocation, no hardware/HAL dependencies.
 */
#ifndef FAST_MATH_H
#define FAST_MATH_H

/* ---- Public API ---------------------------------------------------------- */

/** @brief Clamp x to [lo, hi] (requires lo <= hi). */
static inline float fast_clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/**
 * @brief  Fast single-precision exponential approximation.
 *
 * @param  x  Exponent input (finite; saturates cleanly outside [-87, 88]).
 * @return    Approximate exp(x), max relative error <= 2e-7 on [-87, 88].
 */
float fast_expf(float x);

#endif /* FAST_MATH_H */
```

### Source (`.c`)

```c
/**
 * @file   fast_math.c
 * @brief  Implementation of fast single-precision math helpers.
 */
#include "fast_math.h"

/* ---- Private constants --------------------------------------------------- */

/* ---- Private helpers ----------------------------------------------------- */

/* ---- Public functions ---------------------------------------------------- */
```

### Unit Test (`test/test_<module>.c`)

```c
/**
 * @file   test_fast_math.c
 * @brief  Unity tests for fast_math against libm and edge cases.
 */
#include "fast_math.h"
#include "unity.h"
```
