# hess-ems

Bare-metal **C11** supervisory **Energy Management System (EMS)** for a LiFePO₄ battery / supercapacitor **Hybrid Energy Storage System (HESS)** targeting **STM32G474RE** (ARM Cortex-M4F @ 170 MHz).

The firmware implements a single-precision **Degradation-Aware Pontryagin's Minimum Principle (DA-PMP)** optimal power-split controller with pluggable co-state estimators—a **4D 16-bit multilinear look-up table (9×31×26×26)** and a **4–64–64–64–1 `tanh` neural network**—paired with zero-`libm` IEEE-754 transcendentals (`fast_math`), binary-search LFP open-circuit voltage modeling, $O(1)$ analytical feasibility pruning with $O(\log N)$ unimodal Hamiltonian minimization, RAM-resident NN weight placement (`.data.nn`), and a portable CRC-16 binary Processor-in-the-Loop (PIL) interface verified live on STM32G474RE hardware against MATLAB reference trajectories on **US06** and **LA92** drive cycles.

---

## System Architecture

```text
┌──────────────────────────────────────────────────────────────────────────────┐
│                      STM32G474RE (Cortex-M4F · 170 MHz)                      │
│                                                                              │
│  ┌─────────────────────── Portable C11 Core (App/) ───────────────────────┐  │
│  │  Zero heap allocation · single-precision float32 · no HAL dependencies │  │
│  │                                                                        │  │
│  │   ┌───────────────────────┐        λ_sc       ┌────────────────────┐   │  │
│  │   │  Co-State Estimator   │──────────────────►│  DA-PMP Optimizer  │   │  │
│  │   │  (Strategy Interface) │                   │  O(1) Feas. Bounds │   │  │
│  │   │  • 4D int16 LUT       │                   │  O(log N) Unimodal │   │  │
│  │   │  • 4-64-64-64-1 NN    │                   │  Hamiltonian Min.  │   │  │
│  │   └───────────┬───────────┘                   └─────────┬──────────┘   │  │
│  │               │                                         │              │  │
│  │               ▼                                         ▼              │  │
│  │   ┌───────────────────────┐                   ┌────────────────────┐   │  │
│  │   │  fast_math (IEEE-754) │                   │  Storage Physics   │   │  │
│  │   │  expf · tanhf · sinhf │                   │  Binary-Search OCV │   │  │
│  │   │  ~1 ULP · zero libm   │                   │  Citardauq Current │   │  │
│  │   └───────────────────────┘                   └────────────────────┘   │  │
│  └───────────────────────────────────┬────────────────────────────────────┘  │
│                                      │ P_bat*, λ_sc, status, DWT cycles      │
│                                      ▼                                       │
│  ┌────────────────────── PIL Server & Benchmark ──────────────────────────┐  │
│  │  CRC-16/CCITT-FALSE · Endian-Safe Framing · DWT->CYCCNT Cycle Timing   │  │
│  └───────────────────────────────────┬────────────────────────────────────┘  │
└──────────────────────────────────────┼───────────────────────────────────────┘
                                       │ ST-Link Virtual COM (LPUART1 · 921600)
                                       ▼
                     Host Tooling (MATLAB · Closed-Loop PIL)
               US06 / LA92 Plant · 32-bit Reference Parity · Profiling
```

---

## On-Target Performance (NUCLEO-G474RE @ 170 MHz)

Measured directly on STM32G474RE silicon using the hardware `DWT->CYCCNT` cycle counter (1 tick = 5.88 ns, interrupts masked, `FLASH_ACR`: 4 wait states, `PRFTEN=1`, `ICEN=1`, `DCEN=1`, ARM GCC 14.3.1 `-O3 -fno-math-errno`). Full logs are archived in [`results/stage7/`](results/stage7/), [`results/phase4/summary.txt`](results/phase4/summary.txt), and [`results/phase5/summary.txt`](results/phase5/summary.txt).

### Per-Piece DWT Benchmark (256 states × 5 passes = 1,280 calls, `0 / 256` decision mismatches)

| Function | Variant 1 — Flash NN | Variant 2 — RAM NN (`.data.nn`) | Execution Time (V2) |
|---|---:|---:|---:|
| `fast_expf` | 79.1 cyc | **79.1 cyc** | 0.47 µs |
| `fast_tanhf` | 100.5 cyc | **100.5 cyc** | 0.59 µs |
| `fast_sinhf` | 55.6 cyc | **55.6 cyc** | 0.33 µs |
| `ocv_cell` | 109.8 cyc | **109.8 cyc** | 0.65 µs |
| `costate_lut_eval` | 381.3 cyc | **381.2 cyc** | 2.24 µs |
| `costate_nn_eval` | 101,630.8 cyc | **81,473.2 cyc** (-19.8%) | 479.3 µs |
| **`pmp_step` (4D LUT)** | 5,524.8 cyc | **5,519.8 cyc** (max 6,030) | **32.5 µs** (max 35.5 µs) |
| **`pmp_step` (MLP NN)** | 106,630.5 cyc | **86,541.4 cyc** (max 86,985) | **509.1 µs** (max 511.7 µs) |

*Moving the 34.8 KB neural-network weights from 4-wait-state Flash (`0x0806856c`) into zero-wait-state SRAM (`0x20004300`) via `.data.nn` saves **20,158 cycles (118.6 µs)** per NN inference at zero extra Flash cost.*

### Memory Footprint & Symbol Audit

| Build | Flash (of 512 KB) | RAM (of 128 KB) | `nn_w2` Section | `make check` (`nm -u`) |
|---|---:|---:|---|---|
| **Variant 1** (Flash NN) | 445,944 B (85.1%) | 15,884 B (12.1%) | `0x0806856c` (Flash `.rodata`) | 0 `double` helpers · 0 `libm` calls |
| **Variant 2** (RAM NN) | 445,968 B (85.1%) | 50,732 B (38.7%) | `0x20004300` (RAM `.data.nn`) | 0 `double` helpers · 0 `libm` calls |

### Live On-Target MATLAB PIL Verification (Variant 2, `COM3 @ 921600`)

- **On-target vector suite ([`results/phase4/summary.txt`](results/phase4/summary.txt)):** **21,295 / 21,295** requests passed with **0 hard failures**, **0 failed frames**, and **9,350 / 9,350 (100.00%) exact optimal decisions** (`ocv` max `2.38e-7 V`, `lut` max `6.38e-8`, `nn` max `9.69e-7`).
- **Closed-loop PIL ([`results/phase5/summary.txt`](results/phase5/summary.txt)):** Double-precision MATLAB plant driven step-by-step by STM32G474RE decisions at 40 °C ambient across **4,674 live steps**:

| Drive Cycle | Co-State | Steps | Decision Parity | Max State Diff | $J_{\text{run}}$ (Board / Ref) | Mean / Max Step Time | CPU Load (1 Hz) |
|---|---|---:|---:|---:|---:|---:|---:|
| **US06** | 4D LUT | 601 | **100.00%** | `0` | 10.8233 / 10.8233 | 32.85 / 33.91 µs | 0.0034% |
| **US06** | MLP NN | 601 | **100.00%** | `0` | 10.8244 / 10.8244 | 509.30 / 510.80 µs | 0.0511% |
| **LA92** | 4D LUT | 1,736 | **100.00%** | `0` | 4.7760 / 4.7760 | 33.03 / 33.98 µs | 0.0034% |
| **LA92** | MLP NN | 1,736 | **100.00%** | `0` | 4.7680 / 4.7680 | 509.79 / 511.04 µs | 0.0511% |

---

## Verified Engineering Highlights

| Area | Verification Result |
|---|---|
| **Compiler & sanitizer rigor** | Hardware-independent C11 (`firmware/App/`), warning-clean under `-std=c11 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion`, **10 Unity host test suites (27 tests)** running under **ASan + UBSan** (`-fsanitize=address,undefined`); documented in [`docs/coding_style.md`](docs/coding_style.md) |
| **Zero-`libm` IEEE-754 math** | `fast_expf` (`1.19e-7` max rel err on `[-86.5, 87.5]`), `fast_tanhf` (`5.96e-8` max abs err on `[-15, 15]`), and `fast_sinhf` (`1.59e-7` max rel err on `[-10, 10]` with small-`|x|` cancellation guard) — verified **0 `libm` calls** across all 13 ARM `App/` objects (`sqrtf` lowers to hardware `vsqrt.f32`) |
| **OCV, physics & co-states** | Binary-search LFP `ocv_cell` (2,013 vectors), zero-`floorf` 4D multilinear `costate_lut` (6,916 vectors), 4-way unrolled `costate_nn` (3,016 vectors), and Citardauq Thevenin `model` with 1 s plant step |
| **$O(\log N)$ DA-PMP optimizer** | $O(1)$ analytical feasibility pruning + $O(\log N)$ unimodal binary slope search (~11 vs. 101 evaluations) + $O(1)$ tie-exact fallback: **9,350 / 9,350 (100.00%) exact decisions** and **0 fast-vs-exhaustive mismatches** |
| **HAL-free binary PIL stack** | Endian-safe `pil_protocol` (bitwise CRC-16/CCITT-FALSE check value `0x29B1`) and dependency-injected `pil_server` 100% unit-tested on PC and verified over `LPUART1` at 921,600 baud |

---

## Development Roadmap

Developed and verified in tagged incremental milestones:

| Stage | Tag | Scope | Status |
|---|---|---|---|
| **0** | `stage-0` | Repo layout, C11 coding/doc style guide, MATLAB reference assets, Unity + ASan/UBSan harness | Verified |
| **1** | `stage-1` | `fast_math`: `minf`/`maxf`/`clampf`, Cody–Waite IEEE-754 `fast_expf`, `fast_tanhf`, `fast_sinhf` | Verified |
| **2** | `stage-2` | Binary-search LFP `ocv` (2,013 vectors) and `model` (forward/inverse converter & Citardauq Thevenin physics, 1 s plant step) | Verified |
| **3** | `stage-3` | Pluggable `costate` strategy interface, zero-`floorf` 4D `costate_lut` (6,916 vectors), 4-way unrolled `costate_nn` (3,016 vectors) | Verified |
| **4** | `stage-4` | DA-PMP optimizer (`pmp`): hoisted exhaustive solver + $O(1)$ feasibility pruning & $O(\log N)$ unimodal search (9,350 vectors) | Verified |
| **5** | `stage-5` | Pure-C closed-loop `US06` & `LA92` verification matching MATLAB $J_{\text{run}}$ on 100% of 4,674 steps | Verified |
| **6** | `stage-6` | Endian-safe binary PIL protocol (`pil_protocol`) and HAL-free `pil_server` (100% host unit-tested) | Verified |
| **7** | `stage-7` | STM32G474RE CubeMX project, thin `main.c`, RAM `.data.nn` weight placement, DWT cycle benchmark & automated `nm` symbol guard | Verified |
| **8** | `stage-8` | On-target 21,295-vector PIL suite (`phase4_check`) and live closed-loop US06 & LA92 PIL (`phase5_pil`) on NUCLEO-G474RE | Verified |

---

## Building & Testing

### Host Unit Tests (Unity + ASan/UBSan, 10 suites / 27 tests)

Requires `gcc` and `make` (Linux, WSL, or MSYS2/MinGW):

```bash
make -C test test
```

All application and test sources compile with:

```text
-std=c11 -O2 -g -Wall -Wextra -Werror -Wpedantic -Wshadow \
-Wdouble-promotion -Wfloat-conversion -fsanitize=address,undefined
```

### Target Firmware (STM32G474RE)

Requires `arm-none-eabi-gcc` and `make` (e.g. bundled with STM32CubeIDE):

```bash
# Build default Variant 2 (RAM-resident NN weights via .data.nn) and run symbol audit
make -C firmware VARIANT=2

# Build Variant 1 (Flash-resident NN weights for comparison)
make -C firmware VARIANT=1

# Build, flash, and capture both variants + clock check on NUCLEO-G474RE (Git Bash)
bash firmware/run_bench.sh
```

### On-Target MATLAB PIL Verification

With Variant 2 flashed on `COM3` (921,600 baud), run from `host/` in MATLAB:

```matlab
phase1_check   % Offline MATLAB double & 32-bit reference trajectories
phase4_check   % All 21,295 unit-test vectors executed live on STM32G474RE
phase5_pil     % Live closed-loop US06 & LA92 PIL (plant in MATLAB, EMS on MCU)
```

---

## Repository Layout

```text
.
├── docs/
│   └── coding_style.md          # C11 rules, naming conventions, and Doxygen templates
├── firmware/
│   ├── App/                     # Portable, hardware-independent C11 modules
│   │   ├── bench/               # On-target DWT cycle benchmark & build info reporter
│   │   ├── common/              # fast_math (min/max/clamp, IEEE-754 expf/tanhf/sinhf)
│   │   ├── costate/             # Co-state strategy interface, 4D LUT & 4-way unrolled MLP
│   │   ├── ems/                 # DA-PMP optimizer (pmp) with O(1) bounds & O(log N) search
│   │   ├── generated/           # Auto-exported params, LUT, NN weights & bench states
│   │   ├── model/               # Binary-search LFP OCV & forward/inverse battery/SC physics
│   │   └── pil/                 # Bitwise CRC-16 framing (pil_protocol) & HAL-free pil_server
│   ├── Core/                    # STM32CubeMX startup, 170 MHz clock, LPUART1 & thin main.c
│   ├── Drivers/                 # STM32G4 HAL & CMSIS headers/drivers
│   ├── Makefile                 # Cortex-M4F build (Variant 1/2), size report & nm guard
│   ├── run_bench.sh             # Automated build, flash, DWT benchmark & clock script
│   └── firmware.ioc             # STM32CubeMX configuration (NUCLEO-G474RE)
├── host/                        # MATLAB plant models, drive cycles, exporters & PIL scripts
├── results/                     # Archived Stage 7 benchmarks & Stage 8 PIL summaries
└── test/                        # Unity harness, 10 host/closed-loop suites & reference vectors
```

---

## License

Original application firmware, tests, documentation, and host tools are licensed under the [MIT License](LICENSE).

Third-party components retain their respective licenses:
- ThrowTheSwitch Unity (`test/unity/`): MIT License
- STMicroelectronics STM32G4 HAL & CMSIS (`firmware/Drivers/`): BSD-3-Clause / Apache-2.0
