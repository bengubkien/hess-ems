# hess-ems

Bare-metal **C11** supervisory **Energy Management System (EMS)** for a LiFePO₄ battery / supercapacitor **Hybrid Energy Storage System (HESS)** targeting **STM32G474RE** (ARM Cortex-M4F @ 170 MHz).

The firmware implements a single-precision **Degradation-Aware Pontryagin's Minimum Principle (DA-PMP)** optimal power-split controller with pluggable co-state estimators—a **4D 16-bit multilinear look-up table (9×31×26×26)** and a **4–64–64–64–1 `tanh` neural network**—paired with zero-`libm` IEEE-754 transcendentals (`fast_math`), binary-search LFP open-circuit voltage modeling, $O(1)$ analytical feasibility pruning with $O(\log N)$ unimodal Hamiltonian minimization, and a portable CRC-16 binary Processor-in-the-Loop (PIL) interface verified against MATLAB reference trajectories on **US06** and **LA92** drive cycles.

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

## Verified Highlights

| Milestone | Verification Result |
|---|---|
| **Compiler & sanitizer rigor** | Hardware-independent C11 (`firmware/App/`), warning-clean under `-std=c11 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion`, **10 Unity host test suites (27 tests)** running under **ASan + UBSan** (`-fsanitize=address,undefined`); documented in [`docs/coding_style.md`](docs/coding_style.md) |
| **Zero-`libm` IEEE-754 math** | `fast_expf` (`1.19e-7` max rel err on `[-86.5, 87.5]`), `fast_tanhf` (`5.96e-8` max abs err on `[-15, 15]`), and `fast_sinhf` (`1.59e-7` max rel err on `[-10, 10]` with small-`|x|` cancellation guard) — verified **0 external symbols** in `fast_math.o`, `costate_lut.o`, and `costate_nn.o`, and only hardware `sqrtf` in `pmp.o` (`nm -u`) |
| **OCV, physics & co-states** | Binary-search LFP `ocv_cell`: **2,013 / 2,013 bit-exact (`0 V` err)**; 4D multilinear `costate_lut`: **6,916 / 6,916 bit-exact (`0` err)**; 4-way unrolled `costate_nn` with `fast_tanhf`/`fast_sinhf`: **3,016 / 3,016 PASS** (`9.69e-7` max err/peak); `model` Citardauq root & 1 s plant step verified against MATLAB `storage_physics` |
| **$O(\log N)$ DA-PMP optimizer** | $O(1)$ analytical feasibility pruning + $O(\log N)$ unimodal binary slope search (~11 vs. 101 evaluations) + $O(1)$ tie-exact fallback: **9,350 / 9,350 (100.00%) exact decisions** across US06, LA92, random & edge vectors, **0 fast-vs-exhaustive mismatches** |
| **Pure-C closed-loop parity** | Native float32 `pmp_step` + `plant_step` matches MATLAB double-precision closed-loop trajectories on **4,674 / 4,674 (100.00%) steps**: US06 LUT (`J_run = 10.8233`), US06 NN (`10.8244`), LA92 LUT (`4.7761` vs `4.7760`), LA92 NN (`4.7680`), max state drift `1.18e-4` |
| **HAL-free binary PIL stack** | Endian-safe `pil_protocol` (bitwise CRC-16/CCITT-FALSE verified `0x29B1`) and callback-injected `pil_server` 100% unit-tested on PC across `INFO`/`OCV`/`LUT`/`NN`/`STEP+H[101]`, all 5 error codes, and timeouts |

---

## Development Roadmap

Developed and verified in tagged incremental milestones:

| Stage | Tag | Scope | Status |
|---|---|---|---|
| **0** | `stage-0` | Repo layout, C11 coding/doc style guide, MATLAB reference assets, Unity + ASan/UBSan harness | Verified |
| **1** | `stage-1` | `fast_math`: `minf`/`maxf`/`clampf`, Cody–Waite IEEE-754 `fast_expf`, `fast_tanhf`, `fast_sinhf` | Verified |
| **2** | `stage-2` | Binary-search LFP `ocv` (2,013 vectors) and `model` (forward/inverse converter & Citardauq Thevenin physics, 1 s plant step) | Verified |
| **3** | `stage-3` | Pluggable `costate` strategy interface, optimized 4D `costate_lut` (6,916 vectors), 4-way unrolled `costate_nn` (3,016 vectors) | Verified |
| **4** | `stage-4` | DA-PMP optimizer (`pmp`): hoisted exhaustive solver + $O(1)$ feasibility pruning & $O(\log N)$ unimodal search (9,350 vectors) | Verified |
| **5** | `stage-5` | Pure-C closed-loop `US06` & `LA92` verification matching MATLAB $J_{\text{run}}$ on 100% of 4,674 steps | Verified |
| **6** | `stage-6` | Endian-safe binary PIL protocol (`pil_protocol`) and HAL-free `pil_server` (100% host unit-tested) | Verified |
| **7** | `stage-7` | STM32G474RE CubeMX project, thin `main.c`, CCM-SRAM/SRAM weight placement, DWT cycle benchmark & zero-double check | Planned |
| **8** | `stage-8` | On-target full vector check, closed-loop MATLAB PIL (`US06` & `LA92`), final benchmark report | Planned |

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

Target CubeIDE/Makefile build, on-board DWT benchmarking, and MATLAB closed-loop PIL scripts will be wired up in Stages 7–8.

---

## Repository Layout

```text
.
├── docs/
│   └── coding_style.md          # C11 rules, naming conventions, and Doxygen templates
├── firmware/
│   └── App/                     # Portable, hardware-independent C11 modules
│       ├── bench/               # On-target DWT cycle benchmark (Stage 7)
│       ├── common/              # fast_math (min/max/clamp, IEEE-754 expf/tanhf/sinhf)
│       ├── costate/             # Co-state strategy interface, 4D LUT & 4-way unrolled MLP
│       ├── ems/                 # DA-PMP optimizer (pmp) with O(1) bounds & O(log N) search
│       ├── generated/           # Auto-exported params, LUT, and NN weight tables
│       ├── model/               # Binary-search LFP OCV & forward/inverse battery/SC physics
│       └── pil/                 # Bitwise CRC-16 framing (pil_protocol) & HAL-free pil_server
├── host/                        # MATLAB plant models, drive cycles, artifacts & PIL link
├── results/                     # Reproducible benchmark & PIL verification summaries
└── test/                        # Unity harness, 10 host/closed-loop suites & reference vectors
```

---

## License

Original application firmware, tests, documentation, and host tools are licensed under the [MIT License](LICENSE).

Third-party components retain their respective licenses:
- ThrowTheSwitch Unity (`test/unity/`): MIT License
