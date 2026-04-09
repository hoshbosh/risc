# CLAUDE.md — riscv-emu Project Context

## Who I Am

Joshua. CS student at University of Florida, graduating May 2026. Accepted firmware validation engineering role at Tesla (ML infrastructure focus). Longer-term goal: transition into ML infrastructure engineering at NVIDIA, Anthropic, or Meta within 2-3 years.

**Technical background:** Strong C/C++, Python, PyTorch. Building a custom C++ game engine (Cloudstep) using EnTT ECS. Prior work includes distributed training on HPC clusters (B200 GPUs), YOLOv7, ROS robotics, Dynon avionics production code, Tesla HIL/SIL testing infrastructure. Strong algorithms foundation (greedy, DP, graph theory, exchange arguments). I catch numerical inaccuracies — give me precise, verified figures.

**Communication style:** Terse and direct. I prefer thorough technical responses to short questions. Don't give me surface-level overviews.

---

## What This Project Is

A RISC-V full-system emulator written in C++. It implements RV64GC, boots a real Linux kernel, and passes the official riscv-arch-test compliance suite. The project demonstrates deep hardware/software boundary understanding: ISA design, privilege modes, virtual memory, trap handling.

**Portfolio purpose:** This is a flagship project alongside my CT-to-MRI diffusion model (ct2mri) and Cloudstep game engine. It targets the firmware validation → ML infrastructure career arc by showing I understand compute at the ISA level.

---

## Repository Structure

```
riscv-emu/
├── CLAUDE.md              # This file
├── CMakeLists.txt
├── .clang-format
├── .clang-tidy
├── .github/workflows/     # CI: build + arch-test on every PR
├── src/
│   ├── cpu/               # CPU state, fetch-decode-execute, CSR logic
│   │   ├── cpu.h/cpp      # CPU struct, step(), register file
│   │   ├── decode.h/cpp   # Instruction decoding, immediate extraction
│   │   ├── execute.h/cpp  # Instruction handlers (two-level dispatch)
│   │   └── csr.h/cpp      # CSR read/write with privilege checks + side effects
│   ├── mem/               # Memory subsystem
│   │   ├── bus.h/cpp      # PhysBus: region-based dispatch to devices
│   │   ├── dram.h/cpp     # Flat DRAM (uint8_t*, mmap-backed)
│   │   └── mmu.h/cpp      # SV39 page table walker + TLB
│   ├── devices/           # Peripherals
│   │   ├── uart.h/cpp     # 16550-compatible UART at 0x1000_0000
│   │   ├── clint.h/cpp    # Core Local Interruptor at 0x200_0000
│   │   ├── plic.h/cpp     # Platform-Level Interrupt Controller at 0x0C00_0000
│   │   └── virtio.h/cpp   # VirtIO block device (MMIO transport) at 0x1000_1000
│   ├── debug/
│   │   └── gdb_stub.h/cpp # GDB remote serial protocol over TCP
│   └── main.cpp
├── include/               # Public headers mirroring src/
├── tests/
│   ├── unit/              # Google Test: decode, CSR, MMU, ALU edge cases
│   └── integration/       # riscv-arch-test harness, boot tests
├── scripts/               # Build helpers, DTB generation, test runners
├── docs/                  # Architecture diagrams (Mermaid), design notes
└── firmware/              # OpenSBI binary, device tree sources (.dts)
```

---

## Architecture Decisions (Settled)

### Instruction Decode: Two-Level Table Dispatch
- First level: switch on opcode (bits [6:0]), ~15 cases covering all major opcodes
- Second level: within each opcode handler, switch on funct3 (bits [14:12]) and funct7 (bits [31:25]) as needed
- Each leaf is a handler function: `exec_add(CPU&, uint32_t inst)`
- NOT a flat switch on the full 32-bit word (unmaintainable)
- NOT computed goto (GCC-specific, hard to debug)
- Compressed (C) extension: separate decompression stage expands 16-bit → 32-bit before hitting the same dispatch. Detect via bits [1:0] ≠ 0b11.

### Memory Subsystem: Bus with Region-Based Dispatch
```
CPU → MMU (SV39 translate) → PhysBus → { DRAM, UART, PLIC, CLINT, VirtIO }
```
- PhysBus holds sorted vector of `(base_addr, size, Device*)` regions
- Binary search for containing region on every physical access
- DRAM bypasses vtable: direct pointer access for performance
- Single interface: `bus_read(paddr, size)` / `bus_write(paddr, size, value)`
- GDB stub watchpoints hook here later

### CSR Module: Dense Array + Accessor Layer
- Flat `uint64_t csr[4096]` array (12-bit CSR address space)
- Wrapped in `csr_read(addr)` / `csr_write(addr, val)` that enforce:
  - Privilege checks: CSR addr bits [9:8] encode minimum privilege level
  - Side effects: writing `satp` flushes TLB, `mstatus` has masked read-only fields, etc.
- NOT `std::unordered_map` (slower, obscures address-space structure)

### Memory Map (QEMU virt machine compatible)
| Base Address    | Device        |
|-----------------|---------------|
| 0x0200_0000     | CLINT         |
| 0x0C00_0000     | PLIC          |
| 0x1000_0000     | UART (16550)  |
| 0x1000_1000     | VirtIO block  |
| 0x8000_0000     | DRAM start    |

### Build System
- CMake
- clang-format + clang-tidy from day one
  - clang-tidy checks: `modernize-*`, `bugprone-*`, `performance-*`
- Compile with `-Wall -Wextra -Wpedantic`
- CI via GitHub Actions: build + run arch-test suite on every PR
- Google Test for unit testing

---

## Phased Implementation Plan

### Phase 1: RV64I Core + User Mode (Weeks 1–3)
**Build:**
- CPU struct: `uint64_t regs[32]`, `uint64_t pc`. Hardwire `regs[0] = 0` after every instruction.
- Flat physical memory (no MMU). DRAM base at 0x8000_0000.
- Fetch-decode-execute loop. All 40 RV64I instructions:
  - LUI, AUIPC
  - JAL, JALR (JALR target: `(rs1 + imm) & ~1`)
  - Branches: BEQ, BNE, BLT, BGE, BLTU, BGEU
  - Loads: LB, LH, LW, LD, LBU, LHU, LWU (LW sign-extends, LWU zero-extends)
  - Stores: SB, SH, SW, SD
  - ALU imm: ADDI, SLTI, SLTIU, XORI, ORI, ANDI, SLLI, SRLI, SRAI
  - ALU imm W: ADDIW, SLLIW, SRLIW, SRAIW
  - ALU reg: ADD, SUB, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND
  - ALU reg W: ADDW, SUBW, SLLW, SRLW, SRAW
  - FENCE (NOP for single-hart), ECALL, EBREAK
- HTIF (tohost/fromhost) for test pass/fail signaling
- ELF loader (or raw binary via objcopy as initial approach)

**Decode struct:**
```cpp
struct DecodedInst {
    uint8_t opcode;   // inst[6:0]
    uint8_t rd;       // inst[11:7]
    uint8_t funct3;   // inst[14:12]
    uint8_t rs1;      // inst[19:15]
    uint8_t rs2;      // inst[24:20]
    uint8_t funct7;   // inst[31:25]
    int64_t imm;      // sign-extended immediate (format-dependent)
};
```

**Immediate extraction patterns:**
- I-type: `static_cast<int32_t>(inst) >> 20`
- S-type: `(static_cast<int32_t>(inst & 0xFE000000) >> 20) | ((inst >> 7) & 0x1F)`
- B-type: sign bit from inst[31], then {inst[7], inst[30:25], inst[11:8], 0}
- U-type: `inst & 0xFFFFF000`, sign-extended to 64 bits
- J-type: {inst[31], inst[19:12], inst[20], inst[30:21], 0}, sign-extended

**W-instruction truncation order:** Operate on full 64-bit values → truncate to 32 bits → sign-extend to 64 bits. Example:
```cpp
int64_t result = static_cast<int32_t>(static_cast<uint32_t>(rs1_val + imm));
```

**Critical invariants:**
- `regs[0] = 0` enforced after every instruction
- Little-endian memory access
- AUIPC uses PC of current instruction (not PC+4)
- Shift amounts: 64-bit ops mask with 0x3F, W-variant ops mask with 0x1F
- SLTIU: immediate is sign-extended THEN treated as unsigned

**Test strategy:**
1. Unit tests (Google Test): every instruction with edge cases (signed overflow, shift by 0/63, x0 writes, LW vs LWU sign extension)
2. riscv-tests (`riscv-software-src/riscv-tests`): all `rv64ui-p-*` tests
3. riscv-arch-test: `rv64i_m/I` suite

**Done when:** Clean build, all unit tests pass, all `rv64ui-p-*` pass, `rv64i_m/I` arch-test passes.

### Phase 2: M + A Extensions (Weeks 3–4)
**Build:**
- M: MUL, MULH, MULHSU, MULHU, DIV, DIVU, REM, REMU (+ W-variants)
  - MULH/MULHSU/MULHU need 128-bit intermediate: use `__int128`
  - Division by zero is defined (not a trap): DIV→-1, DIVU→MAX, REM→dividend, REMU→dividend
  - Division overflow (INT64_MIN / -1): DIV→INT64_MIN, REM→0
- A: LR.D/SC.D, AMO{SWAP,ADD,AND,OR,XOR,MIN,MAX,MINU,MAXU}.{W,D}
  - Single-hart: LR sets reservation, SC checks+clears. AMOs are read-modify-write.
  - Ignore .aq/.rl bits (single hart = sequentially consistent)

**Test:** `rv64i_m/M` and `rv64i_m/A` arch-test suites.

**Gotcha:** MULHSU: signed × unsigned. Test with `(-1) * 0xFFFFFFFF_FFFFFFFF`.

### Phase 3: Privilege Modes + Trap Handling (Weeks 4–6)
**Build:**
- Three privilege levels: M(3), S(1), U(0) in CPU state
- CSR implementation (minimum viable set):
  - mstatus/sstatus (MPP, SPP, MIE, SIE, MPIE, SPIE, MXR, SUM, MPRV, FS, XS, SXL, UXL)
  - mtvec/stvec (DIRECT and VECTORED modes)
  - mepc/sepc, mcause/scause, mtval/stval
  - mie/sie, mip/sip
  - medeleg/mideleg
  - mscratch/sscratch, satp, mhartid
  - mcounteren/scounteren, misa
- Trap handling: check delegation (medeleg/mideleg) → save PC to xepc → set xcause → set xtval → save privilege to xPP → save interrupt enable to xPIE → clear xIE → set privilege → jump to xtvec
- MRET/SRET: restore from xPP, xPIE, jump to xepc
- CLINT at 0x200_0000: msip, mtimecmp, mtime. Timer interrupt when mtime >= mtimecmp (bit 7 of mip). Increment mtime every N instructions.
- SFENCE.VMA: flush TLB (implementation in Phase 4)
- ECALL generates cause 8 (U-mode), 9 (S-mode), 11 (M-mode)

**Critical mstatus details:**
- SXL/UXL (bits [35:34]/[33:32]): hardwire to 2 (64-bit)
- FS (bits [14:13]): must be non-zero for F/D instructions to be legal
- MPRV (bit 17): modifies effective privilege for loads/stores ONLY (not instruction fetch)

**Test:** `rv64i_m/privilege` arch-test, custom trap delegation integration tests.

### Phase 4: SV39 Virtual Memory (Weeks 6–8)
**Build:**
- 3-level page table walk: satp.PPN → level-2 → level-1 → level-0 → physical page
- VPN split: [38:30] VPN[2], [29:21] VPN[1], [20:12] VPN[0], [11:0] offset
- PTE format: PPN + V,R,W,X,U,G,A,D bits
- Permission checks: U-bit vs privilege, MXR, SUM
- Page faults: cause 12 (instruction), 13 (load), 15 (store), stval = faulting VA
- Superpages: level-1 leaf = 2MB megapage (PPN[0] must be 0), level-2 leaf = 1GB gigapage (PPN[1:0] must be 0). Misalignment → page fault.
- A/D bit management: hardware-managed (Linux expects this). Set A on read, A+D on write. Only write PTE back if bits changed.
- TLB: 256-entry fully-associative, LRU replacement. Invalidate on SFENCE.VMA.

**Test:** Unit test walker exhaustively (4K, 2M, 1G pages, misaligned superpages, permission violations). Bare-metal VM test.

### Phase 5: F/D Extensions + UART (Weeks 8–10)
**Build:**
- F/D: 32 FP registers (double[32]), fcsr/fflags/frm CSRs
  - Use host FPU via float/double, but set rounding mode with fesetround() before each FP op
  - Check FP exceptions with fetestexcept() → update fflags
  - NaN canonicalization: RISC-V canonical NaN = positive, quiet, all payload bits set
  - FS field in mstatus: set to Dirty on FP state modification. FS==Off → trap.
  - FCVT edge cases: out-of-range → saturation (e.g., +inf → INT64_MAX), not UB
- UART 16550 at 0x1000_0000: RBR, THR, IER, IIR, FCR, LCR, LSR, MSR
  - THR writes → stdout. Input from stdin (non-blocking).
  - LSR[5] (THR empty) always set. LSR[0] (data ready) when input available.
  - Interrupts through PLIC when IER configured.

**Test:** `rv64i_m/F`, `rv64i_m/D` arch-test suites. UART: bare-metal "Hello World".

### Phase 6: C Extension + Boot xv6 (Weeks 10–12)
**Build:**
- C extension: 16-bit decoder. Detect: bits [1:0] ≠ 0b11. Decompress to 32-bit equivalent → feed into existing pipeline.
- Mixed-width fetch: PC can be 2-byte aligned. Handle 32-bit instruction straddling page boundary.
- xv6-riscv boot infrastructure: OpenSBI at 0x8000_0000, DTB, kernel image
- DTB: compile .dts with dtc. Describe CPU, memory, CLINT, PLIC, UART, chosen.

**Test:** `rv64i_m/C` arch-test. xv6 shell prompt.

### Phase 7: PLIC + VirtIO Block + Linux Boot (Weeks 12–18)
**Build:**
- PLIC at 0x0C00_0000: priority regs, pending bits, enable bits (per-context), threshold, claim/complete. 2 contexts: M-mode + S-mode.
- VirtIO block (v1.1 MMIO transport) at 0x1000_1000: MMIO register set, virtqueue (descriptor table, available ring, used ring), block I/O backed by host file.
  - VIRTQ_DESC_F_WRITE means device writes to that buffer (for read ops, data buffer has WRITE flag)
- Linux boot: OpenSBI → Linux (S-mode) → BusyBox init (U-mode). Use buildroot for cross-compilation.

**Test:** Linux shell, filesystem I/O (`dd` + checksum), `/proc/cpuinfo`.

### Phase 8: GDB Stub + Polish (Weeks 18–22)
**Build:**
- GDB remote serial protocol over TCP (port 1234)
- Packet framing: `$data#checksum`
- Commands: `?`, `g`/`G`, `p`/`P`, `m`/`M`, `c`, `s`, `Z0`/`z0`, `D`, `k`
- Software breakpoints: save original instruction, replace with EBREAK, catch in trap handler
- CSR exposure via target description XML (qXfer:features:read)

### Phase 9: VirtIO Net + Performance (Weeks 22–24, stretch)
- Basic block cache: hash PC → cached decoded instructions. Invalidate on writes to code regions. Expected 2-3× speedup.
- VirtIO net: virtio_net_hdr, two virtqueues (RX/TX), TAP device backend.

---

## Key References

### Specifications (primary sources)
- RISC-V Unprivileged ISA Spec (Vol. I) — riscv.org/technical/specifications
- RISC-V Privileged ISA Spec (Vol. II) — same page
- RISC-V PLIC Spec — github.com/riscv/riscv-plic-spec
- VirtIO Spec v1.1 — docs.oasis-open.org/virtio/virtio/v1.1
- SiFive FU540-C000 Manual — chapters 9 (CLINT) and 10 (PLIC)

### Open-source emulators to study
1. `d0iasm/rvemu` (Rust) — clean, boots Linux. Study VirtIO/PLIC/CLINT/SV39.
2. `sysprog21/rv32emu` (C) — small (~3000 lines), good decode/dispatch pattern.
3. QEMU `target/riscv/` — reference for correctness. Key files: `insn_trans/`, `cpu_helper.c`, `csr.c`, `hw/riscv/virt.c`.

### Test suites
- `riscv-non-isa/riscv-arch-test` — compliance suite (primary)
- `riscv-software-src/riscv-tests` — simpler sanity checks (`rv64ui-p-*`)

---

## Common Bug Classes (Ranked by Frequency)

1. **Sign extension errors** — I-type imm 12→64, LW result 32→64, W-instruction results 32→64. Check this FIRST when a test fails.
2. **Immediate bit scrambling** — B-type and J-type have non-obvious bit ordering. Verify extraction against known encodings.
3. **Missing `& ~1` in JALR** — spec-mandated LSB clear of target address.
4. **Wrong shift amount mask** — 64-bit: `& 0x3F`. W-variant: `& 0x1F`.
5. **W-instruction truncation order** — operate full 64-bit → truncate 32 → sign-extend 64. NOT truncate inputs first.
6. **AUIPC PC value** — uses PC of current instruction, not PC+4.
7. **MPRV in mstatus** — modifies effective privilege for loads/stores ONLY, not instruction fetch.
8. **Superpage alignment** — 2MB megapage needs PPN[0]==0, 1GB gigapage needs PPN[1:0]==0.
9. **VirtIO VIRTQ_DESC_F_WRITE** — means device writes to buffer, not guest. Read ops mark data buffer as WRITE.
10. **mstatus FS field** — must be non-zero for FP instructions to execute without trapping.

---

## Coding Standards

- C++17 minimum
- Use `#pragma once` for header guards
- `snake_case` for functions and variables, `PascalCase` for types/classes, `UPPER_SNAKE` for constants
- Prefer `uint64_t`/`int64_t` over `unsigned long long`/`long long`
- Use `static_cast` explicitly — no C-style casts
- Every public method has a brief doc comment
- No `using namespace std;`
- Prefer references over pointers where ownership isn't transferred
- Use `std::optional` for fallible operations (not sentinel values)
- Mark single-argument constructors `explicit`
- Assertions (`assert()` or custom) for invariants that should never fail (e.g., decoded opcode in expected range)

---

## Portfolio Notes

- Tag releases: v0.1 = RV64I passing arch-test, v0.2 = privilege modes, etc.
- Meaningful commit messages, focused commits
- README: lead with GIF of Linux boot (asciinema), architecture diagram (Mermaid), feature checklist, build instructions, benchmark table, arch-test pass rate
- Blog posts (Hugo + PaperMod site): instruction decode strategies, SV39 implementation, Linux boot trace, VirtIO MMIO from scratch, arch-test post-mortem
- Use this project alongside ct2mri and Cloudstep as portfolio trinity

---

## Common Bug Classes (Ranked by Frequency)

1. **Sign extension errors** — I-type imm 12→64, LW result 32→64, W-instruction results 32→64. Check this FIRST when a test fails.
2. **Immediate bit scrambling** — B-type and J-type have non-obvious bit ordering. Verify extraction against known encodings.
3. **Missing `& ~1` in JALR** — spec-mandated LSB clear of target address.
4. **Wrong shift amount mask** — 64-bit: `& 0x3F`. W-variant: `& 0x1F`.
5. **W-instruction truncation order** — operate full 64-bit → truncate 32 → sign-extend 64. NOT truncate inputs first.
6. **AUIPC PC value** — uses PC of current instruction, not PC+4.
7. **MPRV in mstatus** — modifies effective privilege for loads/stores ONLY, not instruction fetch.
8. **Superpage alignment** — 2MB megapage needs PPN[0]==0, 1GB gigapage needs PPN[1:0]==0.
9. **VirtIO VIRTQ_DESC_F_WRITE** — means device writes to buffer, not guest. Read ops mark data buffer as WRITE.
10. **mstatus FS field** — must be non-zero for FP instructions to execute without trapping.
