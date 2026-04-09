#pragma once

struct cpu_state {
  uint64_t reg[32];
  uint64_t pc;
};
