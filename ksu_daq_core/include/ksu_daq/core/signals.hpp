#pragma once

#include <chrono>

namespace ksu_daq::core {

// Blocks SIGINT and SIGTERM in the calling thread, and so in every thread started after it.
// Call first thing in main(), then collect them with wait_for_shutdown_signal().
void block_shutdown_signals();

// Waits up to timeout for SIGINT or SIGTERM; returns the signal, or 0 on timeout.
int wait_for_shutdown_signal(std::chrono::milliseconds timeout);

}  // namespace ksu_daq::core
