#include "recovery_watchdog.hpp"

#include <stdexcept>
#include <string>

namespace {
void check_impl(bool ok, int line)
{
  if (!ok) throw std::runtime_error("recovery watchdog test failed at line " + std::to_string(line));
}
#define CHECK(expr) check_impl((expr), __LINE__)

constexpr int64_t kMs = 1000000LL;

RecoveryWatchdog make_watchdog(int64_t waiting_ms, int64_t no_progress_ms, int64_t overall_ms,
                               size_t retries)
{
  RecoveryWatchdog watchdog;
  RecoveryWatchdogConfig config;
  config.waiting_timeout_ns = waiting_ms * kMs;
  config.no_progress_timeout_ns = no_progress_ms * kMs;
  config.overall_timeout_ns = overall_ms * kMs;
  config.max_retries = retries;
  watchdog.configure(config);
  return watchdog;
}
}  // namespace

int main()
{
  // --- Production defaults -------------------------------------------------
  {
    RecoveryWatchdog defaults;
    RecoveryWatchdogConfig config;
    defaults.configure(config);
    // A waiting budget must exceed one full collection window (~0.6 s at 10 Hz),
    // the candidate lifetime must stay inside the overall bound, and patience
    // after a stall must be shorter than the overall bound.
    CHECK(config.waiting_timeout_ns >= 2000 * kMs);
    CHECK(config.overall_timeout_ns > config.waiting_timeout_ns + 1000000000LL);
    CHECK(config.no_progress_timeout_ns < config.overall_timeout_ns);
    CHECK(config.max_retries >= 1);
  }

  // --- Waiting timeout: one retry, then abort ------------------------------
  {
    RecoveryWatchdog watchdog = make_watchdog(100, 1000, 5000, 1);
    RecoveryTimeoutKind kind = RecoveryTimeoutKind::kNone;
    watchdog.start_attempt(0);
    CHECK(watchdog.evaluate(0 * kMs, true, kind) == RecoveryWatchdogDecision::kContinue);
    CHECK(watchdog.evaluate(99 * kMs, true, kind) == RecoveryWatchdogDecision::kContinue);
    CHECK(watchdog.evaluate(100 * kMs, true, kind) == RecoveryWatchdogDecision::kRetry);
    CHECK(kind == RecoveryTimeoutKind::kWaitingForData);
    CHECK(watchdog.retries() == 1);
    // The retry restarts the waiting window and progress clock.
    watchdog.begin_waiting(200 * kMs);
    watchdog.note_progress(200 * kMs);
    CHECK(watchdog.evaluate(299 * kMs, true, kind) == RecoveryWatchdogDecision::kContinue);
    CHECK(watchdog.evaluate(300 * kMs, true, kind) == RecoveryWatchdogDecision::kAbort);
    CHECK(watchdog.retries() == 1);
  }

  // --- No progress timeout in the candidate phase ---------------------------
  {
    RecoveryWatchdog watchdog = make_watchdog(100, 300, 5000, 1);
    RecoveryTimeoutKind kind = RecoveryTimeoutKind::kNone;
    watchdog.start_attempt(0);
    watchdog.begin_candidate(0 * kMs);
    CHECK(watchdog.evaluate(299 * kMs, false, kind) == RecoveryWatchdogDecision::kContinue);
    CHECK(watchdog.evaluate(300 * kMs, false, kind) == RecoveryWatchdogDecision::kRetry);
    CHECK(kind == RecoveryTimeoutKind::kNoProgress);
    watchdog.note_progress(310 * kMs);
    CHECK(watchdog.evaluate(609 * kMs, false, kind) == RecoveryWatchdogDecision::kContinue);
    CHECK(watchdog.evaluate(610 * kMs, false, kind) == RecoveryWatchdogDecision::kAbort);
  }

  // --- Overall timeout dominates progress and retries ----------------------
  {
    RecoveryWatchdog watchdog = make_watchdog(100, 100, 1000, 3);
    RecoveryTimeoutKind kind = RecoveryTimeoutKind::kNone;
    watchdog.start_attempt(0);
    watchdog.note_progress(990 * kMs);
    CHECK(watchdog.evaluate(999 * kMs, false, kind) == RecoveryWatchdogDecision::kContinue);
    CHECK(watchdog.evaluate(1000 * kMs, false, kind) == RecoveryWatchdogDecision::kAbort);
    CHECK(kind == RecoveryTimeoutKind::kOverall);
    CHECK(watchdog.retries() == 0);
  }

  // --- No attempt yet means no timeout -------------------------------------
  {
    RecoveryWatchdog watchdog = make_watchdog(10, 10, 10, 1);
    RecoveryTimeoutKind kind = RecoveryTimeoutKind::kNone;
    CHECK(watchdog.evaluate(1000000 * kMs, true, kind) == RecoveryWatchdogDecision::kContinue);
    CHECK(kind == RecoveryTimeoutKind::kNone);
  }

  // --- Retry budget of zero blocks immediately ------------------------------
  {
    RecoveryWatchdog watchdog = make_watchdog(10, 1000, 5000, 0);
    RecoveryTimeoutKind kind = RecoveryTimeoutKind::kNone;
    watchdog.start_attempt(0);
    CHECK(watchdog.evaluate(10 * kMs, true, kind) == RecoveryWatchdogDecision::kAbort);
    CHECK(kind == RecoveryTimeoutKind::kWaitingForData);
  }

  // --- reset() clears the budget ------------------------------------------
  {
    RecoveryWatchdog watchdog = make_watchdog(10, 10, 20, 1);
    RecoveryTimeoutKind kind = RecoveryTimeoutKind::kNone;
    watchdog.start_attempt(0);
    CHECK(watchdog.evaluate(20 * kMs, true, kind) == RecoveryWatchdogDecision::kAbort);
    watchdog.reset();
    CHECK(watchdog.evaluate(100 * kMs, true, kind) == RecoveryWatchdogDecision::kContinue);
    CHECK(watchdog.retries() == 0);
    CHECK(watchdog.start_ns() == 0);
  }

  return 0;
}
