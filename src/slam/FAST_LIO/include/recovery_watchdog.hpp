#pragma once

#include <cstddef>
#include <cstdint>

// Recovery time management. All timestamps are monotonic-clock nanoseconds,
// never sensor message time and never wall-clock time. This class owns only the
// timeout policy; it never touches estimator, map or sensor state.

enum class RecoveryWatchdogDecision
{
  kContinue,
  kRetry,
  kAbort
};

enum class RecoveryTimeoutKind
{
  kNone,
  kWaitingForData,
  kNoProgress,
  kOverall
};

inline const char *recovery_timeout_name(RecoveryTimeoutKind kind)
{
  switch (kind) {
    case RecoveryTimeoutKind::kNone: return "NONE";
    case RecoveryTimeoutKind::kWaitingForData: return "WAITING_FOR_DATA_TIMEOUT";
    case RecoveryTimeoutKind::kNoProgress: return "NO_PROGRESS_TIMEOUT";
    case RecoveryTimeoutKind::kOverall: return "OVERALL_TIMEOUT";
  }
  return "UNKNOWN";
}

struct RecoveryWatchdogConfig
{
  // Time allowed to assemble one validated collection window (frames + span +
  // IMU end coverage). Required collection needs ~0.6 s at 10 Hz; three times
  // that absorbs one dropped frame batch and one wait-timeout scan drop.
  int64_t waiting_timeout_ns = 3000000000LL;
  // Time allowed without a *meaningful* step. A propagation tick alone is not
  // progress; only a committed integration advance or an accepted observation
  // counts. Candidate frames are 100 ms apart, so 2 s tolerates ~20 stalled
  // ticks without hiding a stuck candidate.
  int64_t no_progress_timeout_ns = 2000000000LL;
  // Outer bound for one fault: waiting (3 s) + candidate lifetime (3 s) + one
  // bounded retry margin.
  int64_t overall_timeout_ns = 8000000000LL;
  // One controlled retry per fault. A second timeout means "recovered data or
  // priors are unavailable", which must be reported instead of looping.
  size_t max_retries = 1;
};

class RecoveryWatchdog
{
 public:
  void configure(const RecoveryWatchdogConfig &config)
  {
    config_ = config;
    reset();
  }

  void reset()
  {
    active_ = false;
    progress_set_ = false;
    waiting_active_ = false;
    start_ns_ = 0;
    waiting_start_ns_ = 0;
    last_progress_ns_ = 0;
    retries_ = 0;
    expired_kind_ = RecoveryTimeoutKind::kNone;
  }

  // A fault starts a new recovery budget and clears the retry counter.
  void start_attempt(int64_t now_ns)
  {
    active_ = true;
    progress_set_ = true;
    waiting_active_ = true;
    start_ns_ = now_ns;
    waiting_start_ns_ = now_ns;
    last_progress_ns_ = now_ns;
    retries_ = 0;
    expired_kind_ = RecoveryTimeoutKind::kNone;
  }

  // Valid data progress only: a validated scan, a committed integration advance
  // or an accepted observation. Merely receiving a message is not progress.
  void note_progress(int64_t now_ns)
  {
    progress_set_ = true;
    last_progress_ns_ = now_ns;
  }

  void begin_waiting(int64_t now_ns)
  {
    waiting_active_ = true;
    waiting_start_ns_ = now_ns;
  }

  // Entering a candidate phase ends the waiting budget but does not itself
  // count as progress.
  void begin_candidate(int64_t now_ns)
  {
    waiting_active_ = false;
    waiting_start_ns_ = 0;
    (void)now_ns;
  }

  RecoveryWatchdogDecision evaluate(int64_t now_ns, bool waiting,
                                    RecoveryTimeoutKind &expired_kind)
  {
    expired_kind = RecoveryTimeoutKind::kNone;
    if (!active_) return RecoveryWatchdogDecision::kContinue;
    if (elapsed(now_ns, start_ns_) >= config_.overall_timeout_ns) {
      expired_kind = RecoveryTimeoutKind::kOverall;
      expired_kind_ = expired_kind;
      return RecoveryWatchdogDecision::kAbort;
    }
    if (waiting && waiting_active_ &&
        elapsed(now_ns, waiting_start_ns_) >= config_.waiting_timeout_ns) {
      expired_kind = RecoveryTimeoutKind::kWaitingForData;
      expired_kind_ = expired_kind;
      return consume_retry();
    }
    if (progress_set_ &&
        elapsed(now_ns, last_progress_ns_) >= config_.no_progress_timeout_ns) {
      expired_kind = RecoveryTimeoutKind::kNoProgress;
      expired_kind_ = expired_kind;
      return consume_retry();
    }
    return RecoveryWatchdogDecision::kContinue;
  }

  size_t retries() const { return retries_; }
  size_t max_retries() const { return config_.max_retries; }
  RecoveryTimeoutKind expired_kind() const { return expired_kind_; }
  const RecoveryWatchdogConfig &config() const { return config_; }
  int64_t start_ns() const { return start_ns_; }
  int64_t last_progress_ns() const { return last_progress_ns_; }

 private:
  static int64_t elapsed(int64_t now_ns, int64_t since_ns)
  {
    return now_ns > since_ns ? now_ns - since_ns : 0;
  }

  RecoveryWatchdogDecision consume_retry()
  {
    if (retries_ >= config_.max_retries) return RecoveryWatchdogDecision::kAbort;
    ++retries_;
    return RecoveryWatchdogDecision::kRetry;
  }

  RecoveryWatchdogConfig config_;
  bool active_ = false;
  bool progress_set_ = false;
  bool waiting_active_ = false;
  int64_t start_ns_ = 0;
  int64_t waiting_start_ns_ = 0;
  int64_t last_progress_ns_ = 0;
  size_t retries_ = 0;
  RecoveryTimeoutKind expired_kind_ = RecoveryTimeoutKind::kNone;
};
