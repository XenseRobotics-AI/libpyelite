#pragma once

#include <cerrno>
#include <stdexcept>
#include <string>
#include <thread>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace libpyelite {
struct SenderScheduling {
  int policy{-1};
  int priority{-1};
  int error{0};
};

inline void validateSenderPriority(int priority) {
  if(priority < 0 || priority > 99)
    throw std::invalid_argument("sender_rt_priority must be 0 (inherit) or 1..99 (SCHED_FIFO)");
}

// Configure only the live sender, while it is blocked on its startup lock.
// pthread APIs return the error number directly. Always read back the policy,
// including on permission failure and when inheriting the caller's policy.
inline SenderScheduling configureSender(std::thread &sender, int priority, const std::string &arm) noexcept {
  SenderScheduling result;
#ifdef __linux__
  const auto thread = sender.native_handle();
  pthread_setname_np(thread, arm == "left" ? "elite-send-l" : arm == "right" ? "elite-send-r" : "elite-send");
  sched_param params{};
  if(priority > 0) {
    params.sched_priority = priority;
    result.error = pthread_setschedparam(thread, SCHED_FIFO, &params);
  }
  const int read_error = pthread_getschedparam(thread, &result.policy, &params);
  if(!read_error) result.priority = params.sched_priority;
  if(!result.error) result.error = read_error;
  if(!result.error && priority > 0 && (result.policy != SCHED_FIFO || result.priority != priority))
    result.error = EIO;
#else
  (void)sender;
  (void)arm;
  if(priority > 0) result.error = ENOTSUP;
#endif
  return result;
}
}  // namespace libpyelite
