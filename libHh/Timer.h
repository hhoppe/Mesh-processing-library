// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_TIMER_H_
#define MESH_PROCESSING_LIBHH_TIMER_H_

#include "libHh/Hh.h"

#if 0
{
  procedure() {
    HH_TIMER("_proc");  // Timing for entire procedure.
    if (something) {
      HH_TIMER("__step1");  // Sub-timings for substeps.
      step1();
    }
    if (1) {
      HH_TIMER("__step2");
      step2();
    }
  }
  {
    Timer timer("atimer2");
    statements;
    timer.terminate();  // Shows timing up to here.
    more_statements;
  }
  int main() {
    Timer::start_program_timer("Program");  // Its time is shown by hh_clean_up().
  }
  // getenv_int("SHOW_TIMES"), where each level adds to the previous one:
  //  -2: show nothing.
  //  -1: show only the total time of the program.
  //   0: also show the normal timers, the first call of each abbrev timer, and a summary if any timer is repeated.
  //   1: also show the diagnostic timers, and always a summary.
  //   2: show every call of every timer (except noprint), both when it starts and when it ends.
  Timer::set_show_times(-2);  // Disable printing of all timers.
  // getenv_bool("HH_HIDE_SUMMARIES") : if true, show the summary of timers only in showff().
}
#endif

namespace hh {

// Object that tracks elapsed time and process computation (user+system) time over its lifetime.
// It reports effective multithreading factor as a percentage, if detected.
// Timing data associated with multiple Timers with the same name are accumulated and reported at program end.
// (This accumulation is not threadsafe; we assume that any timers are created outside multithreading sections.)
// We find that the computation time of the main thread is not all that useful.  Although it participates in the
// tasks of hh::ThreadPoolIndexedTask, its share of the work varies, so the ratio process_cpu_time /
// main_thread_cpu_time is not meaningful.
class Timer : noncopyable {
 public:
  enum class EMode { program, normal, abbrev, summary, diagnostic, noprint };
  // program:         showdf() unless SHOW_TIMES <= -2; see start_program_timer().
  // normal:          showdf() every time.
  // abbrev:          showf() first time.
  // summary:         only print in summary.
  // diagnostic:      like normal if SHOW_TIMES >= 1, else like noprint.
  // noprint:         never print, do not keep stats.

  // If a name is given in the constructor, the timer is automatically started.
  // Otherwise, mode is overridden to EMode::noprint and the timer is not started.
  explicit Timer(string name_ = "", EMode mode = EMode::normal);
  ~Timer() { terminate(); }
  void terminate();  // Finish the timer earlier than its end of scope.
  void stop();
  void start();
  // For the following, the timer must be stopped.
  [[nodiscard]] double real() const;  // Elapsed time, in seconds.
  [[nodiscard]] double cpu() const;   // Simulated "single-thread" "user + system" CPU time, in seconds.
  // Effective number of cores that multiply cpu() to obtain the total process CPU time.
  [[nodiscard]] double parallelism() const;

  // Time the whole program, until the first call to hh_clean_up() or else the program exit.  Call it once, in main().
  static Timer& start_program_timer(string name);

  [[nodiscard]] static int get_show_times();
  static void set_show_times(int val) { _s_show = val; }

 private:
  string _name;
  EMode _mode;
  bool _started{false};
  bool _ever_started{false};
  // double _thread_cpu_time{0.}; // Main thread "user + system" time, in seconds.
  double _process_cpu_time{0.};   // Process "user + system" time, in seconds.
  int64_t _real_time_counter{0};  // Elapsed time, often in units of 100 ns.
  static int _s_show;
  friend class Timers;
  void update_counters(int delta_sign);
  [[nodiscard]] EMode effective_mode() const;
};

#define HH_TIMER_AUX(name, mode) hh::Timer HH_UNIQUE_ID(timer)(name, mode)
#define HH_TIMER(name) HH_TIMER_AUX(name, hh::Timer::EMode::normal)
#define HH_CTIMER(name, cond) HH_TIMER_AUX(name, (cond) ? hh::Timer::EMode::normal : hh::Timer::EMode::noprint)
#define HH_DTIMER(name) HH_TIMER_AUX(name, hh::Timer::EMode::diagnostic)
#define HH_ATIMER(name) HH_TIMER_AUX(name, hh::Timer::EMode::abbrev)
#define HH_STIMER(name) HH_TIMER_AUX(name, hh::Timer::EMode::summary)

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_TIMER_H_
