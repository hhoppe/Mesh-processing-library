// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_PARALLEL_H_
#define MESH_PROCESSING_LIBHH_PARALLEL_H_

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include "libHh/Array.h"

#if 0
{
  // To disable parallelism, set OMP_NUM_THREADS=1.  (Admittedly a confusing variable because we do not use OpenMP.)
  parallel_for(range(n), [&](const int i) { func(i); });

  const int num_threads = get_max_threads();
  Array<double> sums(num_threads);
  parallel_for_chunk(range(n), num_threads, [&](const int thread_index, auto subrange) {
    sums[thread_index] = sum(subrange);
  });
  const double mean = sum(sums) / n;

  parallel_for_chunk(g_mesh.vertices(), [&](auto subrange) {
    for (Vertex v : subrange) g_mesh.set_point(v, g_mesh.point(v) + Vector(1.f, 2.f, 3.f));
  });
}
#endif

namespace hh {

[[nodiscard]] inline int get_max_threads() {
  constexpr int k_uninitialized = -99;
  static int s_value = k_uninitialized;
  if (s_value == k_uninitialized) {
    const int default_value = max(int(std::thread::hardware_concurrency()), 1);
    s_value = getenv_int("OMP_NUM_THREADS", default_value);
  }
  return s_value;
}

constexpr uint64_t k_parallel_thresh = 100'000;  // Num of instr. cycles (~30e-6 s) above which to parallelize a loop.
constexpr uint64_t k_parallel_many_cycles_per_elem = 400;  // Num of instr. cycles for larger-overhead parallelism.
constexpr int k_parallel_min_iterations = 8;               // Sufficient number of loop iterations for parallelism.

namespace details {

// Maintains a set of worker threads which, together with the calling thread, match the hardware parallelism, and
// terminates these workers upon destruction.  The member function execute(num_tasks, task_function) allows parallel
// execution of an indexed task, i.e. calling task_function(0), ..., task_function(num_tasks - 1) and waiting for all
// these calls to finish.  The calling thread executes tasks too.
// The function execute() can be called successively on different tasks with low overhead as it reuses the
// same set of threads.  Waking a thread is slow and also occupies the waking thread, so each awakened worker in turn
// wakes others, and only while there remain unclaimed tasks.
class ThreadPoolIndexedTask : noncopyable {
 public:
  using Task = std::function<void(int)>;
  ThreadPoolIndexedTask() {
    const int num_workers = get_max_threads() - 1;
    _workers.reserve(max(num_workers, 0));
    for_int(i, num_workers) _workers.emplace_back(&ThreadPoolIndexedTask::worker_main, this);
  }
  ~ThreadPoolIndexedTask() {
    assertx(!_active);
    {
      std::scoped_lock lock(_mutex);
      _running = false;
    }
    _condition_variable_worker.notify_all();
    for (auto& worker : _workers) worker.join();
  }
  [[nodiscard]] int num_threads() const { return int(_workers.size()) + 1; }  // Including the calling thread.
  // Detect nested execution, i.e., a call from within a task, or a concurrent call from another thread.
  [[nodiscard]] bool already_active() const {
    // This is only a hint for concurrent calls; execute() atomically tests and claims the thread pool.
    return _active.load(std::memory_order_relaxed);
  }
  void execute(int num_tasks, const Task& task_function) {
    if (_active.exchange(true, std::memory_order_acquire)) {
      for_int(i, num_tasks) task_function(i);  // Nested or concurrent execution is run serially.
      return;
    }
    Job job;
    {
      std::scoped_lock lock(_mutex);
      job = _job = {_job.generation + 1, num_tasks, &task_function};
      _num_remaining_tasks = num_tasks;
      _ticket = first_ticket(job);
    }
    wake_workers(num_tasks - 1);
    run_tasks(job);
    // The remaining tasks often finish soon; yielding for a few microseconds is faster than sleeping and waking up.
    for (int i = 0; i < 100 && _num_remaining_tasks.load(std::memory_order_acquire); i++) std::this_thread::yield();
    {
      std::unique_lock lock(_mutex);
      _condition_variable_main.wait(lock, [this] { return !_num_remaining_tasks; });
    }
    _active.store(false, std::memory_order_release);
  }
  [[nodiscard]] static ThreadPoolIndexedTask& default_threadpool() {
    static unique_ptr<ThreadPoolIndexedTask> thread_pool;
    // This is safe because thread_pool is nullptr only in the main thread before any other thread is launched.
    if (!thread_pool) thread_pool = make_unique<ThreadPoolIndexedTask>();
    return *thread_pool;
  }

 private:
  // The arguments of a call to execute(), numbered by a generation.
  struct Job {
    uint32_t generation;
    int num_tasks;
    const Task* task_function;  // Valid only while some task of the job is unfinished.
  };
  std::vector<std::thread> _workers;
  std::atomic<bool> _active{false};  // True throughout execute().
  std::mutex _mutex;
  bool _running = true;  // Guarded by _mutex.
  Job _job{};            // Guarded by _mutex.
  std::condition_variable _condition_variable_worker;
  std::condition_variable _condition_variable_main;
  // The next unclaimed task: the generation of its job in the high 32 bits, and its index in the low 32 bits.
  // The two atomic variables lie in separate cache lines because all threads modify them.
  alignas(64) std::atomic<uint64_t> _ticket{0};
  alignas(64) std::atomic<int> _num_remaining_tasks{0};  // The number of unfinished tasks.

  [[nodiscard]] static uint64_t first_ticket(const Job& job) { return uint64_t{job.generation} << 32; }

  // Return the number of unclaimed tasks, given a value of _ticket; it is zero if the job is no longer current.
  [[nodiscard]] static int num_unclaimed_tasks(const Job& job, uint64_t ticket) {
    return uint32_t(ticket >> 32) == job.generation ? job.num_tasks - int(uint32_t(ticket)) : 0;
  }

  // Wake two workers (or fewer if there are fewer tasks); they in turn wake others.
  void wake_workers(int num_tasks) { for_int(i, min(num_tasks, 2)) _condition_variable_worker.notify_one(); }

  // Execute tasks until all are claimed.  An exception terminates the program, because it must not unwind the stack of
  // the calling thread while the workers access it.
  void run_tasks(const Job& job) noexcept {
    uint64_t ticket = _ticket.load(std::memory_order_acquire);
    while (num_unclaimed_tasks(job, ticket) > 0) {
      // The exchange fails if another thread has claimed the task or if (for a late worker) a new job has started.
      if (!_ticket.compare_exchange_weak(ticket, ticket + 1, std::memory_order_acq_rel)) continue;
      (*job.task_function)(int(uint32_t(ticket)));
      if (_num_remaining_tasks.fetch_sub(1, std::memory_order_acq_rel) == 1) {
        // Locking ensures that the thread in execute() is not between testing its condition and starting to wait.
        {
          std::scoped_lock lock(_mutex);
        }
        _condition_variable_main.notify_one();
      }
      ticket = _ticket.load(std::memory_order_acquire);
    }
  }

  void worker_main() {
    // Consider: https://stackoverflow.com/questions/233127/how-can-i-propagate-exceptions-between-threads .
    // However, rethrowing the exception in the main thread loses the stack state, so not useful for debugging.
    uint32_t generation = 0;  // The last job seen by this worker.
    for (;;) {
      Job job;
      {
        std::unique_lock lock(_mutex);
        _condition_variable_worker.wait(lock, [&] { return !_running || _job.generation != generation; });
        if (!_running) break;
        job = _job;
      }
      generation = job.generation;
      // Because a worker waits again only after all tasks are claimed, no notification reaches a worker in vain, and
      // enough workers wake up even if the tasks block until all of them have started.
      wake_workers(num_unclaimed_tasks(job, _ticket.load(std::memory_order_acquire)) - 1);
      run_tasks(job);
    }
  }
};

}  // namespace details

struct ParallelOptions {
  // Estimated number of CPU cycles required to process each element in the parallel loop.
  // If the total number of cycles across all range elements is estimated to be lower than `k_parallel_thresh`,
  // the loop is executed sequentially to avoid the overhead of synchronizing parallel threads.
  // With the default value, the loop is always executed in parallel.
  uint64_t cycles_per_elem = k_parallel_thresh;
};

// Divide `range` into `num_chunks` chunks (i.e., subranges) and call `process_chunk(chunk_index, subrange)` in
// parallel over the different chunks using a cached thread pool.  Usually `num_chunks` is get_max_threads(), so that
// each thread processes about one chunk.  More chunks (e.g., 4 * get_max_threads()) may be beneficial for uneven work.
// The calling thread processes chunks too, and a thread may process several chunks.  The range must be a sized forward
// range; the chunk boundaries are precomputed in O(num_chunks) for a random-access range, and otherwise require a
// single sequential traversal of the range in the calling thread.
// If range is a mutable (non-const) range, the subranges yield non-const references and process_chunk() may
// modify the elements in place.
// The process_chunk function object must be const-callable, because the same object is invoked concurrently from
// all threads; any shared mutable state within it must be synchronized by the caller.
// Parallelism is disabled if the estimated cost `options.cycles_per_elem * size(range)` is less than some
// internal threshold, or if we are already executing (nested) within another parallel_for_*() loop.
// Exceptions within process_chunk() cause program termination as they are not caught.  One drawback over OpenMP
// is that if an exception or abort occurs within process_chunk(), the stack trace may not include the functions
// that called parallel_for_chunk() because these may lie in the stack frames of a different thread.
// Environment variable OMP_NUM_THREADS overrides the default parallelism (even though OpenMP is not used).
template <ranges::forward_range R, typename ProcessChunk>
requires ranges::sized_range<R> && std::invocable<const ProcessChunk&, int, ranges::subrange<ranges::iterator_t<R>>>
void parallel_for_chunk(const ParallelOptions& options, R&& range, int num_chunks, const ProcessChunk& process_chunk) {
  if (num_chunks < 1) assertnever(SSHOW(num_chunks));
  // Note: we access `range` as an lvalue; ranges::begin() on an rvalue non-borrowed range would be ill-formed.
  const auto begin_range = ranges::begin(range);
  const auto num_elements = ranges::size(range);
  using Size = ranges::range_size_t<R>;
  using Difference = ranges::range_difference_t<R>;
  using Subrange = ranges::subrange<ranges::iterator_t<R>>;
  const uint64_t total_num_cycles = num_elements * options.cycles_per_elem;
  const bool desire_parallelism = num_chunks > 1 && total_num_cycles >= k_parallel_thresh;
  details::ThreadPoolIndexedTask* const thread_pool =
      desire_parallelism ? &details::ThreadPoolIndexedTask::default_threadpool() : nullptr;
  const bool use_parallelism = thread_pool && !thread_pool->already_active();
  // Enable this to find nested loops, i.e., parallel_for(...) { parallel_for(...) { ... } }.  It is disabled because
  // such loops are often legitimate, e.g., an image operation called for each frame of a video.
  if (0 && desire_parallelism && !use_parallelism) Warning("Nested parallel loop is run serially");
  if (!use_parallelism) {
    // Process the entire range as a single chunk.
    const int chunk_index = 0;
    process_chunk(chunk_index, Subrange(begin_range, ranges::next(begin_range, Difference(num_elements))));
  } else {
    // Process the chunks in parallel.
    const auto chunk_size = (num_elements + Size(num_chunks) - 1) / Size(num_chunks);
    // Precompute the chunk boundaries; ranges::next() is O(1) for a random-access iterator.
    InlinedArray<Subrange, 64> subranges(num_chunks);
    auto iterator = begin_range;
    Size offset = 0;
    for_int(i, num_chunks) {
      const Size next_offset = min((Size(i) + 1) * chunk_size, num_elements);
      const auto next_iterator = ranges::next(iterator, Difference(next_offset - offset));
      subranges[i] = Subrange(iterator, next_iterator);
      iterator = next_iterator;
      offset = next_offset;
    }
    // Note: subranges lives on this thread's stack across the blocking execute(), including its serial
    // nested-execution fallback, so capturing it by reference is safe.
    const auto func = [&subranges, &process_chunk](int chunk_index) {
      process_chunk(chunk_index, subranges[chunk_index]);
    };
    thread_pool->execute(num_chunks, func);
  }
}

// See previous function.
template <ranges::forward_range R, typename ProcessChunk>
requires ranges::sized_range<R> && std::invocable<const ProcessChunk&, int, ranges::subrange<ranges::iterator_t<R>>>
void parallel_for_chunk(R&& range, int num_chunks, const ProcessChunk& process_chunk) {
  parallel_for_chunk({}, std::forward<R>(range), num_chunks, process_chunk);
}

// See previous function.
template <ranges::forward_range R, typename ProcessChunk>
requires ranges::sized_range<R> && std::invocable<const ProcessChunk&, ranges::subrange<ranges::iterator_t<R>>>
void parallel_for_chunk(R&& range, const ProcessChunk& process_chunk) {
  parallel_for_chunk(std::forward<R>(range), get_max_threads(), [&](int, auto subrange) { process_chunk(subrange); });
}

// Evaluates process_element(element) for each element in range by parallelizing across chunks of elements using
// a cached thread pool.  The range must be a sized random-access range.  If range is a mutable (non-const)
// range, process_element() receives non-const references and may modify the elements in place.
// The process_element function object must be const-callable, because the same object is invoked concurrently
// from all threads; any shared mutable state within it must be synchronized by the caller.
// Parallelism is disabled if the estimated cost (options.cycles_per_elem * size(range)) is less than some
// internal threshold, or if we are already executing (nested) within another parallel_for_*() loop.
// Exceptions within process_element() cause program termination as they are not caught.  One drawback over OpenMP
// is that if an exception or abort occurs within process_element(), the stack trace may not include the functions
// that called parallel_for() because these may lie in the stack frames of a different thread.
// Environment variable OMP_NUM_THREADS overrides the default parallelism (even though OpenMP is not used).
template <ranges::forward_range R, typename ProcessElement>
requires ranges::sized_range<R> && std::invocable<const ProcessElement&, ranges::range_reference_t<R>>
void parallel_for(const ParallelOptions& options, R&& range, const ProcessElement& process_element) {
  const auto num_elements = ranges::size(range);
  if (num_elements == 0) return;
  const int max_num_threads = get_max_threads();
  const int num_threads = int(min<std::uintmax_t>(max_num_threads, num_elements));
  const auto process_chunk = [&](int, auto subrange) {
    for (auto&& element : subrange) process_element(element);
  };
  parallel_for_chunk(options, std::forward<R>(range), num_threads, process_chunk);
}

// See previous function.
template <ranges::forward_range R, typename ProcessElement>
requires ranges::sized_range<R> && std::invocable<const ProcessElement&, ranges::range_reference_t<R>>
void parallel_for(R&& range, const ProcessElement& process_element) {
  parallel_for({}, std::forward<R>(range), process_element);
}

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_PARALLEL_H_
