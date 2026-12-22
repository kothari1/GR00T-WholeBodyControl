/**
 * @file aora_sim_clock.hpp
 * @brief Lock-step ("sim clock") mode for running the deploy against a simulator.
 *
 * Normally the deploy is paced by four wall-clock threads (Input 100 Hz, Control
 * 50 Hz, Planner 10 Hz, Command writer 500 Hz). Against a MuJoCo sim that shares a
 * machine with other jobs, that makes the controller's behaviour depend on machine
 * load: physics slows down while the controller does not (AORA BUG-128).
 *
 * In lock-step mode the simulator owns time. Every physics step it publishes
 * `rt/lowstate` with
 *
 *     tick        = physics step index (monotonic, never reset)
 *     reserve[0]  = lowest command sequence number the deploy must have received
 *                   on ControlPolicy/upper_body_pose (`aora_seq`) before Input()
 *     reserve[1]  = kMagic (asks for lock-step; absent = normal wall-clock mode)
 *     reserve[2]  = physics step in microseconds
 *
 * and stamps the companion messages of the same step (`rt/secondary_imu`
 * temperature = tick & 0x7fff, `rt/dex3/{left,right}/state` reserve[0] = tick).
 * The deploy then runs, on ONE thread and in a fixed order, exactly the work its
 * wall-clock threads would have done in that step -- Input every input_dt, Planner
 * every planner_dt, Control every control_dt, the command writer every step -- and
 * answers with `rt/lowcmd` reserve = {tick, kMagic} and Dex3 commands reserve =
 * {tick, kMagic}. The simulator does not step again until that answer arrives.
 *
 * Opt-in: the deploy only honours the request when started with AORA_SIM_CLOCK=1,
 * and only once it is in CONTROL. A stock binary ignores the reserve fields, so the
 * simulator times out its handshake and stays in wall-clock mode.
 *
 * Clock seen by time-based logic in this mode: `now_ns()` = the steady clock at the
 * moment lock-step began + simulated time since then, so the 1 s ROS 2 control-goal
 * timeout measures simulated seconds, not however long a contended host took.
 */
#ifndef AORA_SIM_CLOCK_HPP
#define AORA_SIM_CLOCK_HPP

#include <atomic>
#include <chrono>
#include <cstdint>

namespace aora_sim_clock {

constexpr uint32_t kMagic = 0xA0A5C10Cu;

inline std::atomic<bool>& active() {
  static std::atomic<bool> a{false};
  return a;
}
inline std::atomic<int64_t>& base_ns() {
  static std::atomic<int64_t> b{0};
  return b;
}
inline std::atomic<int64_t>& elapsed_ns() {
  static std::atomic<int64_t> e{0};
  return e;
}

/// Steady-clock nanoseconds, or simulated nanoseconds while lock-step is active.
inline int64_t now_ns() {
  if (active().load(std::memory_order_acquire)) {
    return base_ns().load(std::memory_order_relaxed) + elapsed_ns().load(std::memory_order_relaxed);
  }
  return std::chrono::steady_clock::now().time_since_epoch().count();
}

}  // namespace aora_sim_clock

#endif  // AORA_SIM_CLOCK_HPP
