/**
 * @file route_d_equivalence.cpp
 * @brief Offline equivalence + watchdog harness for AORA route (d) (BUG-125).
 *
 * Drives the deploy's REAL input interfaces side by side, with no robot, no sim
 * and no encoder:
 *
 *   ROS route   : ROS2InputHandler  <- std_msgs/ByteMultiArray on
 *                 ControlPolicy/upper_body_pose, carrying the msgpack bytes LEGS'
 *                 RosBridge.publish_full_command builds.
 *   route (d)   : ZMQManager        <- a ZMQ `planner` frame on 127.0.0.1:5556,
 *                 carrying the bytes AORA's route-(d) publisher builds.
 *
 * Both payload streams are produced by AORA_v2
 * (`ops/bench/route_d_equivalence.py`), which also reads this program's CSV and
 * asserts. Everything the encoder takes from the input interface is recorded per
 * tick: the VR 3-point position/orientation the getters return (what
 * GatherVR3PointPosition/Orientation copy when 3-point control is on), the
 * has-VR flag, the encoder mode of each route's motion, the hand joints and the
 * MovementState handed to the planner.
 *
 * Run it in an isolated network namespace (`docker run --network none`): it
 * opens a DDS participant and a TCP socket, and neither must ever reach the sim
 * or the robot.
 *
 * Fixture (little-endian):
 *   "RDQ1" u32 n_records, then per record:
 *     u8 op, f64 seconds, u32 ros_len, ros bytes, u32 zmq_len, zmq bytes
 *   op 0 DELIVER : publish ros bytes (if any) and zmq bytes (if any), wait until
 *                  each interface has received them, tick each once, log, then
 *                  sleep `seconds` (the publish period).
 *   op 1 IDLE    : deliver nothing; tick both every 10 ms for `seconds`, logging
 *                  every tick (stale command / publisher kill).
 *   op 2 COMMAND : zmq bytes are a `command` frame; deliver, tick, log. (The AORA
 *                  fixture sends `rearm`/`ready` this way; a switch to
 *                  STREAMED_MOTION needs loaded reference motions, so ManagedMode
 *                  switches stay a live test.)
 *   op 3 KEY     : zmq bytes are deploy-terminal keys (e.g. "u", "y"), queued into
 *                  ZMQManager's stdin buffer exactly as typed; tick, log, then
 *                  sleep `seconds`.
 *
 * Every row also carries the manager's D-98 `stalled` flag and the index of the
 * fixture record it was logged under (`rec`).
 *
 * Output CSV: one row per (tick, route).
 */

// Standard and third-party headers first: the access hack below must not leak
// into them.
#include <algorithm>
#include <any>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <random>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <variant>
#include <vector>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <Eigen/Dense>
#include <msgpack.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/byte_multi_array.hpp>
#include <zmq.hpp>

// Test-only: read the managers' receive timestamps and the 3-point state.
#define private public
#define protected public
#include "input_interface/ros2_input_handler.hpp"
#include "input_interface/zmq_manager.hpp"
#undef private
#undef protected

namespace {

struct Record {
  uint8_t op = 0;
  double seconds = 0.0;
  std::vector<uint8_t> ros;
  std::vector<uint8_t> zmq;
};

template <typename T>
T read_le(std::ifstream& in) {
  T v{};
  in.read(reinterpret_cast<char*>(&v), sizeof(T));
  if (!in) throw std::runtime_error("fixture truncated");
  return v;
}

std::vector<Record> load_fixture(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot open " + path);
  char magic[4];
  in.read(magic, 4);
  if (std::string(magic, 4) != "RDQ1") throw std::runtime_error("bad magic");
  const auto n = read_le<uint32_t>(in);
  std::vector<Record> out(n);
  for (auto& r : out) {
    r.op = read_le<uint8_t>(in);
    r.seconds = read_le<double>(in);
    r.ros.resize(read_le<uint32_t>(in));
    in.read(reinterpret_cast<char*>(r.ros.data()), static_cast<std::streamsize>(r.ros.size()));
    r.zmq.resize(read_le<uint32_t>(in));
    in.read(reinterpret_cast<char*>(r.zmq.data()), static_cast<std::streamsize>(r.zmq.size()));
    if (!in) throw std::runtime_error("fixture truncated in a record");
  }
  return out;
}

/// One route's slice of the deploy state that handle_input mutates.
struct RouteState {
  MotionDataReader motion_reader;
  std::shared_ptr<MotionSequence> motion = std::make_shared<MotionSequence>();
  std::shared_ptr<const MotionSequence> current_motion;
  int current_frame = 0;
  OperatorState operator_state;
  bool reinitialize_heading = false;
  DataBuffer<HeadingState> heading;
  PlannerState planner_state;
  DataBuffer<MovementState> movement;
  std::mutex motion_mutex;

  RouteState() {
    motion->name = "planner_motion";
    motion->SetEncodeMode(0);
    current_motion = motion;
    operator_state.start = true;  // control already started, as mid-episode
    operator_state.play = true;
    planner_state.enabled = true;
    planner_state.initialized = true;
    movement.SetData(MovementState(0, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, -1.0, -1.0));
  }

  void tick(InputInterface& iface) {
    iface.update();
    iface.handle_input(motion_reader, current_motion, current_frame, operator_state,
                       reinitialize_heading, heading, /*has_planner=*/true, planner_state, movement,
                       motion_mutex);
  }
};

void write_row(std::ofstream& out, long tick, const char* route, double t, InputInterface& iface,
               RouteState& st, int vr_state, int stalled, size_t rec) {
  auto [has_vr, pos] = iface.GetVR3PointPosition();
  auto orn = iface.GetVR3PointOrientation().second;
  auto [has_l, lh] = iface.GetHandPose(true);
  auto [has_r, rh] = iface.GetHandPose(false);
  auto ms = st.movement.GetDataWithTime().data;
  out << tick << ',' << route << ',' << std::setprecision(17) << t << ',' << (has_vr ? 1 : 0) << ','
      << st.current_motion->GetEncodeMode() << ',' << vr_state << ',' << stalled;
  for (double v : pos) out << ',' << v;
  for (double v : orn) out << ',' << v;
  out << ',' << (has_l ? 1 : 0);
  for (double v : lh) out << ',' << v;
  out << ',' << (has_r ? 1 : 0);
  for (double v : rh) out << ',' << v;
  out << ',' << ms->locomotion_mode;
  for (double v : ms->movement_direction) out << ',' << v;
  for (double v : ms->facing_direction) out << ',' << v;
  out << ',' << ms->movement_speed << ',' << ms->height << ',' << rec << '\n';
}

void write_header(std::ofstream& out) {
  out << "tick,route,t,has_vr,encode_mode,vr_state,stalled";
  for (int i = 0; i < 9; ++i) out << ",p" << i;
  for (int i = 0; i < 12; ++i) out << ",q" << i;
  out << ",has_lh";
  for (int i = 0; i < 7; ++i) out << ",lh" << i;
  out << ",has_rh";
  for (int i = 0; i < 7; ++i) out << ",rh" << i;
  out << ",loco_mode,mv0,mv1,mv2,fc0,fc1,fc2,speed,height,rec\n";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: route_d_equivalence <fixture.bin> <out.csv>" << std::endl;
    return 2;
  }
  const auto records = load_fixture(argv[1]);
  std::ofstream out(argv[2]);
  write_header(out);

  rclcpp::init(0, nullptr);
  auto ros = std::make_unique<ROS2InputHandler>(true, "route_d_ros_handler");
  auto pub_node = rclcpp::Node::make_shared("route_d_legs_stub");
  auto ros_pub = pub_node->create_publisher<std_msgs::msg::ByteMultiArray>(
      "ControlPolicy/upper_body_pose", 10);

  zmq::context_t ctx(1);
  zmq::socket_t zpub(ctx, zmq::socket_type::pub);
  zpub.bind("tcp://127.0.0.1:5556");
  auto zmqm = std::make_unique<ZMQManager>("127.0.0.1", 5556);

  RouteState ros_st, zmq_st;
  const auto t0 = std::chrono::steady_clock::now();
  auto now_s = [&] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  };

  // The ROS route lives in encoder mode 1: its safety reset sets it (planner
  // already enabled), exactly as when the interface manager selects ROS2.
  ros->TriggerSafetyReset();
  ros_st.tick(*ros);

  auto publish_ros = [&](const std::vector<uint8_t>& bytes) {
    std_msgs::msg::ByteMultiArray msg;
    msg.data.assign(bytes.begin(), bytes.end());
    const auto before = ros->last_control_goal_time_ns_.load();
    for (int attempt = 0; attempt < 2000; ++attempt) {
      if (attempt % 50 == 0) ros_pub->publish(msg);  // re-send until discovery completes
      rclcpp::spin_some(pub_node);
      rclcpp::spin_some(ros->get_node());
      if (ros->last_control_goal_time_ns_.load() != before) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  };
  auto zmq_stamp = [&] {
    std::lock_guard<std::mutex> lock(zmqm->planner_mutex_);
    return zmqm->latest_planner_message_.timestamp;
  };
  auto publish_zmq = [&](const std::vector<uint8_t>& bytes, bool is_planner) {
    const auto before = zmq_stamp();
    for (int attempt = 0; attempt < 2000; ++attempt) {
      if (attempt % 50 == 0) zpub.send(zmq::buffer(bytes.data(), bytes.size()), zmq::send_flags::none);
      if (!is_planner) {
        // command frames are consumed by update(); give the subscriber thread time
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        return true;
      }
      if (zmq_stamp() != before) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  };

  long tick = 0;
  int failures = 0;
  for (size_t rec_idx = 0; rec_idx < records.size(); ++rec_idx) {
    const auto& r = records[rec_idx];
    if (r.op == 0 || r.op == 2) {
      if (!r.ros.empty() && !publish_ros(r.ros)) {
        std::cerr << "ROS message not received at tick " << tick << std::endl;
        ++failures;
      }
      if (!r.zmq.empty() && !publish_zmq(r.zmq, r.op == 0)) {
        std::cerr << "ZMQ frame not received at tick " << tick << std::endl;
        ++failures;
      }
      ros_st.tick(*ros);
      zmq_st.tick(*zmqm);
      const double t = now_s();
      write_row(out, tick, "ros", t, *ros, ros_st, -1, -1, rec_idx);
      write_row(out, tick, "zmq", t, *zmqm, zmq_st, static_cast<int>(zmqm->vr_state_),
                zmqm->stalled_ ? 1 : 0, rec_idx);
      ++tick;
      if (r.seconds > 0.0) {
        std::this_thread::sleep_for(std::chrono::duration<double>(r.seconds));
      }
    } else if (r.op == 1) {
      const double until = now_s() + r.seconds;
      while (now_s() < until) {
        ros_st.tick(*ros);
        zmq_st.tick(*zmqm);
        const double t = now_s();
        write_row(out, tick, "ros", t, *ros, ros_st, -1, -1, rec_idx);
        write_row(out, tick, "zmq", t, *zmqm, zmq_st, static_cast<int>(zmqm->vr_state_),
                zmqm->stalled_ ? 1 : 0, rec_idx);
        ++tick;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    } else if (r.op == 3) {
      for (uint8_t c : r.zmq) zmqm->PushStdinChar(static_cast<char>(c));
      ros_st.tick(*ros);
      zmq_st.tick(*zmqm);
      const double t = now_s();
      write_row(out, tick, "ros", t, *ros, ros_st, -1, -1, rec_idx);
      write_row(out, tick, "zmq", t, *zmqm, zmq_st, static_cast<int>(zmqm->vr_state_),
                zmqm->stalled_ ? 1 : 0, rec_idx);
      ++tick;
      if (r.seconds > 0.0) {
        std::this_thread::sleep_for(std::chrono::duration<double>(r.seconds));
      }
    } else {
      std::cerr << "unknown op " << int(r.op) << std::endl;
      return 2;
    }
  }
  out.flush();
  std::cout << "route_d_equivalence: " << tick << " ticks, " << failures << " delivery failures"
            << std::endl;
  zmqm.reset();
  ros.reset();
  rclcpp::shutdown();
  return failures == 0 ? 0 : 1;
}
