/**
 * @file zmq_manager.hpp
 * @brief Network-only input manager that switches between planner mode and
 *        streamed-motion mode, both driven by ZMQ topics.
 *
 * ZMQManager subscribes to **three** ZMQ topics on the same host:port:
 *
 *   Topic      | Purpose
 *   -----------|--------
 *   command    | High-level control (start / stop / mode switch / operator rearm).
 *              | Wire format: `{ start: bool, stop: bool, planner: bool, rearm?: bool, ready?: bool }`
 *   planner    | Per-frame locomotion commands (mode, movement, facing, speed, height,
 *              | optional upper-body / hand / VR data).  Active in PLANNER mode.
 *   pose       | Streamed motion frames (joint_pos, joint_vel, body_quat, …).
 *              | Active in STREAMED_MOTION mode, handled by an internal ZMQEndpointInterface.
 *
 * ## Mode Switching
 *
 * The `planner` field in the command message selects the mode:
 *   - `planner = true`  → PLANNER mode (movement commands from the planner topic).
 *   - `planner = false` → STREAMED_MOTION mode (pose data from the pose topic).
 *
 * On each mode switch, safety resets are triggered and the planner buffer is
 * cleared to prevent stale commands from leaking across modes.
 *
 * ## Planner Timeout: hold until a human rearms (AORA D-98)
 *
 * If no planner message arrives within 1 second (PLANNER_TIMEOUT) after the
 * stream has started, the manager enters an explicit STALLED state: locomotion
 * goes to IDLE on the current heading, and the arms (3-point pose, encoder mode
 * unchanged) and both hands hold the pose last APPLIED. Nothing ramps anywhere
 * and nothing jumps (BUG-137: the old ramp went to the deploy defaults, ~20 cm
 * below a table top; BUG-126: the hands stepped to the default in one tick).
 * While STALLED every planner message is consumed and ignored, so a publisher
 * that comes back -- or a new one -- cannot move the robot by itself.
 *
 * Only an operator leaves STALLED: the deploy key `u`, or a `command` frame
 * with `rearm: true` (sent only by an operator tool, never by a publisher's
 * normal stream). A rearm is refused unless a planner frame arrived within
 * REARM_STREAM_FRESH, so it cannot re-trip the watchdog on the next tick. After a
 * rearm nothing moves until the publisher's command moves: the first command is
 * latched as "here", and only a change from it starts a move, which ramps from
 * the held pose (arms: VR_RAMP_SECONDS smoothstep; hands: the same in joint
 * space); the heading is re-anchored so the first facing after a rearm means the
 * held heading (BUG-136: a restarted publisher re-commanded the start yaw and its
 * default grip and dropped a held cup). `O` stays the stop, at any time.
 *
 * The ready pose (kReadyVrPosition: wrists above the waist, elbows ~90 deg,
 * pointing forward -- frame 0 of every AORA demonstration) is the only home
 * target: the key `y` / `ready: true` ramps there over READY_RAMP_SECONDS while
 * STALLED (it stays STALLED); a planner message without `vr_position` ramps
 * there and holds it in encoder mode 1; a switch to STREAMED_MOTION ramps there
 * before it switches. The deploy defaults are only ever the start of a ramp-in
 * from encoder mode 0, because that is where mode 0 holds the arms.
 *
 * ## VR 3-point (encoder mode 1)
 *
 * A planner message carrying `vr_position[9]` (and optionally
 * `vr_orientation[12]`, `vr_compliance[3]`) asks for 3-point control. The
 * callback only records it; the input thread applies it (UpdateVr3Point). From
 * encoder mode 0 it ramps in from the defaults; between ramps the encoder
 * receives the message's values unmodified. Stop, emergency stop and a switch
 * back to PLANNER drop it at once.
 *
 * ## Keyboard Shortcuts (via stdin)
 *
 *   Key  | Action
 *   -----|-------
 *   O/o  | Emergency stop
 *   u/U  | Rearm after a planner timeout (D-98); refused without a live stream
 *   y/Y  | While stalled: move the arms to the ready pose (stays stalled)
 *   g/G, h/H | Left-hand compliance ±0.1
 *   b/B, v/V | Right-hand compliance ±0.1
 *   x/X, c/C | Hand max-close ratio ±0.1
 */

#ifndef ZMQ_MANAGER_HPP
#define ZMQ_MANAGER_HPP

#include <memory>
#include <vector>
#include <iostream>
#include <cstring>
#include <cmath>
#include <array>
#include <thread>
#include <chrono>
#include <mutex>
#include <algorithm>

#include "input_interface.hpp"
#include "input_command.hpp"
#include "zmq_endpoint_interface.hpp"
#include "zmq_packed_message_subscriber.hpp"
#include "../localmotion_kplanner.hpp"  // For LocomotionMode enum
#include "../math_utils.hpp"  // For normalize_vector

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/**
 * @class ZMQManager
 * @brief InputInterface that manages two ZMQ-driven modes:
 *        PLANNER (locomotion commands) and STREAMED_MOTION (pose data).
 *
 * Internally owns a ZMQEndpointInterface for streamed-motion mode and two
 * ZMQPackedMessageSubscriber instances for the command and planner topics.
 */
class ZMQManager : public InputInterface {
  public:
    static constexpr bool DEBUG_LOGGING = false;

    /// The deploy's VR 3-point defaults (`InputInterface::GetVR3PointPosition`
    /// returns these whenever 3-point control is off). The callback fills an
    /// omitted `vr_orientation` with them, and a ramp-in from encoder mode 0 starts
    /// on them, because they are close to where mode 0 holds the arms. Never a
    /// target: they put the wrists ~20 cm below a table top (AORA BUG-137).
    static constexpr std::array<double, 9> kDefaultVrPosition = {
        0.0903,  0.1615, -0.2411,   // left wrist xyz
        0.1280, -0.1522, -0.2461,   // right wrist xyz
        0.0241, -0.0081,  0.4028};  // head xyz
    static constexpr std::array<double, 12> kDefaultVrOrientation = {
        0.7295,  0.3145,  0.5533, -0.2506,   // left quat (w,x,y,z)
        0.7320, -0.2639,  0.5395,  0.3217,   // right quat (w,x,y,z)
        0.9991,  0.011,   0.0402, -0.0002};  // head quat (w,x,y,z)

    /// The ready pose (AORA D-98), the only home target: the 3-point form of
    /// frame 0 of every AORA demonstration -- wrists at (0.15, +-0.20, 0.12) m in
    /// the pelvis frame, identity rotation (fingers forward, palms in), head at the
    /// identity -- plus the ROS route's offsets (0.18, -+0.025, 0) / (0, 0, 0.35).
    /// Elbows ~84 deg, the 3-point points 12 cm above the pelvis origin (18 cm
    /// above the `red_cup_to_tray_pick` table top when standing). NVIDIA's
    /// LATENT_START_POSE decodes to within 4-5 cm and 9-13 deg of it. Derived by
    /// AORA_v2 `ops/bench/ready_pose.py`; same numbers as
    /// `aora2.runtime.vr3point_route.READY_VR_POSITION`.
    static constexpr std::array<double, 9> kReadyVrPosition = {
        0.33,  0.175, 0.12,   // left point xyz
        0.33, -0.175, 0.12,   // right point xyz
        0.0,   0.0,   0.35};  // head xyz
    static constexpr std::array<double, 12> kReadyVrOrientation = {
        1.0, 0.0, 0.0, 0.0,   // left quat (w,x,y,z)
        1.0, 0.0, 0.0, 0.0,   // right quat (w,x,y,z)
        1.0, 0.0, 0.0, 0.0};  // head quat (w,x,y,z)

    /// Every arm move that is not a live command ramps over this many wall-clock
    /// seconds on a smoothstep (BUG-125): entering 3-point control, the move after
    /// a rearm, a VR-less message's ramp to the ready pose, the hands after a rearm.
    static constexpr double VR_RAMP_SECONDS = 2.0;
    /// The operator's "go to ready" from wherever the arms are held, which can be
    /// 30-40 cm away (peak 3-point speed 1.5 * d / T, ~0.2 m/s for 40 cm).
    static constexpr double READY_RAMP_SECONDS = 3.0;
    /// A rearm needs a planner frame at most this old, or the watchdog would trip
    /// again on the next tick (D-98).
    static constexpr std::chrono::milliseconds REARM_STREAM_FRESH{250};
    /// After a rearm, a command "moves" once it leaves the first post-rearm command
    /// by more than these (3-point position per point, orientation per point, any
    /// hand joint). Below them the held pose stays held.
    static constexpr double LATCH_POSITION_M = 0.002;
    static constexpr double LATCH_ANGLE_RAD = 0.0175;  // 1 deg
    static constexpr double LATCH_HAND_RAD = 0.05;

    /// OFF: encoder mode 0. RAMP_IN: blending to the live command. ACTIVE: the
    /// live command, unmodified. RAMP_HOME: blending to the ready pose. HOLD: a
    /// fixed applied pose in mode 1 (stalled, at the ready pose, or latched after
    /// a rearm until the command moves).
    enum class VrState { OFF, RAMP_IN, ACTIVE, RAMP_HOME, HOLD };

    enum class ManagedMode {
      PLANNER = 0,         // Planner-only mode (self-managed planner topic)
      STREAMED_MOTION = 1  // ZMQ streamed motion mode (pose topic via ZMQEndpointInterface)
    };

    ZMQManager(
      const std::string& zmq_host,
      int zmq_port,
      const std::string& pose_topic = "pose",
      const std::string& command_topic = "command",
      const std::string& planner_topic = "planner",
      bool zmq_conflate = false,
      bool zmq_verbose = false
    ) : InputInterface(), 
        zmq_host_(zmq_host), 
        zmq_port_(zmq_port), 
        pose_topic_(pose_topic),
        command_topic_(command_topic),
        planner_topic_(planner_topic),
        zmq_conflate_(zmq_conflate), 
        zmq_verbose_(zmq_verbose) {
      
      type_ = InputType::NETWORK;
      active_mode_ = ManagedMode::PLANNER;  // Default to planner mode
      
      // Create pose interface (for streamed motion mode)
      pose_interface_ = std::make_unique<ZMQEndpointInterface>(
        zmq_host_, zmq_port_, pose_topic_, zmq_conflate_, zmq_verbose_
      );
      
      // Create command subscriber
      command_subscriber_ = std::make_unique<ZMQPackedMessageSubscriber>(
        zmq_host_, zmq_port_, command_topic_,
        /*timeout_ms=*/100,
        zmq_verbose_,
        /*use_conflate=*/false,
        /*rcv_hwm=*/3
      );
      
      command_subscriber_->SetOnDecodedMessage(
        [this](const std::string& topic,
               const ZMQPackedMessageSubscriber::DecodedHeader& hdr,
               const std::vector<ZMQPackedMessageSubscriber::BufferView>& bufs) {
          this->OnCommandReceived(topic, hdr, bufs);
        }
      );
      
      command_subscriber_->Start();
      
      // Create planner subscriber
      planner_subscriber_ = std::make_unique<ZMQPackedMessageSubscriber>(
        zmq_host_, zmq_port_, planner_topic_,
        /*timeout_ms=*/100,
        zmq_verbose_,
        /*use_conflate=*/false, 
        /*rcv_hwm=*/3
      );
      
      planner_subscriber_->SetOnDecodedMessage(
        [this](const std::string& topic,
               const ZMQPackedMessageSubscriber::DecodedHeader& hdr,
               const std::vector<ZMQPackedMessageSubscriber::BufferView>& bufs) {
          this->OnPlannerReceived(topic, hdr, bufs);
        }
      );
      
      planner_subscriber_->Start();
      
      std::cout << "[ZMQManager] Initialized (default: PLANNER mode)" << std::endl;
      std::cout << "  - Host: " << zmq_host_ << ":" << zmq_port_ << std::endl;
      std::cout << "  - Command topic: '" << command_topic_ << "' (start/stop/mode)" << std::endl;
      std::cout << "    Format: { start: bool, stop: bool, planner: bool, rearm?: bool, ready?: bool }" << std::endl;
      std::cout << "  - D-98: a planner timeout STALLS (holds pose); rearm with key 'u' or command rearm" << std::endl;
      std::cout << "  - Planner topic: '" << planner_topic_ << "' (movement)" << std::endl;
      std::cout << "  - Pose topic: '" << pose_topic_ << "' (streamed motion)" << std::endl;
    }
    
    ~ZMQManager() {
      if (command_subscriber_) command_subscriber_->Stop();
      if (planner_subscriber_) planner_subscriber_->Stop();
    }

    void update() override {
      // Reset per-frame flags
      emergency_stop_ = false;
      start_control_ = false;
      stop_control_ = false;
      rearm_request_ = false;
      ready_request_ = false;
      
      // Handle stdin shortcuts
      char ch;
      while (ReadStdinChar(ch)) {
        bool is_manager_key = false;
        switch (ch) {
          case 'o':
          case 'O':
            emergency_stop_ = true;
            is_manager_key = true;
            std::cout << "[ZMQManager] EMERGENCY STOP (O/o)" << std::endl;
            break;
          // D-98 operator keys: only a person at this terminal (or the command
          // topic's rearm/ready fields) can leave the stalled state.
          case 'u':
          case 'U':
            rearm_request_ = true;
            rearm_source_ = "key 'u'";
            is_manager_key = true;
            break;
          case 'y':
          case 'Y':
            ready_request_ = true;
            ready_source_ = "key 'y'";
            is_manager_key = true;
            break;
          // Global compliance controls - work across ALL modes
          case 'g':
          case 'G':
            // Increase left hand compliance by 0.1
            AdjustLeftHandCompliance(0.1);
            is_manager_key = true;
            break;
          case 'h':
          case 'H':
            // Decrease left hand compliance by 0.1
            AdjustLeftHandCompliance(-0.1);
            is_manager_key = true;
            break;
          case 'b':
          case 'B':
            // Increase right hand compliance by 0.1
            AdjustRightHandCompliance(0.1);
            is_manager_key = true;
            break;
          case 'v':
          case 'V':
            // Decrease right hand compliance by 0.1
            AdjustRightHandCompliance(-0.1);
            is_manager_key = true;
            break;
          // Global hand max close ratio controls (x/c keys)
          case 'x':
          case 'X':
            // Increase max close ratio by 0.1 (allow hands to close more)
            AdjustMaxCloseRatio(0.1);
            is_manager_key = true;
            break;
          case 'c':
          case 'C':
            // Decrease max close ratio by 0.1 (keep hands more open)
            AdjustMaxCloseRatio(-0.1);
            is_manager_key = true;
            break;
        }

        // Pass other keys to pose interface (only in streamed motion mode)
        if (!is_manager_key && active_mode_ == ManagedMode::STREAMED_MOTION && pose_interface_) {
          pose_interface_->PushStdinChar(ch);
        }
      }

      bool trigger_zmq_toggle = false;

      // A STREAMED_MOTION switch deferred until the arms reached the ready pose
      // (D-98, BUG-137c) happens here, once they have.
      if (pending_streamed_switch_ && active_mode_ == ManagedMode::PLANNER &&
          vr_state_ == VrState::HOLD && vr_at_ready_) {
        pending_streamed_switch_ = false;
        std::cout << "[ZMQManager] D-98: at the ready pose, switching to STREAMED MOTION now"
                  << std::endl;
        SwitchManagedMode(ManagedMode::STREAMED_MOTION, trigger_zmq_toggle);
      }

      // Translate received command to control flags and handle mode switching
      {
        std::lock_guard<std::mutex> lock(command_mutex_);
        if (latest_command_.valid) {
          // Set control flags (already accumulated in callback)
          if (latest_command_.start) {
            start_control_ = true;
          }
          if (latest_command_.stop) {
            stop_control_ = true;
          }
          if (command_rearm_) {
            rearm_request_ = true;
            rearm_source_ = "command rearm";
          }
          if (command_ready_) {
            ready_request_ = true;
            ready_source_ = "command ready";
          }
          command_rearm_ = false;
          command_ready_ = false;

          // Handle mode switching
          ManagedMode new_mode = latest_command_.planner ? ManagedMode::PLANNER : ManagedMode::STREAMED_MOTION;

          if (new_mode == ManagedMode::PLANNER && pending_streamed_switch_) {
            pending_streamed_switch_ = false;
            std::cout << "[ZMQManager] D-98: STREAMED switch cancelled (planner=true)" << std::endl;
          }
          if (new_mode != active_mode_) {
            if (new_mode == ManagedMode::STREAMED_MOTION && stalled_) {
              // Leaving STALLED takes a rearm; a mode switch is not one.
              std::cout << "[ZMQManager] D-98: STREAMED switch refused while stalled "
                           "(rearm with 'u' first, or stop)" << std::endl;
            } else if (new_mode == ManagedMode::STREAMED_MOTION &&
                       vr_state_ != VrState::OFF && !(vr_state_ == VrState::HOLD && vr_at_ready_)) {
              // The streamed motion takes the arms over at once, so hand them over
              // from the ready pose rather than from wherever the planner left them
              // (BUG-137c: a 7 cm step into the table from a reach pose).
              if (!pending_streamed_switch_) {
                pending_streamed_switch_ = true;
                std::cout << "[ZMQManager] D-98: STREAMED switch deferred; ramping the arms "
                             "to the ready pose first" << std::endl;
              }
            } else {
              SwitchManagedMode(new_mode, trigger_zmq_toggle);
            }
          }

          // Clear valid flag - next callback will start fresh accumulation
          latest_command_.valid = false;
        }
      }

      // Update active interface based on mode
      if (active_mode_ == ManagedMode::STREAMED_MOTION && pose_interface_) {
        // In streamed motion mode: update pose interface
        pose_interface_->update();
        if (trigger_zmq_toggle) {
          pose_interface_->TriggerZMQToggle();
          std::cout << "[ZMQManager] ZMQ streaming enabled" << std::endl;
        }
      }
    }

    /// Perform a ManagedMode switch (a safety reset in both directions).
    void SwitchManagedMode(ManagedMode new_mode, bool& trigger_zmq_toggle) {
      // A mode switch is a safety reset: whatever 3-point pose the planner
      // last applied must not survive into the other mode, or back (BUG-125).
      ResetVr3Point();
      // ...and nor may the edge memory. handlePlannerInput (where the edge is
      // detected and the encoder switched) does not run in STREAMED mode, so a
      // stale `true` here hid the enable edge on the way back: the state machine
      // reported "tracking" while the encoder stayed in mode 0 for the rest of
      // the session (AORA BUG-138). The return path re-initialises the planner
      // motion in encoder mode 0, which is what `false` means.
      last_has_vr_3point_control_ = false;

      // Trigger safety reset on mode switch
      TriggerSafetyReset();
      if (pose_interface_) {
        pose_interface_->TriggerSafetyReset();
      }

      if (new_mode == ManagedMode::PLANNER) {
        std::cout << "[ZMQManager] Switched to: PLANNER mode (safety reset)" << std::endl;
        std::lock_guard<std::mutex> planner_lock(planner_mutex_);
        if (latest_planner_message_.valid) {
          constexpr auto PLANNER_MESSAGE_TIMEOUT = std::chrono::milliseconds(100);
          auto time_since_last_planner = std::chrono::steady_clock::now() - latest_planner_message_.timestamp;
          if (time_since_last_planner < PLANNER_MESSAGE_TIMEOUT) {
            // Valid planner message within timeout - use it
            // Update upper body control state based on this message
            has_upper_body_control_ = latest_planner_message_.upper_body_position.has_value();
          }
        }
      } else {
        std::cout << "[ZMQManager] Switched to: STREAMED MOTION mode (safety reset)" << std::endl;
        trigger_zmq_toggle = true;

        // Clear planner buffer when switching away from planner mode
        {
          std::lock_guard<std::mutex> lock(planner_mutex_);
          latest_planner_message_.valid = false;
          latest_planner_message_.timestamp = {};
          is_planner_ready_ = false;
          switch_from_teleop_to_planner_ = true;
        }
        std::cout << "[ZMQManager] Cleared planner buffer" << std::endl;
      }
      active_mode_ = new_mode;
    }

    void handle_input(MotionDataReader& motion_reader,
                      std::shared_ptr<const MotionSequence>& current_motion,
                      int& current_frame,
                      OperatorState& operator_state,
                      bool& reinitialize_heading,
                      DataBuffer<HeadingState>& heading_state_buffer,
                      bool has_planner,
                      PlannerState& planner_state,
                      DataBuffer<MovementState>& movement_state_buffer,
                      std::mutex& current_motion_mutex) override {
      if (!has_planner) {
        std::cerr << "[ZMQCommandManager ERROR] Planner not available in planner mode" << std::endl;
        operator_state.stop = true;
        return;
      }
      // Emergency stop
      if (emergency_stop_) {
        operator_state.stop = true;
        if (planner_state.enabled) {
          planner_state.enabled = false;
          planner_state.initialized = false;
        }
        
        // Clear planner buffer on emergency stop
        {
          std::lock_guard<std::mutex> lock(planner_mutex_);
          latest_planner_message_.valid = false;
          latest_planner_message_.timestamp = {};
        }
        // Clear upper body control state
        has_upper_body_control_ = false;
        
        // Clear hand joints control state
        ResetHands();

        // Clear VR 3-point state (BUG-125) and any stall (D-98): control is
        // ending, so no ramp and nothing left to rearm
        ResetVr3Point();
        
        return;
      }

      // Handle stop control
      if (stop_control_) {
        operator_state.stop = true;
        if (planner_state.enabled) {
          planner_state.enabled = false;
          planner_state.initialized = false;
        }
        
        // Clear planner buffer on stop
        {
          std::lock_guard<std::mutex> lock(planner_mutex_);
          latest_planner_message_.valid = false;
          latest_planner_message_.timestamp = {};
        }
        // Clear upper body control state
        has_upper_body_control_ = false;
        
        // Clear hand joints control state
        ResetHands();

        // Clear VR 3-point state (BUG-125) and any stall (D-98): control is
        // ending, so no ramp and nothing left to rearm
        ResetVr3Point();
      }

      // Delegate based on current mode
      if (active_mode_ == ManagedMode::PLANNER) {
        // Planner mode: handle planner input ourselves
        handlePlannerInput(motion_reader, current_motion, current_frame,
                          operator_state, reinitialize_heading,
                          heading_state_buffer,
                          has_planner, planner_state, movement_state_buffer,
                          current_motion_mutex);
      } else {
        // Streamed motion mode: delegate to pose interface
        if (pose_interface_) {
          pose_interface_->handle_input(motion_reader, current_motion, current_frame,
                                       operator_state, reinitialize_heading,
                                       heading_state_buffer,
                                       has_planner, planner_state, movement_state_buffer,
                                       current_motion_mutex);
        }
      }
    }

    // Forward getters to pose interface when in streamed motion mode
    bool HasVR3PointControl() const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION || (!is_planner_ready_ && switch_from_teleop_to_planner_)) && pose_interface_) {
        return pose_interface_->HasVR3PointControl();
      }
      return has_vr_3point_control_;
    }

    bool HasHandJoints() const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION || (!is_planner_ready_ && switch_from_teleop_to_planner_)) && pose_interface_) {
        return pose_interface_->HasHandJoints();
      }
      return has_hand_joints_;
    }

    bool HasExternalTokenState() const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION || (!is_planner_ready_ && switch_from_teleop_to_planner_)) && pose_interface_) {
        return pose_interface_->HasExternalTokenState();
      }
      return has_external_token_state_;
    }

    std::pair<bool, std::array<double, 9>> GetVR3PointPosition() const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION || (!is_planner_ready_ && switch_from_teleop_to_planner_)) && pose_interface_) {
        return pose_interface_->GetVR3PointPosition();
      }
      return InputInterface::GetVR3PointPosition();
    }

    std::pair<bool, std::array<double, 12>> GetVR3PointOrientation() const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION || (!is_planner_ready_ && switch_from_teleop_to_planner_)) && pose_interface_) {
        return pose_interface_->GetVR3PointOrientation();
      }
      return InputInterface::GetVR3PointOrientation();
    }

    std::array<double, 3> GetVR3PointCompliance() const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION || (!is_planner_ready_ && switch_from_teleop_to_planner_)) && pose_interface_) {
        return pose_interface_->GetVR3PointCompliance();
      }
      return InputInterface::GetVR3PointCompliance();
    }

    std::pair<bool, std::array<double, 7>> GetHandPose(bool is_left) const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION || (!is_planner_ready_ && switch_from_teleop_to_planner_)) && pose_interface_) {
        return pose_interface_->GetHandPose(is_left);
      }
      return InputInterface::GetHandPose(is_left);
    }

    std::pair<bool, std::vector<double>> GetExternalTokenState() const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION || (!is_planner_ready_ && switch_from_teleop_to_planner_)) && pose_interface_) {
        return pose_interface_->GetExternalTokenState();
      }
      return InputInterface::GetExternalTokenState();
    }

    std::optional<std::chrono::steady_clock::time_point> GetLastUpdateTime() const override {
      if ((active_mode_ == ManagedMode::STREAMED_MOTION) && pose_interface_) {
        return pose_interface_->GetLastUpdateTime();
      }
      return InputInterface::GetLastUpdateTime();
    }

  private:
    // Handle planner mode input (similar to GamepadManager::handleGamepadPlannerInput)
    void handlePlannerInput(MotionDataReader& motion_reader,
                           std::shared_ptr<const MotionSequence>& current_motion,
                           int& current_frame,
                           OperatorState& operator_state,
                           bool& reinitialize_heading,
                           DataBuffer<HeadingState>& heading_state_buffer,
                           bool has_planner,
                           PlannerState& planner_state,
                           DataBuffer<MovementState>& movement_state_buffer,
                           std::mutex& current_motion_mutex) {
      
      // Handle safety reset from interface manager (same as GamepadManager)
      if (CheckAndClearSafetyReset()) {
        {
          std::lock_guard<std::mutex> lock(current_motion_mutex);
          operator_state.play = false;
        }
        if (operator_state.start) {
          if (planner_state.enabled && planner_state.initialized) {
            // Planner is already on, keep it as is (don't touch initialized flag)
            {
              std::lock_guard<std::mutex> lock(current_motion_mutex);
              if (current_motion->GetEncodeMode() == 1) {
                current_motion->SetEncodeMode(0);
              }
              operator_state.play = true;
            }
            // The planner never stopped, so it is ready now. Leaving this false
            // kept every getter forwarding to the pose interface's stale
            // streamed-mode state for the rest of the session (BUG-125 audit).
            is_planner_ready_ = true;
            std::cout << "[ZMQManager] Safety reset: Planner kept enabled with current state" << std::endl;
          } else {
            // Planner was disabled, set initial movement state
            movement_state_buffer.SetData(MovementState(static_cast<int>(LocomotionMode::IDLE), 
                                                        {0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, -1.0f, -1.0f));

            // Now enable planner
            planner_state.enabled = true;
            std::cout << "[ZMQManager] Planner enabled" << std::endl;

            // Wait for planner to be initialized with timeout (5 seconds)
            auto wait_start = std::chrono::steady_clock::now();
            constexpr auto PLANNER_INIT_TIMEOUT = std::chrono::seconds(5);
            while (planner_state.enabled) {
              {
                std::lock_guard<std::mutex> lock(current_motion_mutex);
                if (current_motion->name == "planner_motion") {
                  break;
                }
              }
              std::this_thread::sleep_for(std::chrono::milliseconds(100));
              auto elapsed = std::chrono::steady_clock::now() - wait_start;
              if (elapsed > PLANNER_INIT_TIMEOUT) {
                std::cerr << "[ZMQCommandManager ERROR] Planner initialization timeout after 5 seconds" << std::endl;
                operator_state.stop = true;
                return;
              }
              std::cout << "[ZMQManager] Waiting for planner to be initialized" << std::endl;
            }

            // Check if planner is enabled and initialized
            if (!planner_state.enabled || !planner_state.initialized) {
              std::cerr << "[ZMQCommandManager ERROR] Planner failed to initialize. Stopping control." << std::endl;
              operator_state.stop = true;
              return;
            }

            is_planner_ready_ = true;

            // Play motion. 3-point control was reset with the mode switch, so the
            // encoder starts in mode 0 whatever planner_motion carried before.
            {
              std::lock_guard<std::mutex> lock(current_motion_mutex);
              if (current_motion->GetEncodeMode() == 1) {
                current_motion->SetEncodeMode(0);
              }
              operator_state.play = true;
            }
          }
        }
        return;
      }

      // Handle start control
      if (start_control_ && !operator_state.start) {
        operator_state.start = true;
        facing_offset_yaw_ = 0.0;  // the heading is re-initialised below
        {
          std::lock_guard<std::mutex> lock(current_motion_mutex);
          operator_state.play = false;
          reinitialize_heading = true;
        }

        // Ensure planner is enabled
        if (!planner_state.enabled) {
          planner_state.enabled = true;
          std::cout << "[ZMQManager] Planner enabled" << std::endl;
        }
        
        // Wait for initialization
        auto wait_start = std::chrono::steady_clock::now();
        constexpr auto PLANNER_INIT_TIMEOUT = std::chrono::seconds(5);
        while (planner_state.enabled) {
          {
            std::lock_guard<std::mutex> lock(current_motion_mutex);
            if (current_motion->name == "planner_motion") {
              std::cout << "[ZMQManager] motion name is planner_motion" << std::endl;
              break;
            }
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
          auto elapsed = std::chrono::steady_clock::now() - wait_start;
          if (elapsed > PLANNER_INIT_TIMEOUT) {
            std::cerr << "[ZMQCommandManager ERROR] Planner initialization timeout" << std::endl;
            operator_state.stop = true;
            return;
          }
          std::cout << "[ZMQManager] Waiting for planner to be initialized" << std::endl;
        }
        
        // Check if planner is enabled and initialized
        if (!planner_state.enabled || !planner_state.initialized) {
          std::cerr << "[ZMQCommandManager ERROR] Planner failed to initialize. Stopping control." << std::endl;
          operator_state.stop = true;
          return;
        }
        
        is_planner_ready_ = true;

        {
          std::lock_guard<std::mutex> lock(current_motion_mutex);
          operator_state.play = true;
        }
      }

      // Apply planner commands if planner is ready
      if (planner_state.enabled && planner_state.initialized) {
        std::lock_guard<std::mutex> lock(planner_mutex_);
        const auto now = std::chrono::steady_clock::now();

        // Operator actions (D-98): rearm and go-to-ready, from the deploy keys or
        // the command topic. Handled first so a rearm and a frame in the same
        // tick are ordered the obvious way.
        if (rearm_request_) {
          HandleRearm(now);
        }
        if (ready_request_) {
          HandleReadyRequest(now);
        }

        // What this tick asks of 3-point control; applied after the branch below.
        const std::array<double, 9>* vr_target_position = nullptr;
        const std::array<double, 12>* vr_target_orientation = nullptr;
        bool vr_release = false;
        
        // Check for planner timeout (1 second)
        constexpr auto PLANNER_TIMEOUT = std::chrono::milliseconds(1000);
        auto time_since_last_planner = now - latest_planner_message_.timestamp;
        
        if (stalled_) {
          // D-98: holding for an operator. Frames are consumed and ignored -- a
          // publisher that resumes, or a new one, must not move anything -- but
          // their receive time is kept: HandleRearm needs a live stream.
          latest_planner_message_.valid = false;

        } else if (latest_planner_message_.valid) {
          planner_stream_seen_ = true;
          // Valid planner message within timeout - use it
          // Update upper body control state based on this message
          has_upper_body_control_ = latest_planner_message_.upper_body_position.has_value();

          // Hands: applied here, on the input thread (D-98), so a stall can hold
          // them and a rearm can latch and ramp them. A message without a hand
          // leaves that hand where it is.
          if (latest_planner_message_.left_hand_joints.has_value()) {
            ApplyHandCommand(left_hand_ch_, *latest_planner_message_.left_hand_joints, now, "left");
          }
          if (latest_planner_message_.right_hand_joints.has_value()) {
            ApplyHandCommand(right_hand_ch_, *latest_planner_message_.right_hand_joints, now, "right");
          }

          // A message with vr_position asks for 3-point control; one without
          // asks to leave it (through the ramp to the ready pose, never a step).
          if (latest_planner_message_.vr_position.has_value()) {
            vr_target_position = &latest_planner_message_.vr_position.value();
            vr_target_orientation = &latest_planner_message_.vr_orientation;
          } else {
            vr_release = true;
          }

          std::array<double, 3> movement = latest_planner_message_.movement;
          std::array<double, 3> facing = latest_planner_message_.facing;
          if (facing_reanchor_pending_) {
            // The first facing after a rearm means "the heading the robot holds"
            // (BUG-136): a restarted publisher starts from (1,0,0), the start yaw.
            const auto held = movement_state_buffer.GetDataWithTime().data->facing_direction;
            double d = std::atan2(held[1], held[0]) - std::atan2(facing[1], facing[0]);
            facing_offset_yaw_ = std::atan2(std::sin(d), std::cos(d));
            facing_reanchor_pending_ = false;
            std::cout << "[ZMQManager] D-98: heading re-anchored, publisher facing + "
                      << facing_offset_yaw_ * 180.0 / M_PI << " deg = held heading" << std::endl;
          }
          if (facing_offset_yaw_ != 0.0) {
            // Only after a rearm; a live stream passes through bit for bit.
            movement = RotateYaw(movement, facing_offset_yaw_);
            facing = RotateYaw(facing, facing_offset_yaw_);
          }

          MovementState mode_state(
            latest_planner_message_.mode,
            movement,
            facing,
            latest_planner_message_.speed,
            latest_planner_message_.height
          );

          if (is_squat_motion_mode(static_cast<LocomotionMode>(mode_state.locomotion_mode))) {
            if (mode_state.height < 0.2) mode_state.height = 0.2;
          }
          if (is_static_motion_mode(static_cast<LocomotionMode>(mode_state.locomotion_mode))) {
            mode_state.movement_speed = -1.0f;
          }

          // normalize facing direction and movement direction
          mode_state.facing_direction = normalize_vector_d(mode_state.facing_direction);
          mode_state.movement_direction = normalize_vector_d(mode_state.movement_direction);

          movement_state_buffer.SetData(mode_state);
          
          if constexpr (DEBUG_LOGGING) {
            std::cout << "[ZMQManager] Planner command: mode=" << latest_planner_message_.mode 
                      << ", speed=" << latest_planner_message_.speed << std::endl;
          }

          // Clear planner buffer to avoid using stale data
          latest_planner_message_.valid = false;

        } else if (time_since_last_planner >= PLANNER_TIMEOUT && planner_stream_seen_) {
          // Planner timeout after the stream had started: STALLED (D-98).
          has_upper_body_control_ = false;

          auto current_facing = movement_state_buffer.GetDataWithTime().data->facing_direction;
          MovementState idle_state(
            static_cast<int>(LocomotionMode::IDLE),
            {0.0f, 0.0f, 0.0f},
            current_facing,
            -1.0f,
            -1.0f
          );
          movement_state_buffer.SetData(idle_state);
          
          std::cout << "[ZMQManager] Planner timeout ("
                    << std::chrono::duration_cast<std::chrono::milliseconds>(time_since_last_planner).count()
                    << "ms) - reset to IDLE and cleared buffer" << std::endl;
          EnterStall();
          latest_planner_message_.valid = false;
          latest_planner_message_.timestamp = {};
        }

        if (pending_streamed_switch_) {
          // Deferred STREAMED switch: live targets no longer apply; go home first.
          vr_target_position = nullptr;
          vr_target_orientation = nullptr;
          vr_release = true;
        }
        UpdateVr3Point(now, vr_target_position, vr_target_orientation, vr_release);
        TickHands(now);
      }

      if (has_vr_3point_control_ && !last_has_vr_3point_control_) {
        std::cout << "[ZMQManager] VR 3-point control enabled" << std::endl;
        std::lock_guard<std::mutex> lock(current_motion_mutex);
        if (current_motion->GetEncodeMode() >= 0) {
              current_motion->SetEncodeMode(1);
        }
      }
      else if (!has_vr_3point_control_ && last_has_vr_3point_control_) {
        std::cout << "[ZMQManager] VR 3-point control disabled" << std::endl;
        std::lock_guard<std::mutex> lock(current_motion_mutex);
        if (current_motion->GetEncodeMode() >= 0) {
              current_motion->SetEncodeMode(0);
        }
      }
      last_has_vr_3point_control_ = has_vr_3point_control_;
    }

    // ------------------------------------------------------------------
    // D-98: stall, rearm, ready pose. Input thread only.
    // ------------------------------------------------------------------

    /// Planner timeout: hold the applied arm pose, the hands and the heading.
    void EnterStall() {
      stalled_ = true;
      if (vr_state_ != VrState::OFF) {
        // Freeze whatever was applied last, mid-ramp or not (vr_at_ready_ stays
        // true only if it was already holding the ready pose). The encoder mode
        // is untouched, so there is no edge and no step.
        vr_state_ = VrState::HOLD;
      }
      for (auto* h : {&left_hand_ch_, &right_hand_ch_}) {
        h->ramping = false;  // freeze mid-ramp too: applied stays as last written
        h->await_change = false;
      }
      vr_await_change_ = false;
      facing_reanchor_pending_ = false;
      if (pending_streamed_switch_) {
        pending_streamed_switch_ = false;
        std::cout << "[ZMQManager] D-98: deferred STREAMED switch cancelled by the stall" << std::endl;
      }
      std::cout << "[ZMQManager] D-98: STALLED - holding the last applied arm pose ("
                << (vr_state_ == VrState::OFF ? "encoder mode 0" : "3-point, encoder mode 1")
                << "), hands and heading. Nothing moves until an operator rearms "
                   "(deploy key 'u' or command rearm) with a live planner stream; "
                   "'y' moves to the ready pose; 'O' stops." << std::endl;
    }

    void HandleRearm(std::chrono::steady_clock::time_point now) {
      if (!stalled_) {
        std::cout << "[ZMQManager] D-98: rearm (" << rearm_source_ << ") ignored: not stalled"
                  << std::endl;
        return;
      }
      if (vr_state_ == VrState::RAMP_HOME) {
        std::cout << "[ZMQManager] D-98: rearm (" << rearm_source_
                  << ") refused: the ramp to the ready pose is still running" << std::endl;
        return;
      }
      const auto stamp = latest_planner_message_.timestamp;
      if (stamp == std::chrono::steady_clock::time_point{} || now - stamp > REARM_STREAM_FRESH) {
        std::cout << "[ZMQManager] D-98: rearm (" << rearm_source_
                  << ") refused: no live planner stream (need a frame within "
                  << REARM_STREAM_FRESH.count() << " ms)" << std::endl;
        return;
      }
      stalled_ = false;
      // Nothing moves until the command does; then every move ramps from the
      // held pose. The heading is re-anchored on the first frame.
      vr_await_change_ = true;
      vr_latch_set_ = false;
      for (auto* h : {&left_hand_ch_, &right_hand_ch_}) {
        h->await_change = true;
        h->latch_set = false;
      }
      facing_reanchor_pending_ = true;
      std::cout << "[ZMQManager] D-98: REARMED by operator (" << rearm_source_
                << ") - holding until the publisher's command moves; every move ramps from "
                   "the held pose" << std::endl;
    }

    void HandleReadyRequest(std::chrono::steady_clock::time_point now) {
      if (!stalled_) {
        std::cout << "[ZMQManager] D-98: go-to-ready (" << ready_source_
                  << ") refused: only while stalled" << std::endl;
        return;
      }
      if (vr_state_ == VrState::HOLD && vr_at_ready_) {
        std::cout << "[ZMQManager] D-98: already at the ready pose" << std::endl;
        return;
      }
      BeginVrRamp(VrState::RAMP_HOME, now, READY_RAMP_SECONDS);
      std::cout << "[ZMQManager] D-98: moving the arms to the ready pose over "
                << READY_RAMP_SECONDS << " s (" << ready_source_ << "); still stalled, "
                << "hands held" << std::endl;
    }

    static std::array<double, 3> RotateYaw(const std::array<double, 3>& v, double yaw) {
      const double c = std::cos(yaw), s = std::sin(yaw);
      return {c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]};
    }

    /// True once (pos, orn) has left the latched reference by more than the
    /// latch tolerances on any of the three points.
    bool VrMovedFromLatch(const std::array<double, 9>& pos, const std::array<double, 12>& orn) const {
      for (size_t k = 0; k < 3; ++k) {
        double d2 = 0.0;
        for (size_t j = 0; j < 3; ++j) {
          const double d = pos[3 * k + j] - vr_latch_position_[3 * k + j];
          d2 += d * d;
        }
        if (std::sqrt(d2) > LATCH_POSITION_M) return true;
        const auto a = quat_unit_d({orn[4 * k], orn[4 * k + 1], orn[4 * k + 2], orn[4 * k + 3]});
        const auto b = quat_unit_d({vr_latch_orientation_[4 * k], vr_latch_orientation_[4 * k + 1],
                                    vr_latch_orientation_[4 * k + 2], vr_latch_orientation_[4 * k + 3]});
        const double dot = std::abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
        if (2.0 * std::acos(std::min(1.0, dot)) > LATCH_ANGLE_RAD) return true;
      }
      return false;
    }

    /// One hand's command path (D-98): pass-through on a live stream; after a
    /// rearm, latch the first command and ramp from the held pose once it moves.
    struct HandChannel {
      bool has = false;                   ///< A command has been applied this session.
      std::array<double, 7> applied{};    ///< What GetHandPose returns.
      std::array<double, 7> target{};     ///< Latest command.
      bool ramping = false;
      std::array<double, 7> ramp_from{};
      std::chrono::steady_clock::time_point ramp_start{};
      bool await_change = false;          ///< After a rearm, until the command moves.
      bool latch_set = false;
      std::array<double, 7> latch{};
    };

    void ApplyHandCommand(HandChannel& h, const std::array<double, 7>& cmd,
                          std::chrono::steady_clock::time_point now, const char* side) {
      if (h.await_change) {
        if (!h.latch_set) {
          h.latch = cmd;
          h.latch_set = true;
          return;
        }
        double worst = 0.0;
        for (size_t i = 0; i < 7; ++i) worst = std::max(worst, std::abs(cmd[i] - h.latch[i]));
        if (worst <= LATCH_HAND_RAD) return;
        h.await_change = false;
        // From what the hand was given last (the deploy default if never commanded).
        h.ramp_from = h.has ? h.applied : InputInterface::GetHandPose(std::string(side) == "left").second;
        h.ramp_start = now;
        h.ramping = true;
        std::cout << "[ZMQManager] D-98: " << side << " hand command moved after the rearm; "
                  << "ramping from the held pose over " << VR_RAMP_SECONDS << " s" << std::endl;
      }
      h.target = cmd;
      if (!h.ramping) h.applied = cmd;
      h.has = true;
    }

    void TickHands(std::chrono::steady_clock::time_point now) {
      if (stalled_) return;  // held: the buffers keep the last applied command
      for (auto* h : {&left_hand_ch_, &right_hand_ch_}) {
        if (!h->ramping) continue;
        const double u = std::clamp(
            std::chrono::duration<double>(now - h->ramp_start).count() / VR_RAMP_SECONDS, 0.0, 1.0);
        const double alpha = u * u * (3.0 - 2.0 * u);
        for (size_t i = 0; i < 7; ++i) {
          h->applied[i] = h->ramp_from[i] + alpha * (h->target[i] - h->ramp_from[i]);
        }
        if (u >= 1.0) {
          h->ramping = false;
          h->applied = h->target;
        }
      }
      // Buffers first, flag second (as for 3-point).
      if (left_hand_ch_.has) left_hand_joint_.SetData(left_hand_ch_.applied);
      if (right_hand_ch_.has) right_hand_joint_.SetData(right_hand_ch_.applied);
      has_hand_joints_ = left_hand_ch_.has || right_hand_ch_.has;
    }

    /// Stop / emergency stop: control is ending; hands go back to the defaults
    /// the way they always have.
    void ResetHands() {
      left_hand_ch_ = HandChannel{};
      right_hand_ch_ = HandChannel{};
      has_hand_joints_ = false;
    }

    /**
     * @brief Advance the 3-point state machine one input tick (BUG-125, D-98).
     *
     * The only writer of `has_vr_3point_control_` and of the VR 3-point buffers
     * while in PLANNER mode, and it runs on the input thread. States:
     *
     *   OFF       -- encoder in mode 0, buffers untouched (getters return defaults).
     *   RAMP_IN   -- blending from the applied pose (the defaults if coming from
     *                mode 0) to the live commanded pose.
     *   ACTIVE    -- the commanded pose, unmodified. This is the only state the
     *                route-(d) equivalence test exercises, and in it the encoder
     *                sees exactly what the planner message carried.
     *   RAMP_HOME -- blending from the applied pose to the ready pose; ends in HOLD.
     *   HOLD      -- a fixed applied pose, encoder mode 1: stalled, at the ready
     *                pose, or latched after a rearm until the command moves.
     *
     * Positions blend linearly, orientations by SLERP, both on a smoothstep of
     * elapsed wall-clock time so a blend starts and ends at zero velocity. While
     * stalled, only the operator's ramp to the ready pose runs.
     *
     * @param now                    Tick time (steady clock).
     * @param target_position        Commanded pose this tick, or nullptr.
     * @param target_orientation     Commanded orientations this tick (with position).
     * @param release                True on a message without `vr_position`.
     */
    void UpdateVr3Point(std::chrono::steady_clock::time_point now,
                        const std::array<double, 9>* target_position,
                        const std::array<double, 12>* target_orientation,
                        bool release) {
      if (!stalled_) {
        if (target_position != nullptr) {
          bool moves = true;
          if (vr_await_change_) {
            if (!vr_latch_set_) {
              vr_latch_position_ = *target_position;
              vr_latch_orientation_ = *target_orientation;
              vr_latch_set_ = true;
              moves = false;
            } else if (!VrMovedFromLatch(*target_position, *target_orientation)) {
              moves = false;
            } else {
              vr_await_change_ = false;
              std::cout << "[ZMQManager] D-98: command moved after the rearm" << std::endl;
            }
          }
          if (moves) {
            vr_target_position_ = *target_position;
            vr_target_orientation_ = *target_orientation;
            if (vr_state_ == VrState::OFF || vr_state_ == VrState::RAMP_HOME ||
                vr_state_ == VrState::HOLD) {
              BeginVrRamp(VrState::RAMP_IN, now, VR_RAMP_SECONDS);
              std::cout << "[ZMQManager] VR 3-point: ramping in over " << VR_RAMP_SECONDS << " s"
                        << std::endl;
            }
          }
        } else if (release) {
          vr_await_change_ = false;
          const bool home = vr_state_ == VrState::HOLD && vr_at_ready_;
          if (vr_state_ != VrState::OFF && vr_state_ != VrState::RAMP_HOME && !home) {
            BeginVrRamp(VrState::RAMP_HOME, now, VR_RAMP_SECONDS);
            std::cout << "[ZMQManager] VR 3-point: released, ramping to the ready pose over "
                      << VR_RAMP_SECONDS << " s; encoder stays in mode 1 (D-98)" << std::endl;
          }
        }
      }

      if (vr_state_ == VrState::OFF) {
        return;
      }

      const double elapsed = std::chrono::duration<double>(now - vr_ramp_start_).count();
      const double u = std::clamp(elapsed / vr_ramp_seconds_, 0.0, 1.0);
      const double alpha = u * u * (3.0 - 2.0 * u);  // smoothstep

      switch (vr_state_) {
        case VrState::ACTIVE:
          vr_applied_position_ = vr_target_position_;
          vr_applied_orientation_ = vr_target_orientation_;
          break;
        case VrState::RAMP_IN:
          if (u >= 1.0) {
            // End on the commanded values themselves, not a blend that rounds
            // to within an ulp of them.
            vr_state_ = VrState::ACTIVE;
            vr_applied_position_ = vr_target_position_;
            vr_applied_orientation_ = vr_target_orientation_;
            std::cout << "[ZMQManager] VR 3-point: tracking the commanded pose" << std::endl;
          } else {
            BlendVr(vr_target_position_, vr_target_orientation_, alpha, /*align_to_end=*/true);
          }
          break;
        case VrState::RAMP_HOME:
          if (u >= 1.0) {
            vr_state_ = VrState::HOLD;
            vr_at_ready_ = true;
            vr_applied_position_ = kReadyVrPosition;
            vr_applied_orientation_ = kReadyVrOrientation;
            std::cout << "[ZMQManager] VR 3-point: holding the ready pose" << std::endl;
          } else {
            BlendVr(kReadyVrPosition, kReadyVrOrientation, alpha, /*align_to_end=*/false);
          }
          break;
        case VrState::HOLD:
          break;
        case VrState::OFF:
          return;
      }

      // Buffers first, flag second: the control thread must never see the flag
      // set over a buffer it has not been given yet.
      vr_3point_position_.SetData(vr_applied_position_);
      vr_3point_orientation_.SetData(vr_applied_orientation_);
      // Kept in step for the teleop->planner handover, which reads the pose
      // interface until the planner is ready.
      pose_interface_->SetVR3PointPosition(vr_applied_position_);
      pose_interface_->SetVR3PointOrientation(vr_applied_orientation_);
      has_vr_3point_control_ = true;
    }

    /// Start a ramp from the pose currently applied (the defaults when OFF:
    /// close to where encoder mode 0 holds the arms).
    void BeginVrRamp(VrState next, std::chrono::steady_clock::time_point now, double seconds) {
      if (vr_state_ == VrState::OFF) {
        vr_applied_position_ = kDefaultVrPosition;
        vr_applied_orientation_ = kDefaultVrOrientation;
      }
      vr_ramp_from_position_ = vr_applied_position_;
      vr_ramp_from_orientation_ = vr_applied_orientation_;
      vr_ramp_start_ = now;
      vr_ramp_seconds_ = seconds;
      vr_state_ = next;
      vr_at_ready_ = false;
    }

    /// vr_applied_* = blend(ramp_from, to, alpha); orientations by shortest-arc SLERP.
    ///
    /// q and -q are the same rotation but not the same encoder input, and the
    /// ROS route sends whichever sign rotation_matrix_to_quat_d produces. So the
    /// shortest-arc flip is put on the end the encoder does NOT see in mode 1:
    /// a ramp-in ends exactly on the commanded quaternion (`align_to_end`), and a
    /// ramp home starts exactly on the last applied one.
    void BlendVr(const std::array<double, 9>& to_position,
                 const std::array<double, 12>& to_orientation, double alpha,
                 bool align_to_end) {
      for (size_t i = 0; i < 9; ++i) {
        vr_applied_position_[i] =
            vr_ramp_from_position_[i] + alpha * (to_position[i] - vr_ramp_from_position_[i]);
      }
      for (size_t k = 0; k < 3; ++k) {
        const std::array<double, 4> q0 = {
            vr_ramp_from_orientation_[4 * k + 0], vr_ramp_from_orientation_[4 * k + 1],
            vr_ramp_from_orientation_[4 * k + 2], vr_ramp_from_orientation_[4 * k + 3]};
        const std::array<double, 4> q1 = {to_orientation[4 * k + 0], to_orientation[4 * k + 1],
                                          to_orientation[4 * k + 2], to_orientation[4 * k + 3]};
        std::array<double, 4> a = quat_unit_d(q0);
        std::array<double, 4> b = quat_unit_d(q1);
        if (a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0.0) {
          auto& flip = align_to_end ? a : b;
          for (auto& c : flip) c = -c;
        }
        const auto q = quat_slerp_d(a, b, alpha);
        for (size_t j = 0; j < 4; ++j) {
          vr_applied_orientation_[4 * k + j] = q[j];
        }
      }
    }

    /// Drop 3-point control at once, with no ramp, and forget any stall, latch or
    /// deferred switch: for stop, emergency stop and mode switches, where control
    /// of the arms is ending or changing hands.
    void ResetVr3Point() {
      vr_state_ = VrState::OFF;
      has_vr_3point_control_ = false;
      vr_at_ready_ = false;
      vr_await_change_ = false;
      stalled_ = false;
      planner_stream_seen_ = false;
      facing_reanchor_pending_ = false;
      facing_offset_yaw_ = 0.0;
      pending_streamed_switch_ = false;
      for (auto* h : {&left_hand_ch_, &right_hand_ch_}) {
        h->ramping = false;
        h->await_change = false;
      }
    }

    // Callback handlers - just update buffer, no queue
    void OnCommandReceived(
        const std::string& topic,
        const ZMQPackedMessageSubscriber::DecodedHeader& hdr,
        const std::vector<ZMQPackedMessageSubscriber::BufferView>& bufs) {
      
      if (hdr.fields.empty() || bufs.empty()) return;
      
      int start_idx = -1, stop_idx = -1, planner_idx = -1, rearm_idx = -1, ready_idx = -1;
      for (size_t i = 0; i < hdr.fields.size(); ++i) {
        if (hdr.fields[i].name == "start") start_idx = static_cast<int>(i);
        else if (hdr.fields[i].name == "stop") stop_idx = static_cast<int>(i);
        else if (hdr.fields[i].name == "planner") planner_idx = static_cast<int>(i);
        else if (hdr.fields[i].name == "rearm") rearm_idx = static_cast<int>(i);
        else if (hdr.fields[i].name == "ready") ready_idx = static_cast<int>(i);
      }
      
      if (start_idx < 0 || stop_idx < 0 || planner_idx < 0) {
        std::cerr << "[ZMQManager] Command missing fields (need: start, stop, planner)" << std::endl;
        return;
      }
      
      CommandMessage cmd;
      cmd.valid = true;
      
      bool needs_swap = hdr.NeedsByteSwap();
      
      // Decode start
      const auto& start_buf = bufs[start_idx];
      const auto& start_field = hdr.fields[start_idx];
      if (start_field.dtype == "bool" || start_field.dtype == "u8") {
        uint8_t val = 0;
        if (start_buf.size >= sizeof(uint8_t)) {
          std::memcpy(&val, start_buf.data, sizeof(uint8_t));
          cmd.start = (val != 0);
        }
      } else if (start_field.dtype == "i32") {
        int32_t val = 0;
        if (start_buf.size >= sizeof(int32_t)) {
          std::memcpy(&val, start_buf.data, sizeof(int32_t));
          if (needs_swap) val = byte_swap(val);
          cmd.start = (val != 0);
        }
      }
      
      // Decode stop
      const auto& stop_buf = bufs[stop_idx];
      const auto& stop_field = hdr.fields[stop_idx];
      if (stop_field.dtype == "bool" || stop_field.dtype == "u8") {
        uint8_t val = 0;
        if (stop_buf.size >= sizeof(uint8_t)) {
          std::memcpy(&val, stop_buf.data, sizeof(uint8_t));
          cmd.stop = (val != 0);
        }
      } else if (stop_field.dtype == "i32") {
        int32_t val = 0;
        if (stop_buf.size >= sizeof(int32_t)) {
          std::memcpy(&val, stop_buf.data, sizeof(int32_t));
          if (needs_swap) val = byte_swap(val);
          cmd.stop = (val != 0);
        }
      }
      
      // Decode planner
      const auto& planner_buf = bufs[planner_idx];
      const auto& planner_field = hdr.fields[planner_idx];
      if (planner_field.dtype == "bool" || planner_field.dtype == "u8") {
        uint8_t val = 0;
        if (planner_buf.size >= sizeof(uint8_t)) {
          std::memcpy(&val, planner_buf.data, sizeof(uint8_t));
          cmd.planner = (val != 0);
        }
      } else if (planner_field.dtype == "i32") {
        int32_t val = 0;
        if (planner_buf.size >= sizeof(int32_t)) {
          std::memcpy(&val, planner_buf.data, sizeof(int32_t));
          if (needs_swap) val = byte_swap(val);
          cmd.planner = (val != 0);
        }
      }
      
      // Optional D-98 operator fields (bool/u8/i32). Only an operator tool sets
      // them; a publisher's normal stream never does.
      auto decode_flag = [&](int idx) -> bool {
        if (idx < 0) return false;
        const auto& buf = bufs[idx];
        const auto& field = hdr.fields[idx];
        if ((field.dtype == "bool" || field.dtype == "u8") && buf.size >= sizeof(uint8_t)) {
          uint8_t val = 0;
          std::memcpy(&val, buf.data, sizeof(uint8_t));
          return val != 0;
        }
        if (field.dtype == "i32" && buf.size >= sizeof(int32_t)) {
          int32_t val = 0;
          std::memcpy(&val, buf.data, sizeof(int32_t));
          if (needs_swap) val = byte_swap(val);
          return val != 0;
        }
        return false;
      };
      const bool rearm = decode_flag(rearm_idx);
      const bool ready = decode_flag(ready_idx);

      // Update buffer with OR logic to accumulate start/stop signals
      std::lock_guard<std::mutex> lock(command_mutex_);
      command_rearm_ = command_rearm_ || rearm;
      command_ready_ = command_ready_ || ready;
      
      // If starting new accumulation cycle, reset start/stop
      if (!latest_command_.valid) {
        latest_command_.start = false;
        latest_command_.stop = false;
      }
      
      // Accumulate start/stop with OR logic
      latest_command_.start = latest_command_.start || cmd.start;
      latest_command_.stop = latest_command_.stop || cmd.stop;
      latest_command_.planner = cmd.planner;  // Overwrite (mode should be latest)
      latest_command_.valid = true;
      
      if constexpr (DEBUG_LOGGING) {
        std::cout << "[ZMQManager] Command received: start=" << cmd.start 
                  << ", stop=" << cmd.stop << ", planner=" << cmd.planner << std::endl;
      }
    }
    
    void OnPlannerReceived(
        const std::string& topic,
        const ZMQPackedMessageSubscriber::DecodedHeader& hdr,
        const std::vector<ZMQPackedMessageSubscriber::BufferView>& bufs) {
      
      int mode_idx = -1, movement_idx = -1, facing_idx = -1;
      int speed_idx = -1, height_idx = -1;
      int upper_body_position_idx = -1, upper_body_velocity_idx = -1;
      int left_hand_joints_idx = -1, right_hand_joints_idx = -1;
      int vr_position_idx = -1, vr_orientation_idx = -1, vr_compliance_idx = -1;

      for (size_t i = 0; i < hdr.fields.size(); ++i) {
        const auto& f = hdr.fields[i];
        if (f.name == "mode") mode_idx = static_cast<int>(i);
        else if (f.name == "movement") movement_idx = static_cast<int>(i);
        else if (f.name == "facing") facing_idx = static_cast<int>(i);
        else if (f.name == "speed") speed_idx = static_cast<int>(i);
        else if (f.name == "height") height_idx = static_cast<int>(i);
        else if (f.name == "upper_body_position") upper_body_position_idx = static_cast<int>(i);
        else if (f.name == "upper_body_velocity") upper_body_velocity_idx = static_cast<int>(i);
        else if (f.name == "left_hand_joints") left_hand_joints_idx = static_cast<int>(i);
        else if (f.name == "right_hand_joints") right_hand_joints_idx = static_cast<int>(i);
        else if (f.name == "vr_position") vr_position_idx = static_cast<int>(i);
        else if (f.name == "vr_orientation") vr_orientation_idx = static_cast<int>(i);
        else if (f.name == "vr_compliance") vr_compliance_idx = static_cast<int>(i);
      }
      
      if (mode_idx < 0 || movement_idx < 0 || facing_idx < 0) {
        std::cerr << "[ZMQManager] Planner missing required fields" << std::endl;
        return;
      }
      
      PlannerMessage msg;
      msg.valid = true;
      
      bool needs_swap = hdr.NeedsByteSwap();
      
      // Decode mode
      const auto& mode_buf = bufs[mode_idx];
      int32_t mode_val;
      std::memcpy(&mode_val, mode_buf.data, sizeof(int32_t));
      if (needs_swap) mode_val = byte_swap(mode_val);
      msg.mode = static_cast<int>(mode_val);
      
      // Decode movement based on dtype
      const auto& movement_buf = bufs[movement_idx];
      const auto& movement_field = hdr.fields[movement_idx];
      if (movement_field.dtype == "f32") {
        for (int i = 0; i < 3; ++i) {
          float val;
          std::memcpy(&val, static_cast<const uint8_t*>(movement_buf.data) + i * sizeof(float), sizeof(float));
          if (needs_swap) val = byte_swap(val);
          msg.movement[i] = static_cast<double>(val);
        }
      } else { // f64 or default
        for (int i = 0; i < 3; ++i) {
          double val;
          std::memcpy(&val, static_cast<const uint8_t*>(movement_buf.data) + i * sizeof(double), sizeof(double));
          if (needs_swap) val = byte_swap(val);
          msg.movement[i] = val;
        }
      }
      
      // Decode facing based on dtype
      const auto& facing_buf = bufs[facing_idx];
      const auto& facing_field = hdr.fields[facing_idx];
      if (facing_field.dtype == "f32") {
        for (int i = 0; i < 3; ++i) {
          float val;
          std::memcpy(&val, static_cast<const uint8_t*>(facing_buf.data) + i * sizeof(float), sizeof(float));
          if (needs_swap) val = byte_swap(val);
          msg.facing[i] = static_cast<double>(val);
        }
      } else { // f64 or default
        for (int i = 0; i < 3; ++i) {
          double val;
          std::memcpy(&val, static_cast<const uint8_t*>(facing_buf.data) + i * sizeof(double), sizeof(double));
          if (needs_swap) val = byte_swap(val);
          msg.facing[i] = val;
        }
      }
      
      // Optional: speed (decode based on dtype)
      if (speed_idx >= 0) {
        const auto& speed_buf = bufs[speed_idx];
        const auto& speed_field = hdr.fields[speed_idx];
        if (speed_field.dtype == "f32") {
          float val;
          std::memcpy(&val, speed_buf.data, sizeof(float));
          if (needs_swap) val = byte_swap(val);
          msg.speed = static_cast<double>(val);
        } else { // f64 or default
          double val;
          std::memcpy(&val, speed_buf.data, sizeof(double));
          if (needs_swap) val = byte_swap(val);
          msg.speed = val;
        }
      }
      
      // Optional: height (decode based on dtype)
      if (height_idx >= 0) {
        const auto& height_buf = bufs[height_idx];
        const auto& height_field = hdr.fields[height_idx];
        if (height_field.dtype == "f32") {
          float val;
          std::memcpy(&val, height_buf.data, sizeof(float));
          if (needs_swap) val = byte_swap(val);
          msg.height = static_cast<double>(val);
        } else { // f64 or default
          double val;
          std::memcpy(&val, height_buf.data, sizeof(double));
          if (needs_swap) val = byte_swap(val);
          msg.height = val;
        }
      }

      // Optional: upper_body_position (17 DOF, decode based on dtype)
      if (upper_body_position_idx >= 0) {
        const auto& ub_pos_buf = bufs[upper_body_position_idx];
        const auto& ub_pos_field = hdr.fields[upper_body_position_idx];

        std::array<double, 17> upper_body_position_data{};
        if (ub_pos_field.dtype == "f32") {
          for (int i = 0; i < 17; ++i) {
            float val;
            std::memcpy(&val,
                        static_cast<const uint8_t*>(ub_pos_buf.data) + i * sizeof(float),
                        sizeof(float));
            if (needs_swap) val = byte_swap(val);
            upper_body_position_data[i] = static_cast<double>(val);
          }
        } else { // f64 or default
          for (int i = 0; i < 17; ++i) {
            double val;
            std::memcpy(&val,
                        static_cast<const uint8_t*>(ub_pos_buf.data) + i * sizeof(double),
                        sizeof(double));
            if (needs_swap) val = byte_swap(val);
            upper_body_position_data[i] = val;
          }
        }
        msg.upper_body_position = upper_body_position_data;

        // Push into upper-body position buffer
        upper_body_joint_positions_.SetData(upper_body_position_data);
      }

      // Optional: upper_body_velocity (17 DOF, decode based on dtype)
      if (upper_body_velocity_idx >= 0) {
        const auto& ub_vel_buf = bufs[upper_body_velocity_idx];
        const auto& ub_vel_field = hdr.fields[upper_body_velocity_idx];

        std::array<double, 17> upper_body_velocity_data{};
        if (ub_vel_field.dtype == "f32") {
          for (int i = 0; i < 17; ++i) {
            float val;
            std::memcpy(&val,
                        static_cast<const uint8_t*>(ub_vel_buf.data) + i * sizeof(float),
                        sizeof(float));
            if (needs_swap) val = byte_swap(val);
            upper_body_velocity_data[i] = static_cast<double>(val);
          }
        } else { // f64 or default
          for (int i = 0; i < 17; ++i) {
            double val;
            std::memcpy(&val,
                        static_cast<const uint8_t*>(ub_vel_buf.data) + i * sizeof(double),
                        sizeof(double));
            if (needs_swap) val = byte_swap(val);
            upper_body_velocity_data[i] = val;
          }
        }
        msg.upper_body_velocity = upper_body_velocity_data;

        // Push into upper-body velocity buffer
        upper_body_joint_velocities_.SetData(upper_body_velocity_data);
      }
      
      // Optional: left_hand_joints (7 DOF, decode based on dtype)
      if (left_hand_joints_idx >= 0) {
        const auto& lh_buf = bufs[left_hand_joints_idx];
        const auto& lh_field = hdr.fields[left_hand_joints_idx];

        std::array<double, 7> left_hand_joints_data{};
        if (lh_field.dtype == "f32") {
          for (int i = 0; i < 7; ++i) {
            float val;
            std::memcpy(&val,
                        static_cast<const uint8_t*>(lh_buf.data) + i * sizeof(float),
                        sizeof(float));
            if (needs_swap) val = byte_swap(val);
            left_hand_joints_data[i] = static_cast<double>(val);
          }
        } else { // f64 or default
          for (int i = 0; i < 7; ++i) {
            double val;
            std::memcpy(&val,
                        static_cast<const uint8_t*>(lh_buf.data) + i * sizeof(double),
                        sizeof(double));
            if (needs_swap) val = byte_swap(val);
            left_hand_joints_data[i] = val;
          }
        }
        // Recorded only: the input thread applies it (ApplyHandCommand), so a
        // stall holds the hands and a rearm can latch them (D-98, BUG-126).
        msg.left_hand_joints = left_hand_joints_data;
      }

      // Optional: right_hand_joints (7 DOF, decode based on dtype)
      if (right_hand_joints_idx >= 0) {
        const auto& rh_buf = bufs[right_hand_joints_idx];
        const auto& rh_field = hdr.fields[right_hand_joints_idx];

        std::array<double, 7> right_hand_joints_data{};
        if (rh_field.dtype == "f32") {
          for (int i = 0; i < 7; ++i) {
            float val;
            std::memcpy(&val,
                        static_cast<const uint8_t*>(rh_buf.data) + i * sizeof(float),
                        sizeof(float));
            if (needs_swap) val = byte_swap(val);
            right_hand_joints_data[i] = static_cast<double>(val);
          }
        } else { // f64 or default
          for (int i = 0; i < 7; ++i) {
            double val;
            std::memcpy(&val,
                        static_cast<const uint8_t*>(rh_buf.data) + i * sizeof(double),
                        sizeof(double));
            if (needs_swap) val = byte_swap(val);
            right_hand_joints_data[i] = val;
          }
        }
        // Recorded only: the input thread applies it (ApplyHandCommand), so a
        // stall holds the hands and a rearm can latch them (D-98, BUG-126).
        msg.right_hand_joints = right_hand_joints_data;
      }

      // Decode VR 3-point tracking data if present (9 doubles for position, 12 doubles for orientation, 3 doubles for compliance)
      // Use default values from InputInterface as fallback
      bool has_vr_position = (vr_position_idx >= 0);
      bool has_vr_orientation = (vr_orientation_idx >= 0);
      bool has_vr_compliance = (vr_compliance_idx >= 0);
      std::array<double, 9> vr_position_values = kDefaultVrPosition;
      std::array<double, 12> vr_orientation_values = kDefaultVrOrientation;
      std::array<double, 3> vr_compliance_values = GetVR3PointCompliance();
      
      if (has_vr_position) {
          const auto& vr_pos_field = hdr.fields[vr_position_idx];
          const auto& vr_pos_buf = bufs[vr_position_idx];
          
          // Validate shape: expect [9] or [1, 9]
          int num_vr_pos_values = 0;
          if (vr_pos_field.shape.size() == 1 && vr_pos_field.shape[0] == 9) {
              num_vr_pos_values = 9;
          } else if (vr_pos_field.shape.size() == 2 && vr_pos_field.shape[1] == 9) {
              num_vr_pos_values = 9;
          }
          
          if (num_vr_pos_values == 9) {
              // Decode 9 position values
              if (vr_pos_field.dtype == "f32") {
                  for (int j = 0; j < 9; ++j) {
                      float val;
                      std::memcpy(&val, static_cast<const uint8_t*>(vr_pos_buf.data) + j * sizeof(float), sizeof(float));
                      if (needs_swap) val = byte_swap(val);
                      vr_position_values[j] = static_cast<double>(val);
                  }
              } else { // f64 or default
                  for (int j = 0; j < 9; ++j) {
                      double val;
                      std::memcpy(&val, static_cast<const uint8_t*>(vr_pos_buf.data) + j * sizeof(double), sizeof(double));
                      if (needs_swap) val = byte_swap(val);
                      vr_position_values[j] = val;
                  }
              }

              if constexpr (DEBUG_LOGGING) {
                  std::cout << "[ZMQManager] Decoded vr_position: [";
                  for (int j = 0; j < 9; ++j) {
                      if (j > 0) std::cout << ", ";
                      std::cout << std::fixed << std::setprecision(4) << vr_position_values[j];
                  }
                  std::cout << "]" << std::endl;
              }
          } else {
              std::cerr << "[ZMQManager] Invalid vr_position shape" << std::endl;
              has_vr_position = false;
          }
      }
      
      if (has_vr_orientation) {
          const auto& vr_orient_field = hdr.fields[vr_orientation_idx];
          const auto& vr_orient_buf = bufs[vr_orientation_idx];
          
          // Validate shape: expect [12] or [1, 12]
          int num_vr_orient_values = 0;
          if (vr_orient_field.shape.size() == 1 && vr_orient_field.shape[0] == 12) {
              num_vr_orient_values = 12;
          } else if (vr_orient_field.shape.size() == 2 && vr_orient_field.shape[1] == 12) {
              num_vr_orient_values = 12;
          }
          
          if (num_vr_orient_values == 12) {
              // Decode 12 orientation values (quaternions)
              if (vr_orient_field.dtype == "f32") {
                  for (int j = 0; j < 12; ++j) {
                      float val;
                      std::memcpy(&val, static_cast<const uint8_t*>(vr_orient_buf.data) + j * sizeof(float), sizeof(float));
                      if (needs_swap) val = byte_swap(val);
                      vr_orientation_values[j] = static_cast<double>(val);
                  }
              } else { // f64 or default
                  for (int j = 0; j < 12; ++j) {
                      double val;
                      std::memcpy(&val, static_cast<const uint8_t*>(vr_orient_buf.data) + j * sizeof(double), sizeof(double));
                      if (needs_swap) val = byte_swap(val);
                      vr_orientation_values[j] = val;
                  }
              }
              
              if constexpr (DEBUG_LOGGING) {
                  std::cout << "[ZMQManager] Decoded vr_orientation: [";
                  for (int j = 0; j < 12; ++j) {
                      if (j > 0) std::cout << ", ";
                      std::cout << std::fixed << std::setprecision(4) << vr_orientation_values[j];
                  }
                  std::cout << "]" << std::endl;
              }
          } else {
              std::cerr << "[ZMQManager] Invalid vr_orientation shape" << std::endl;
              has_vr_orientation = false;
          }
      }
      
      if (has_vr_compliance) {
          const auto& vr_compl_field = hdr.fields[vr_compliance_idx];
          const auto& vr_compl_buf = bufs[vr_compliance_idx];
          
          // Validate shape: expect [3] or [1, 3]
          int num_vr_compl_values = 0;
          if (vr_compl_field.shape.size() == 1 && vr_compl_field.shape[0] == 3) {
              num_vr_compl_values = 3;
          } else if (vr_compl_field.shape.size() == 2 && vr_compl_field.shape[1] == 3) {
              num_vr_compl_values = 3;
          }
          
          if (num_vr_compl_values == 3) {
              // Decode 3 compliance values
              if (vr_compl_field.dtype == "f32") {
                  for (int j = 0; j < 3; ++j) {
                      float val;
                      std::memcpy(&val, static_cast<const uint8_t*>(vr_compl_buf.data) + j * sizeof(float), sizeof(float));
                      if (needs_swap) val = byte_swap(val);
                      vr_compliance_values[j] = static_cast<double>(val);
                  }
              } else { // f64 or default
                  for (int j = 0; j < 3; ++j) {
                      double val;
                      std::memcpy(&val, static_cast<const uint8_t*>(vr_compl_buf.data) + j * sizeof(double), sizeof(double));
                      if (needs_swap) val = byte_swap(val);
                      vr_compliance_values[j] = val;
                  }
              }
              
              if constexpr (DEBUG_LOGGING) {
                  std::cout << "[ZMQManager] Decoded vr_compliance: [";
                  for (int j = 0; j < 3; ++j) {
                      if (j > 0) std::cout << ", ";
                      std::cout << std::fixed << std::setprecision(4) << vr_compliance_values[j];
                  }
                  std::cout << "]" << std::endl;
              }
          } else {
              std::cerr << "[ZMQManager] Invalid vr_compliance shape" << std::endl;
              has_vr_compliance = false;
          }
      }

      // VR 3-point: vr_position is required, orientation optional (deploy
      // defaults), compliance optional. The pose is only RECORDED here; the input
      // thread applies it in UpdateVr3Point(), which owns the watchdog and the
      // ramps (BUG-125). Writing the buffers from this callback is what let a
      // stalled publisher leave the arms tracking its last wrist pose.
      if (has_vr_position) {
        msg.vr_position = vr_position_values;
        msg.vr_orientation = vr_orientation_values;
        if (has_vr_compliance) {
          SetVR3PointCompliance(vr_compliance_values);
        }
      }

      // Update buffer directly (no queue) and set timestamp
      std::lock_guard<std::mutex> lock(planner_mutex_);
      latest_planner_message_ = msg;
      latest_planner_message_.timestamp = std::chrono::steady_clock::now();
    }
    

  private:
    // ------------------------------------------------------------------
    // Configuration (set once in constructor)
    // ------------------------------------------------------------------
    std::string zmq_host_;           ///< ZMQ server hostname.
    int zmq_port_;                   ///< ZMQ server port.
    std::string pose_topic_;         ///< Topic for streamed motion data.
    std::string command_topic_;      ///< Topic for start / stop / mode commands.
    std::string planner_topic_;      ///< Topic for planner movement commands.
    bool zmq_conflate_;              ///< ZMQ conflate option for pose topic.
    bool zmq_verbose_;               ///< Verbose logging flag.
    
    // ------------------------------------------------------------------
    // Owned sub-components
    // ------------------------------------------------------------------
    /// Pose-streaming interface (handles STREAMED_MOTION mode internally).
    std::unique_ptr<ZMQEndpointInterface> pose_interface_;
    
    /// Background subscriber for the command topic.
    std::unique_ptr<ZMQPackedMessageSubscriber> command_subscriber_;
    /// Background subscriber for the planner topic.
    std::unique_ptr<ZMQPackedMessageSubscriber> planner_subscriber_;
    
    // ------------------------------------------------------------------
    // Mode / message state
    // ------------------------------------------------------------------
    ManagedMode active_mode_;           ///< Current operational mode (PLANNER or STREAMED_MOTION).
    
    std::mutex command_mutex_;          ///< Guards access to latest_command_.
    CommandMessage latest_command_;     ///< Most recent (or accumulated) command message.
    
    std::mutex planner_mutex_;          ///< Guards access to latest_planner_message_.
    PlannerMessage latest_planner_message_;  ///< Most recent planner movement message.
    
    // ------------------------------------------------------------------
    // Per-frame control flags (reset at start of update())
    // ------------------------------------------------------------------
    bool emergency_stop_ = false;  ///< Set by 'O'/'o' keyboard shortcut.
    bool start_control_ = false;   ///< Start request from command message.
    bool stop_control_ = false;    ///< Stop request from command message.

    /// True once the planner has been initialised and is generating motions.
    bool is_planner_ready_ = false;
    /// True when transitioning from streamed-motion (teleop) back to planner mode;
    /// used to keep forwarding VR/hand data from the pose interface until planner is ready.
    bool switch_from_teleop_to_planner_ = false;

    /// Tracks the previous frame's VR-3-point state to detect enable/disable transitions
    /// and automatically toggle encoder mode accordingly.
    bool last_has_vr_3point_control_ = false;

    // ------------------------------------------------------------------
    // VR 3-point state machine (BUG-125). Input thread only.
    // ------------------------------------------------------------------
    VrState vr_state_ = VrState::OFF;
    std::chrono::steady_clock::time_point vr_ramp_start_{};
    std::array<double, 9> vr_target_position_ = kDefaultVrPosition;      ///< Latest commanded.
    std::array<double, 12> vr_target_orientation_ = kDefaultVrOrientation;
    std::array<double, 9> vr_applied_position_ = kDefaultVrPosition;     ///< What the encoder gets.
    std::array<double, 12> vr_applied_orientation_ = kDefaultVrOrientation;
    std::array<double, 9> vr_ramp_from_position_ = kDefaultVrPosition;   ///< Ramp start.
    std::array<double, 12> vr_ramp_from_orientation_ = kDefaultVrOrientation;
    double vr_ramp_seconds_ = VR_RAMP_SECONDS;  ///< Length of the ramp in progress.
    bool vr_at_ready_ = false;                  ///< HOLD is holding the ready pose.

    // ------------------------------------------------------------------
    // D-98: stall / rearm / ready. Input thread only, except the command_*
    // flags, which the command callback sets under command_mutex_.
    // ------------------------------------------------------------------
    bool stalled_ = false;              ///< Planner timed out; holding until rearmed.
    bool planner_stream_seen_ = false;  ///< A planner frame was applied since control began.
    bool rearm_request_ = false;        ///< Per-frame: key 'u' or command rearm.
    bool ready_request_ = false;        ///< Per-frame: key 'y' or command ready.
    const char* rearm_source_ = "";
    const char* ready_source_ = "";
    bool command_rearm_ = false;        ///< Accumulated by OnCommandReceived.
    bool command_ready_ = false;
    bool pending_streamed_switch_ = false;  ///< STREAMED requested; going home first.
    bool vr_await_change_ = false;      ///< After a rearm: hold until the command moves.
    bool vr_latch_set_ = false;
    std::array<double, 9> vr_latch_position_{};
    std::array<double, 12> vr_latch_orientation_{};
    bool facing_reanchor_pending_ = false;  ///< Next frame's facing := the held heading.
    double facing_offset_yaw_ = 0.0;        ///< Added to every facing/movement after a rearm.
    HandChannel left_hand_ch_;
    HandChannel right_hand_ch_;
};

#endif // ZMQ_MANAGER_HPP
