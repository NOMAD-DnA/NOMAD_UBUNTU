#pragma once

#include "nomad_control_cpp/control_limits.hpp"
#include "nomad_control_cpp/trial_controller.hpp"
#include <array>
#include <deque>
#include <optional>
#include <string>

namespace nomad {

enum class RawAxis { Motor = 1, Steering = 2, Manual = 3 };

// 미보정 공중 시험용 후보 한계입니다. m/s·rad 보정이나 기계적 안전 범위를 증명하지 않습니다.
struct RawOptions {
    bool enabled = false;
    bool setup_acknowledged = false;
    bool hardware_timeout_verified = false;
    double motor_max_erpm = limits::kMotorMaxErpm;
    // 2026-11-15: GUI MANUAL reverse limit (ERPM magnitude). 0 = forward only (previous behaviour).
    // Only the commissioning/GUI MANUAL path may use it; headless planning stays forward-only.
    double manual_reverse_max_erpm = 0.0;
    double overspeed_erpm = 2500.0;
    double servo_center = 0.50;
    double servo_min = 0.49;
    double servo_max = 0.51;
    double max_duration_s = 3.0;
    double telemetry_timeout_s = 0.30;
    double manual_timeout_s = 0.35;
    double max_tick_gap_s = 0.20;
    double stationary_hold_s = 0.50;
    double stationary_erpm = 50.0;
    // Battery input current limit. Low-speed starts draw large motor (phase) current but little
    // input current, so the two have separate limits.
    double current_limit_a = 30.0;
    double motor_current_limit_a = 30.0;
    // Above a limit: a short spike only releases output (headless planning resumes); it latches
    // when it lasts overcurrent_sustain_s, exceeds overcurrent_hard_a once, or repeats
    // overcurrent_spike_limit times within overcurrent_spike_window_s.
    double overcurrent_hard_a = 45.0;
    double overcurrent_sustain_s = 0.30;
    int overcurrent_spike_limit = 3;
    double overcurrent_spike_window_s = 10.0;
    double motor_ramp_erpm_s = 1200.0;
    double motor_deceleration_erpm_s = 2400.0;
    bool stall_watchdog_enabled = false;
    double stall_timeout_s = 2.0;
    double stall_command_erpm = 50.0;
    double stall_feedback_erpm = 50.0;
    double servo_rate_s = 0.02;
    double manual_servo_rate_s = 0.40;
};

struct RawOutput {
    OutputKind kind = OutputKind::None;
    double motor_erpm = 0.0;
    std::optional<double> servo_position; // 비어 있으면 서보 명령을 발행하면 안 됩니다.
};

// ROS·변환 계수와 독립적인 raw 상태 머신. Manual은 heartbeat가 있는 동안 두 축을 함께 제어합니다.
class RawTrialController {
public:
    explicit RawTrialController(RawOptions options);
    void observe(const TelemetrySample& sample, double steady_now, double ros_now);
    bool start(RawAxis axis, double erpm, double servo, double duration,
               double steady_now, double ros_now, bool exclusive_driver_ready, double command_age_s = 0.0);
    bool update(RawAxis axis, double erpm, double servo, double steady_now, double ros_now,
                double command_age_s = 0.0, bool allow_reverse = false);
    // Caller must authorize a soft planning pause and validate the fresh command.
    // Explicit STOP/fault/session expiry must never call this continuation path.
    bool resumePlanning(double erpm, double servo, double steady_now, double ros_now,
                        bool exclusive_driver_ready);
    // Enabled only by the headless planner; manual/commissioning keeps its latch policy.
    void setPlanningRecovery(bool enabled) { planning_recovery_ = enabled; }
    bool pausePlanning(const std::string& reason, double steady_now, double ros_now);
    // Headless planning only, for an LPP STOP or lost LPP input while driving forward: ramp the speed command
    // from min(command, recentMaxErpm()) down to command_end_erpm over ramp_s (no running floor), keep it there until
    // the measured ERPM is at or below end_erpm in kStopRampEndLow of the last kStopRampEndWindow samples (at most
    // kStopRampSettleS after the command got there), then stop exactly as pausePlanning(reason)
    // does. Faults, timeouts and stop() still end it at once. False when it does not apply (not running a planning
    // drive faster than end_erpm, invalid values): the caller then stops at once.
    // 2026-11-20: command_end_erpm (where the command stops falling) is separate from end_erpm (the measured speed
    // that hands over, the handbrake entry). nullopt = end_erpm, as before; otherwise 0 < command_end_erpm <= end_erpm
    // (0 would be a release, above end_erpm the measured speed could not get there on flat ground).
    bool beginStopRamp(const std::string& reason, double steady_now, double ros_now, double ramp_s, double end_erpm,
                       std::optional<double> command_end_erpm = std::nullopt);
    // A fresh LPP command arrived during the ramp: keep driving; the next update() sets the target.
    void cancelStopRamp(double steady_now);
    bool stopRampActive() const { return stop_ramp_.has_value(); }
    static constexpr double kMaxStopRampS = 1.0;
    // 2026-11-13 review: the VESC speed PID (kp 0.010 / ki 0.04) trails a 0.3 s ramp by ~250-400 ERPM, so the car is
    // still at ~300-500 ERPM when the command reaches end_erpm; handing over then gave a 20 A brake pulse first. Flat
    // and uphill stops get there in ~0.10-0.16 s. 0.6 s (not 0.3) because on a steep downhill the speed PID brakes at
    // 30-50 A, harder than the 20 A stop brake, which cannot hold 17-20 deg (14 deg loaded) (review model: 0 runaways and no brake
    // pulse in 180 downhill cases at 0.6 s; 0.3 s left some).
    static constexpr double kStopRampSettleS = 0.60;
    // The ramp hands over when kStopRampEndLow of the last kStopRampEndWindow telemetry samples are at or below
    // end_erpm (i.e. their median is). Sensorless (HFI) ERPM drops for single samples: on 11-16, 57 of 95 field ramps
    // ended on such a lone drop of 300+ ERPM while VIO still showed a median 0.14 m/s, and the hold lurched the car.
    // 11-17 used 3 in a row. On the 11-18 parking-garage slopes, readings straddling 200 (444/122/348/338) then kept
    // ramps at 200 ERPM for a median 0.63 s, two up to the ~0.9 s cap. 2 of the last 3 still ignores a lone drop.
    static constexpr int kStopRampEndWindow = 3;
    static constexpr int kStopRampEndLow = 2;
    // 2026-11-20: the ramp starts from the highest of the last kStopRampStartWindow telemetry samples (no older than
    // kStopRampStartSpanS before the newest), not from the newest alone. On 11-19 a lone HFI low (readings 820/613/-52
    // while VIO showed ~0.2-0.37 m/s) refused the ramp twice in 88 stops, and the stop output took a 30 A handbrake at
    // speed: the two hardest stops of the evening. The car only counts as slow when all recent samples are.
    static constexpr int kStopRampStartWindow = 3;
    static constexpr double kStopRampStartSpanS = 0.1; // 3 samples at 50 Hz are 40 ms apart; a gap drops older ones
    // The highest raw ERPM of the last kStopRampStartWindow samples within kStopRampStartSpanS of the newest; NAN
    // without a sample.
    double recentMaxErpm() const;
    // 2026-11-15 GUI reverse: an operator reversal (target opposite to the last drive direction) releases to the stop
    // output while the wheel still turns the old way faster than stationary_erpm, at most this long; then the new
    // direction drives from 0 anyway (the speed PID brakes harder than the 20 A stop brake, which cannot hold a steep
    // slope). On flat ground the brake gets there in ~0.1 s.
    static constexpr double kReversalWaitMaxS = 0.50;
    // The wait also ends once the old-way speed is this much above its lowest value since the press: the 20 A brake is
    // losing (a steep slope), so waiting longer only lets the car run on (11-15 review model: without it 17-20 deg
    // downhill reversals ran 2-5x further and loaded ones reached the 2500 ERPM overspeed latch).
    static constexpr double kReversalLosingErpm = 100.0;
    bool reversalWaitActive() const { return reversal_waiting_; }
    // Why the last reversal wait ended: still, brake losing, timeout, released, cancelled or stopped.
    const std::string& reversalWaitEnd() const { return reversal_wait_end_; }
    bool planningWaitActive() const { return planning_wait_; }
    double telemetryReceiveAge(double steady) const { return sample_ ? steady - received_at_ : -1.0; }
    double telemetryStampAge(double ros) const { return sample_ ? ros - sample_->stamp_s : -1.0; }
    const std::string& telemetryIssue() const { return telemetry_issue_; }
    void stop(const std::string& reason, bool fault = false);
    bool reset(double steady_now, double ros_now);
    bool setSteeringTestSpan(double span, double steady_now, double ros_now);
    double steeringTestMin() const { return steering_test_min_; }
    double steeringTestMax() const { return steering_test_max_; }
    bool outsideDriveRange() const { return commanded_servo_<options_.servo_min-1e-9||commanded_servo_>options_.servo_max+1e-9; }
    RawOutput tick(double steady_now, double ros_now, bool exclusive_driver_ready);
    // Caller enables this floor only for an authorized planning drive tick.
    // The original overload preserves manual/bench ramps and its binary ABI.
    RawOutput tick(double steady_now, double ros_now, bool exclusive_driver_ready,
                   double minimum_drive_erpm);
    bool healthy(double steady_now, double ros_now) const;
    bool stationary(double steady_now, double ros_now) const;
    TrialState state() const { return state_; }
    // A latched fault reported by the VESC itself (nonzero fault code). The node then releases with
    // 0A instead of brake/hold. Cleared by an accepted reset().
    bool vescFault() const { return vesc_fault_; }
    const std::string& reason() const { return reason_; }
    bool ownsOutput() const { return output_owned_; }
    bool manualActive() const { return state_ == TrialState::Running; }
    bool continuousManualActive() const { return manualActive() && axis_ == RawAxis::Manual; }
    double commandedServoPosition() const { return commanded_servo_; }
    double commandedMotorErpm() const { return commanded_erpm_; }
    double targetMotorErpm() const { return target_erpm_; }
    double requestedServoPosition() const { return target_servo_; }
    const RawOptions& options() const { return options_; }
    double remaining(double steady_now) const;

private:
    bool validTarget(RawAxis axis, double erpm, double servo, bool allow_reverse = false) const;
    bool validCommandAge(RawAxis axis, double age) const;
    double manualTimeout(RawAxis axis) const;
    bool checkClock(double steady_now, double ros_now);
    bool checkRunning(double steady_now, double ros_now);
    bool checkMotorProgress(double steady_now);
    // Returns true when the sample is within the current limit.
    bool checkCurrent(const TelemetrySample& sample, double steady_now);
    // recoverable: a planning pause may resume without RESET. vesc_fault: the VESC reported a fault code.
    void invalidateTelemetry(const std::string& reason, bool recoverable = false, bool vesc_fault = false);
    RawOutput restingOutput() const;
    void clearDriveState();
    void pauseOrLatch(const std::string& reason, bool recoverable);
    bool timerStalled(double steady_now) const;
    std::string timerStallReason(double steady_now) const;
    bool tickStopRamp(double steady_now, double dt);
    int updateReversalWait(double steady_now);
    void rampMotorCommand(int target_dir, double dt, double minimum_drive_erpm);
    void beginRunning(RawAxis axis, double erpm, double servo, double duration, double steady_now, double manual_at);

    RawOptions options_;
    TrialState state_;
    std::string reason_ = "waiting for raw telemetry; calibration is unverified";
    bool output_owned_ = false;
    bool telemetry_ok_ = false;
    std::optional<TelemetrySample> sample_;
    // The last accepted samples (stamp, raw ERPM), a ring of kStopRampStartWindow for the ramp start (recentMaxErpm).
    struct RecentErpm { double stamp_s = 0.0, erpm = 0.0; };
    std::array<RecentErpm, kStopRampStartWindow> recent_erpm_{};
    int recent_count_ = 0, recent_next_ = 0;
    std::optional<double> last_steady_now_, last_ros_now_;
    std::optional<double> stationary_since_, last_tick_;
    std::optional<double> stalled_since_;
    std::optional<double> overcurrent_since_;
    std::deque<double> overcurrent_spikes_;
    RawAxis axis_ = RawAxis::Motor;
    double received_at_ = 0.0;
    double started_at_ = 0.0;
    double last_manual_at_ = 0.0;
    double duration_s_ = 0.0;
    double target_erpm_ = 0.0;
    double target_servo_ = 0.50;
    double commanded_erpm_ = 0.0;
    // Sign of the last non-zero drive command in this session (kept across a key release) and when the operator
    // asked for the other direction. Only these decide a reversal: a measured roll-back or a one-sample jump of the
    // reported speed with a same-direction command keeps driving (11-15 review).
    int last_drive_dir_ = 0;
    std::optional<double> reversal_since_;
    double reversal_min_old_erpm_ = 0.0; // lowest old-way speed since the press
    bool reversal_waiting_ = false;
    std::string reversal_wait_end_;
    // 마지막 송신 명령을 보존합니다. 최초 값은 센서값이 아닌 중립 후보 가정입니다.
    double commanded_servo_ = 0.50;
    // 사용자가 정지 중 설정하는 조향 전용 시험 한계. 일반 주행 한계와 분리하며 재시작 시 초기화합니다.
    double steering_test_min_, steering_test_max_;
    bool planning_recovery_ = false, planning_wait_ = false;
    struct StopRamp {
        std::string reason;       // the planning pause reason, kept for the stop at the end
        double rate_erpm_s = 0.0; // command decrease per second
        double end_erpm = 0.0;    // hand over to the stop output once the measured ERPM is at or below this
        double command_end_erpm = 0.0; // the command stops falling here (2026-11-20; end_erpm unless set)
        std::optional<double> at_end_since; // the command reached command_end_erpm (waiting for the measured speed)
        unsigned recent_low = 0;                // bit i: the i-th newest counted sample was at or below end_erpm
        std::optional<double> counted_stamp;    // stamp of the last sample counted (each sample counts once)
    };
    std::optional<StopRamp> stop_ramp_;
    bool vesc_fault_ = false;
    std::string telemetry_issue_ = "NO_TELEMETRY";
};

} // namespace nomad
