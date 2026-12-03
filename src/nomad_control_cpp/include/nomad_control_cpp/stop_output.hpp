#pragma once
// Stop output policy (2026-11-13). Decides what the controller sends while it owns the VESC but is
// not driving: 0A coast, VESC brake current, or VESC handbrake hold. ROS-free so it can be unit
// tested (test/test_stop_output.cpp).
//
// - Brake current is speed-dependent damping: it slows a rolling motor but cannot hold at standstill.
// - The handbrake (fixed current vector) holds at standstill. Firmware 5.03 forces the motor phase to
//   0 while it is applied, so the VESC then reports ERPM ~0 even if the rotor slips by whole poles.
//   The hold is therefore latched until the next drive command, and the reported ERPM is marked
//   invalid while it lasts.
// - The hold is entered only from healthy telemetry at or below hold_below_erpm, and only when the
//   handbrake can be delivered (the driver subscribes to the handbrake topic).
// - A real hold reads ~0 ERPM. A recently received reading (even one the controller rejected, e.g.
//   an overspeed sample) above holdReleaseErpm() after kHoldGraceS, or a handbrake topic that lost its
//   subscriber, means the hold is not in effect: fall back to the brake current (0A if the brake is
//   disabled) and select again on later samples.
// - A latched VESC fault code releases with 0A so a power stage that reported a fault is not driven
//   again. Software overcurrent, overspeed, stall and other latches keep the brake/hold.
//
// 구동 부하로 유지 전류를 정하는 부분(hold_min_current_a > 0)은 stop_load_estimator.hpp(StopLoadEstimator).
#include "nomad_control_cpp/stop_load_estimator.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace nomad {

enum class StopOutputKind { Coast, Brake, Hold };

inline const char* stopOutputKindName(StopOutputKind kind) {
    switch (kind) {
    case StopOutputKind::Brake: return "brake";
    case StopOutputKind::Hold: return "hold";
    case StopOutputKind::Coast: break;
    }
    return "coast";
}

// Inputs for one decision.
struct StopOutputInput {
    double steady_now = 0.0;
    bool telemetry_healthy = false; // last sample fresh and passed the controller's checks (hold entry)
    bool erpm_recent = false;       // a sample (accepted or not) arrived recently (hold release check)
    double erpm = 0.0;              // last reported ERPM
    bool vesc_fault = false;        // latched VESC fault code
    bool hold_available = true;     // the handbrake topic has a subscriber (patched vesc_driver)
};

struct StopOutputCommand {
    StopOutputKind kind = StopOutputKind::Coast;
    double current_a = 0.0;
};

class StopOutput {
public:
    // Brake/handbrake current limit; the Pi4 vesc_driver yaml clips at brake_max/handbrake_max 30 A.
    static constexpr double kMaxCurrentA = 30.0;
    static constexpr double kMaxHoldBelowErpm = 2000.0;
    static constexpr double kMaxLoadGain = 5.0;
    static constexpr double kMaxRollingCurrentA = 30.0;
    // A hold that still reads high this long after it started is treated as not holding.
    static constexpr double kHoldGraceS = 0.10;

    explicit StopOutput(StopOutputConfig config = {}) : config_(config), load_(config) {
        const auto within = [](double value, double low, double high) {
            return std::isfinite(value) && value >= low && value <= high;
        };
        if (!within(config_.brake_current_a, 0.0, kMaxCurrentA))
            throw std::invalid_argument("stop_brake_current_a must be within 0..30 A");
        if (!within(config_.hold_current_a, 0.0, kMaxCurrentA))
            throw std::invalid_argument("stop_handbrake_current_a must be within 0..30 A");
        if (!within(config_.hold_below_erpm, 0.0, kMaxHoldBelowErpm))
            throw std::invalid_argument("stop_handbrake_below_erpm must be within 0..2000 ERPM");
        if (!within(config_.hold_min_current_a, 0.0, config_.hold_current_a))
            throw std::invalid_argument("stop_handbrake_min_current_a must be within 0..stop_handbrake_current_a");
        if (!within(config_.hold_load_gain, 0.0, kMaxLoadGain))
            throw std::invalid_argument("stop_handbrake_load_gain must be within 0..5");
        if (!within(config_.hold_rolling_current_a, 0.0, kMaxRollingCurrentA))
            throw std::invalid_argument("stop_handbrake_rolling_current_a must be within 0..30 A");
        if (!within(config_.hold_margin_a, 0.0, kMaxCurrentA))
            throw std::invalid_argument("stop_handbrake_margin_a must be within 0..30 A");
    }

    const StopOutputConfig& config() const { return config_; }
    bool brakeEnabled() const { return config_.brake_current_a > 0.0; }
    bool holdEnabled() const { return config_.hold_current_a > 0.0; }
    bool loadHoldEnabled() const { return holdEnabled() && config_.hold_min_current_a > 0.0; }
    // Above this recently received |ERPM| (accepted or rejected sample), kHoldGraceS after the hold began, a
    // running hold is considered ineffective (a real hold reads ~0).
    double holdReleaseErpm() const { return std::max(2.0 * config_.hold_below_erpm, config_.hold_below_erpm + 200.0); }

    // A nonzero drive command was sent (every control tick while driving, with the ERPM sent to the VESC):
    // the hold ends and the next stop selects again. The first call after a stop, or a change of direction,
    // starts a new drive record.
    void onDrive(double commanded_erpm) {
        load_.onDrive(commanded_erpm);
        hold_since_.reset();
        last_.reset();
    }

    // The drive ends with a commanded speed ramp (a planning stop, 2026-11-13): the hold is selected as if the stop
    // happened now. Later samples (ramp samples) are never settled and do not count as launch current; from
    // kRampIgnoreS on, a usable one can only raise the load (a slope or obstacle met during the ramp, or a downhill
    // the speed PID cannot slow). Movement still counts. No effect outside a drive or when already ramping.
    // end_erpm: where the controller's ramp command stops falling (the node passes the same value to raw_trial as
    // its command end); it defaults to hold_below_erpm, which is what the node uses unless
    // planning.stop_ramp_command_erpm is set (2026-11-20).
    void beginStopRamp(double steady_now, std::optional<double> end_erpm = std::nullopt) {
        load_.beginStopRamp(steady_now, end_erpm);
    }

    // The ramp was cancelled and the drive goes on: the next drive command starts a new record, as after a stop.
    void cancelStopRamp() { load_.cancelStopRamp(); }
    bool stopRampActive() const { return load_.stopRampActive(); }

    // One VESC telemetry sample while driving: avg_iq (A) and the reported ERPM. Ignored outside a drive.
    void observeDrive(double steady_now, double iq_a, double erpm) { load_.observeDrive(steady_now, iq_a, erpm); }

    StopOutputCommand decide(const StopOutputInput& in) {
        load_.endDrive();
        if (in.vesc_fault) {
            hold_since_.reset();
            return remember({StopOutputKind::Coast, 0.0});
        }
        const bool finite_erpm = std::isfinite(in.erpm);
        const bool reads_high = in.erpm_recent && finite_erpm && hold_since_ &&
                                in.steady_now - *hold_since_ >= kHoldGraceS && std::abs(in.erpm) > holdReleaseErpm();
        if (hold_since_ && (!in.hold_available || reads_high)) {
            if (reads_high) load_.markEscalated();
            hold_since_.reset();
            ++holds_abandoned_;
        }
        if (!hold_since_ && holdEnabled() && in.hold_available && in.telemetry_healthy && finite_erpm &&
            std::abs(in.erpm) <= config_.hold_below_erpm) {
            hold_since_ = in.steady_now;
            hold_current_a_ = selectHoldCurrent();
        }
        if (hold_since_) return remember({StopOutputKind::Hold, hold_current_a_});
        if (brakeEnabled()) return remember({StopOutputKind::Brake, config_.brake_current_a});
        return remember({StopOutputKind::Coast, 0.0});
    }

    bool holding() const { return hold_since_.has_value(); }
    // While the handbrake is held the reported ERPM is a frozen ~0, not a measurement.
    bool erpmValid() const { return !holding(); }
    double holdSeconds(double steady_now) const {
        return hold_since_ ? std::max(0.0, steady_now - *hold_since_) : 0.0;
    }
    // Holds given up because they read high or lost the handbrake subscriber (diagnostics).
    unsigned holdsAbandoned() const { return holds_abandoned_; }
    // Last stop output since the last drive command, if any.
    const std::optional<StopOutputCommand>& last() const { return last_; }
    // Basis and load L (A above rolling) that sized the hold in effect; None/empty otherwise.
    HoldBasis holdBasis() const { return holding() ? hold_basis_ : HoldBasis::None; }
    std::optional<double> holdLoadA() const { return holding() ? hold_load_a_ : std::nullopt; }
    // Electrical revolutions driven since the last hold whose current was not reused (SamePlace); ~62 per metre.
    double movedErev() const { return load_.movedErev(); }

private:
    // 새 유지의 전류와 그 근거(holdBasis, holdLoadA)를 부하 추정에서 받는다.
    double selectHoldCurrent() {
        const HoldSizing sizing = load_.selectHold(loadHoldEnabled());
        hold_basis_ = sizing.basis;
        hold_load_a_ = sizing.load_a;
        return sizing.current_a;
    }

    StopOutputCommand remember(StopOutputCommand command) {
        last_ = command;
        return command;
    }

    StopOutputConfig config_;
    StopLoadEstimator load_;  // 주행 기록과 유지 전류 크기(stop_load_estimator.hpp)
    std::optional<double> hold_since_;
    std::optional<StopOutputCommand> last_;
    unsigned holds_abandoned_ = 0;
    double hold_current_a_ = 0.0;
    HoldBasis hold_basis_ = HoldBasis::None;
    std::optional<double> hold_load_a_;
};

// Long-hold warning (2026-11-17). Display only: the hold current is not changed.
// - Lowering a hold automatically is unsafe. While the handbrake holds, the VESC reports ERPM ~0, so a slip on a
//   slope would go unseen.
// - The motor temperature is not measured. The copper loss during a hold is about 1.5 * R * I^2, the same
//   estimate as the load-sized hold notes (stop_load_estimator.hpp): ~15 W at 30 A, ~2.6 W at 12.5 A.
// - Field history: on 11-13 the motor got very hot after tens of seconds at 30 A during LPP pauses
//   (vesc_config_20261112/README.md). On 11-16, 3 of 60 holds at 30 A lasted over 10 s.
inline constexpr double kMotorPhaseResistanceOhm = 0.0112; // VESC motor configuration (motor R)
inline constexpr double kLongHoldCurrentA = 25.0;           // warn for a hold at or above this current
inline constexpr double kLongHoldWarnS = 10.0;              // that lasts this long,
inline constexpr double kLongHoldRepeatS = 30.0;            // and again every 30 s while it lasts

inline double holdCopperLossW(double current_a) {
    return 1.5 * kMotorPhaseResistanceOhm * current_a * current_a;
}

inline bool longHold(double hold_s, double current_a) {
    return current_a >= kLongHoldCurrentA && hold_s >= kLongHoldWarnS;
}

class LongHoldWarning {
public:
    // hold_s: how long the current hold has lasted (0 when not holding). True when a warning line is due:
    // once when a hold reaches kLongHoldWarnS, then every kLongHoldRepeatS while it lasts.
    bool due(double hold_s, double current_a) {
        const bool new_hold = hold_s < last_hold_s_;
        last_hold_s_ = hold_s;
        if (new_hold || hold_s <= 0.0 || current_a < kLongHoldCurrentA) next_s_ = kLongHoldWarnS;
        if (hold_s <= 0.0 || current_a < kLongHoldCurrentA || hold_s < next_s_) return false;
        next_s_ = hold_s + kLongHoldRepeatS;
        return true;
    }

private:
    double next_s_ = kLongHoldWarnS;
    double last_hold_s_ = 0.0;
};

} // namespace nomad
