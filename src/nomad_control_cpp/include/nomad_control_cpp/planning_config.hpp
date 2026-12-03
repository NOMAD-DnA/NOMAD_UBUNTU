#pragma once
// LPP 계획 설정(planning.*)을 읽고 검사한다. 노드 시작 때 한 번 쓰며, 읽는 순서·기본값·거부 문구가 노드와 같다.
// 설정을 읽는 일은 노드가 lookup 함수로 넘기므로(노드: read-only ROS 파라미터 선언) ROS 없이 단위 시험
// (test_planning_config.cpp)으로 확인한다.
#include "nomad_control_cpp/control_limits.hpp"
#include "nomad_control_cpp/planning_command.hpp"
#include "nomad_control_cpp/planning_speed_feedback.hpp"
#include "nomad_control_cpp/planning_start_gate.hpp"
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nomad {

// planning.* 검사에 쓰는, 먼저 읽힌 다른 설정 값
struct PlanningConfigContext {
    bool commissioning = false;          // mode=commission
    double motor_max_erpm = limits::kMotorMaxErpm;  // commissioning.motor_max_erpm
    double speed_pid_min_erpm = 50.0;    // speed_pid_min_erpm
    double stop_ramp_end_erpm = 200.0;   // 감속 인계 속도: stop_handbrake_below_erpm, 0이면 200
    double max_stop_ramp_s = 1.0;        // RawTrialController::kMaxStopRampS
    double stationary_erpm = 50.0;       // commissioning.stationary_erpm
    double overspeed_erpm = 2500.0;      // commissioning.overspeed_erpm
    double motor_ramp_erpm_s = 1200.0;   // commissioning.motor_ramp_erpm_s
};

// 검사를 통과한 planning.* 값(기본값은 설정 기본값과 같다)
struct PlanningConfig {
    bool headless = false, resume_after_stop = false, measured_speed_control = false, allow_estimated = false;
    double start_hold_s = .75, restart_cooldown_s = 1, min_start_erpm = 0, feedback_limit_erpm = 0;
    double min_running_erpm = 0, link_resume_stable_s = .3, stop_ramp_s = 0, stop_ramp_command_erpm = 0;
    PlanningCalibration calibration;
    int feedback_sign = 0;               // planning.feedback_erpm_sign
};

// lookup(이름, 기본값)은 그 설정을 선언하고 값을 돌려준다. 잘못된 값이면 노드와 같은 문구로 invalid_argument를 던진다.
// stop_ramp_checked(지금까지의 값)는 감속 설정(stop_ramp_s, stop_ramp_command_erpm) 검사 직후 한 번 불린다.
template <typename Lookup, typename StopRampChecked>
PlanningConfig loadPlanningConfig(const PlanningConfigContext& context, Lookup&& lookup,
                                  StopRampChecked&& stop_ramp_checked) {
    const auto flag = [&](const char* name, bool value) -> bool { return lookup(std::string(name), value); };
    const auto number = [&](const char* name, double value) -> double { return lookup(std::string(name), value); };
    const auto integer = [&](const char* name, int value) -> int { return lookup(std::string(name), value); };
    const auto numbers = [&](const char* name, const std::vector<double>& value) -> std::vector<double> {
        return lookup(std::string(name), value);
    };
    PlanningConfig c;
    c.headless=flag("planning.headless",false);
    // Headless planning drives the raw commission controller only; other modes have no raw controller.
    if(c.headless&&!context.commissioning)
        throw std::invalid_argument("planning.headless requires mode=commission");
    c.resume_after_stop=flag("planning.resume_after_stop",false);
    c.start_hold_s=number("planning.start_hold_s",0.75);
    c.restart_cooldown_s=number("planning.restart_cooldown_s",1.0);
    c.min_start_erpm=number("planning.minimum_start_erpm",0.0);
    c.feedback_limit_erpm=number("planning.feedback_limit_erpm",0.0);
    c.measured_speed_control=flag("planning.measured_speed_control",false);
    c.min_running_erpm=number("planning.minimum_running_erpm",
        c.headless&&c.measured_speed_control?700.0:0.0);
    if(!std::isfinite(c.min_running_erpm)||c.min_running_erpm<0||
       c.min_running_erpm>context.motor_max_erpm||
       (c.min_running_erpm>0&&(!c.headless||!c.measured_speed_control||
         c.min_running_erpm>c.feedback_limit_erpm)))
        throw std::invalid_argument("planning running floor requires measured headless mode and bounded ERPM");
    // 2026-11-13: LPP STOP / lost LPP input ramp the speed down over this many seconds first (0 = stop at once).
    // 2026-11-17: after a stop caused by LPP input loss (Wi-Fi), resume only after this long of continuous fresh
    // commands (0 = at once, as before). On 11-16 the car stopped and restarted 0.1-0.44 s later 6 times.
    c.link_resume_stable_s=number("planning.link_resume_stable_s",0.3);
    if(!std::isfinite(c.link_resume_stable_s)||c.link_resume_stable_s<0||c.link_resume_stable_s>2.0)
        throw std::invalid_argument("planning.link_resume_stable_s="+std::to_string(c.link_resume_stable_s)+" outside 0 <= x <= 2");
    c.stop_ramp_s=number("planning.stop_ramp_s",0.0);
    // 2026-11-20: where the ramp command stops falling, separate from the measured handover speed (the handbrake
    // entry, stop_handbrake_below_erpm, 200 if that is 0). 0 = not set: the same as the handover (as before 11-20;
    // the same 0 rule the ramp uses for stop_handbrake_below_erpm); else speed_pid_min_erpm <= x <= the handover.
    // Below the VESC s_pid_min_erpm (speed_pid_min_erpm, 50) the VESC drops the speed PID for a duty-0 brake of a
    // few amps (bemf/R), so the PID's 30-50 A braking on a steep downhill during the 0.6 s wait would be lost
    // (review 11-20); a 0 ERPM command end would be a release. Above the handover the measured speed could not get
    // there on flat ground.
    c.stop_ramp_command_erpm=number("planning.stop_ramp_command_erpm",0.0);
    if(c.stop_ramp_command_erpm!=0.0&&(!std::isfinite(c.stop_ramp_command_erpm)||
       c.stop_ramp_command_erpm<context.speed_pid_min_erpm||c.stop_ramp_command_erpm>context.stop_ramp_end_erpm))
        throw std::invalid_argument("planning.stop_ramp_command_erpm must be 0 (not set: the handover) or within [speed_pid_min_erpm, the handover: stop_handbrake_below_erpm, 200 if 0]");
    if(!std::isfinite(c.stop_ramp_s)||c.stop_ramp_s<0||c.stop_ramp_s>context.max_stop_ramp_s||
       (c.stop_ramp_s>0&&(!c.headless||!c.resume_after_stop||!c.measured_speed_control)))
        throw std::invalid_argument("planning.stop_ramp_s must be within 0..1 s and needs headless measured planning that resumes after a stop");
    stop_ramp_checked(static_cast<const PlanningConfig&>(c));
    if(!std::isfinite(c.feedback_limit_erpm)||c.feedback_limit_erpm<0||c.feedback_limit_erpm>2500)
        throw std::invalid_argument("invalid autonomous feedback ERPM limit");
    // 2026-12-03: the measured-speed slowdown (above feedback limit + stationary_erpm) must start below the hard
    // overspeed latch, or a downhill latches (RESET) before the slowdown can act. Deployed 1200 vs 2500.
    if(c.measured_speed_control&&
       c.feedback_limit_erpm+context.stationary_erpm>=context.overspeed_erpm)
        throw std::invalid_argument("planning.feedback_limit_erpm="+std::to_string(c.feedback_limit_erpm)+
            " + commissioning.stationary_erpm must stay below commissioning.overspeed_erpm="+
            std::to_string(context.overspeed_erpm));
    // 출발 게이트·속도 피드백 설정 검사: 노드가 같은 값으로 만들 때와 같은 자리에서 같은 문구로 거부한다.
    (void)PlanningStartGate(c.start_hold_s,c.restart_cooldown_s,c.min_start_erpm);
    if(c.measured_speed_control){
        if(!c.headless||c.feedback_limit_erpm<=0)
            throw std::invalid_argument("measured speed control requires headless planning and a positive feedback limit");
        (void)PlanningSpeedFeedback(c.feedback_limit_erpm,context.stationary_erpm,1.0,context.motor_ramp_erpm_s);
    }
    if(c.resume_after_stop&&!c.headless)
        throw std::invalid_argument("planning pause resume requires headless mode");
    c.allow_estimated=flag("planning.allow_estimated_calibration",false);
    if(c.allow_estimated&&!c.headless)
        throw std::invalid_argument("estimated calibration opt-in requires headless planning mode");
    c.calibration.verified=flag("planning.calibration_verified",false);
    c.calibration.erpm_per_mps=number("planning.erpm_per_mps",0.0);
    c.calibration.servo_per_rad=number("planning.servo_per_rad",0.0);
    c.calibration.servo_zero=number("planning.servo_zero",0.5);
    c.calibration.max_mps=number("planning.max_mps",0.0);
    c.calibration.max_rad=number("planning.max_rad",0.0);
    c.calibration.steering_rads=numbers("planning.steering_rads",std::vector<double>{});
    c.calibration.steering_servos=numbers("planning.steering_servos",std::vector<double>{});
    c.feedback_sign=integer("planning.feedback_erpm_sign",0);
    if(c.calibration.verified&&c.feedback_sign!=1&&c.feedback_sign!=-1)
        throw std::invalid_argument("planning.feedback_erpm_sign must be measured as +1 or -1");
    return c;
}

// 감속 설정 검사 직후에 할 일이 없을 때
template <typename Lookup>
PlanningConfig loadPlanningConfig(const PlanningConfigContext& context, Lookup&& lookup) {
    return loadPlanningConfig(context, std::forward<Lookup>(lookup), [](const PlanningConfig&) {});
}

} // namespace nomad
