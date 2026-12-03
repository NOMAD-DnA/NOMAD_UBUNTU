#include "nomad_control_cpp/controller_node.hpp"
#include "nomad_control_cpp/trial_controller.hpp"
#include "nomad_control_cpp/raw_trial.hpp"
#include "nomad_control_cpp/stability_guard.hpp"
#include "nomad_control_cpp/planning_command.hpp"
#include "nomad_control_cpp/planning_start_gate.hpp"
#include "nomad_control_cpp/planning_supervisor.hpp"
#include "nomad_control_cpp/planning_speed_feedback.hpp"
#include "nomad_control_cpp/control_limits.hpp"
#include "nomad_control_cpp/stop_output.hpp"
#include "nomad_control_cpp/motor_output.hpp"
#include "nomad_control_cpp/vesc_telemetry.hpp"
#include "nomad_control_cpp/wire_stamp.hpp"
#include "nomad_control_cpp/link_monitor.hpp"
#include "nomad_control_cpp/slip_monitor.hpp"
#include "nomad_control_cpp/trace_summary.hpp"
#include "nomad_thermal/thermal_guard.hpp"
#ifdef NOMAD_ENABLE_PLANNING
#include <nomad_interfaces/msg/drive_command.hpp>
#include <nomad_interfaces/msg/vehicle_state.hpp>
#include <nomad_interfaces/msg/module_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#endif
#include <sensor_msgs/msg/imu.hpp>
#include "calibration.hpp"
#include "nomad_control_cpp/srv/manual_control.hpp"
#include "nomad_control_cpp/srv/commissioning_control.hpp"
#include "nomad_control_cpp/srv/set_steering_range.hpp"
#include "json.hpp"
#include <cctype>
#include <cstdio>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vesc_msgs/msg/vesc_state_stamped.hpp>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace std;
// Exception: inside rclcpp::Node subclasses, Node::make_shared/make_unique (static members added by
// RCLCPP_SMART_PTR_DEFINITIONS) hide the free functions, so those calls stay std::-qualified.

namespace nomad {
namespace {
// 하나의 출력 소유자가 수동/LPP 입력을 중재합니다. monitor는 장치 publisher를 만들지 않습니다.
class ControllerNodeImpl final : public ControllerNode {
public:
    explicit ControllerNodeImpl(const rclcpp::NodeOptions& options)
        : ControllerNode(options) {
        bool sim_time = false;
        get_parameter("use_sim_time", sim_time);
        if (sim_time) throw invalid_argument("real VESC trial requires use_sim_time=false");
        time_guard_ = add_on_set_parameters_callback([](const vector<rclcpp::Parameter>& params) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto& p : params) {
                if (p.get_name() == "use_sim_time" && p.as_bool()) {
                    result.successful = false;
                    result.reason = "VESC trial cannot switch to simulation time";
                }
            }
            return result;
        });

        const string mode = parameter<string>("mode", "monitor");
        if (mode != "monitor" && mode != "bench" && mode != "commission")
            throw invalid_argument("mode must be monitor, bench or commission");
        commissioning_ = mode == "commission";
        options_.actuation_enabled = mode != "monitor";
        options_.calibration_verified = parameter<bool>("calibration_verified", false);
        options_.hardware_timeout_verified = parameter<bool>("hardware_timeout_verified", false);
        options_.target_speed_mps = parameter<double>("target_speed_mps", 0.0);
        options_.target_steering_rad = parameter<double>("target_steering_rad", 0.0);
        options_.duration_s = parameter<double>("trial_duration_s", 1.0);
        options_.telemetry_timeout_s = parameter<double>("telemetry_timeout_s", 0.30);
        options_.max_tick_gap_s = parameter<double>("max_tick_gap_s", 0.20);
        options_.stationary_hold_s = parameter<double>("stationary_hold_s", 0.50);
        options_.stationary_erpm = parameter<double>("stationary_erpm", 50.0);
        options_.stationary_speed_mps = parameter<double>("stationary_speed_mps", 0.03);
        options_.current_limit_a = parameter<double>("current_limit_a", 30.0);
        options_.acceleration_mps2 = parameter<double>("acceleration_mps2", 0.20);
        options_.steering_rate_radps = parameter<double>("steering_rate_radps", 0.30);
        options_.steering_settle_s = parameter<double>("steering_settle_s", 0.30);
        options_.manual_timeout_s = parameter<double>("manual_timeout_s", 0.35);
        // 2026-11-12/13: stop/pause/fault release. Brake current is speed-dependent damping (slows a rolling
        // motor, does not hold); near standstill the VESC handbrake holds the rotor (slope roll-back). 0 disables
        // either; both 0 = the old 0A coast. Selection, hold latch/fallback and the 0A release on a VESC fault
        // code live in StopOutput (stop_output.hpp), which also validates the ranges (0..30 A, 0..2000 ERPM).
        // 2026-11-13: stop_handbrake_min_current_a > 0 sizes the handbrake from the drive load
        // seen in the last drive's VESC avg_iq (min..stop_handbrake_current_a); 0 keeps a fixed hold current.
        {
            StopOutputConfig stop;
            stop.brake_current_a = parameter<double>("stop_brake_current_a", 0.0);
            stop.hold_current_a = parameter<double>("stop_handbrake_current_a", 0.0);
            stop.hold_below_erpm = parameter<double>("stop_handbrake_below_erpm", 200.0);
            stop.hold_min_current_a = parameter<double>("stop_handbrake_min_current_a", 0.0);
            stop.hold_load_gain = parameter<double>("stop_handbrake_load_gain", stop.hold_load_gain);
            stop.hold_rolling_current_a = parameter<double>("stop_handbrake_rolling_current_a", stop.hold_rolling_current_a);
            stop.hold_margin_a = parameter<double>("stop_handbrake_margin_a", stop.hold_margin_a);
            stop_output_ = StopOutput(stop);
        }
        // 2026-11-13: after each restart (stop output -> nonzero speed) log every control tick for this long,
        // to see how fast the VESC speed PID rebuilds torque (hill start, s_pid_kp/ki tuning). 0 = off.
        restart_trace_s_ = parameter<double>("restart_trace_s", 3.0);
        if (!isfinite(restart_trace_s_) || restart_trace_s_ < 0.0 || restart_trace_s_ > 5.0)
            throw invalid_argument("restart_trace_s must be within 0..5 s");
        // 2026-11-19: the per-tick [RESTART_TRACE]/[STOP_RAMP] lines (50 per second) are off by default; each
        // restart and stop ramp ends with one summary line instead (trace_summary.hpp: the team GUI reads only
        // about 1 KiB of this log per second). true = also the per-tick lines, for bench PID analysis.
        trace_every_tick_ = parameter<bool>("trace_every_tick", false);
        // 정지 유지(브레이크·핸드브레이크)는 후보 설정입니다. 핸드브레이크 중에는 VESC ERPM이 0으로 고정돼
        // 미끄러짐을 볼 수 없고 내리막 정지는 시험하지 않았으므로 지상/경사 주행 모드는 계속 막습니다.
        const auto environment = parameter<string>("operation_environment", "raised_bench");
        if (environment != "raised_bench")
            throw invalid_argument("ground driving unavailable: downhill braking/hold and stability not validated");
        loadStability();
        if (commissioning_) {
            if (options_.calibration_verified)
                throw invalid_argument("raw commissioning must keep calibration_verified=false");
            raw_options_ = loadRawOptions();
            raw_controller_ = std::make_unique<RawTrialController>(raw_options_);
        } else {
            calibration_ = loadCalibration();
            controller_ = std::make_unique<TrialController>(calibration_, options_);
        }

        const auto telemetry_topic = parameter<string>("telemetry_topic", "/sensors/core");
        const auto speed_topic = parameter<string>("motor_speed_topic", "/commands/motor/speed");
        const auto current_topic = parameter<string>("motor_current_topic", "/commands/motor/current");
        const auto servo_topic = parameter<string>("servo_topic", "/commands/servo/position");
        const auto brake_topic = parameter<string>("motor_brake_topic", "/commands/motor/brake");
        vector<string> other_topics = {
            parameter<string>("motor_duty_topic", "/commands/motor/duty_cycle"),
            parameter<string>("motor_position_topic", "/commands/motor/position")};
        // Brake topic: our own output when stop braking is enabled, otherwise a competing topic.
        if (!stop_output_.brakeEnabled()) other_topics.push_back(brake_topic);
        set<string> distinct;
        for (const auto& topic : {telemetry_topic, speed_topic, current_topic, servo_topic})
            if (!distinct.insert(get_node_topics_interface()->resolve_topic_name(topic)).second)
                throw invalid_argument("topics must be distinct");
        if (stop_output_.brakeEnabled() &&
            !distinct.insert(get_node_topics_interface()->resolve_topic_name(brake_topic)).second)
            throw invalid_argument("topics must be distinct");
        const auto handbrake_topic = parameter<string>("motor_handbrake_topic", "/commands/motor/handbrake");
        if (!distinct.insert(get_node_topics_interface()->resolve_topic_name(handbrake_topic)).second)
            throw invalid_argument("topics must be distinct");
        // Without our own handbrake output, any other handbrake publisher competes for the motor.
        if (!stop_output_.holdEnabled())
            other_command_topics_.push_back(get_node_topics_interface()->resolve_topic_name(handbrake_topic));
        for (const auto& topic : other_topics) {
            const auto resolved = get_node_topics_interface()->resolve_topic_name(topic);
            if (!distinct.insert(resolved).second) throw invalid_argument("topics must be distinct");
            other_command_topics_.push_back(resolved);
        }

        if (options_.actuation_enabled) {
            const auto command_qos = rclcpp::QoS(1).reliable().durability_volatile();
            speed_pub_ = create_publisher<Scalar>(speed_topic, command_qos);
            current_pub_ = create_publisher<Scalar>(current_topic, command_qos);
            servo_pub_ = create_publisher<Scalar>(servo_topic, command_qos);
            if (stop_output_.brakeEnabled()) brake_pub_ = create_publisher<Scalar>(brake_topic, command_qos);
            if (stop_output_.holdEnabled()) handbrake_pub_ = create_publisher<Scalar>(handbrake_topic, command_qos);
        }
        motor_output_.setStopTopics(brake_pub_ != nullptr, handbrake_pub_ != nullptr);
        telemetry_sub_ = create_subscription<VescState>(telemetry_topic,
            rclcpp::QoS(1).best_effort().durability_volatile(),
            [this](VescState::ConstSharedPtr msg) { onTelemetry(*msg); });
        status_pub_ = create_publisher<std_msgs::msg::String>("~/status", 1);

        status_json_pub_ = create_publisher<std_msgs::msg::String>("~/status_json", 1);
        manual_service_ = create_service<Manual>("~/manual_control",
            [this](const shared_ptr<Manual::Request> request, shared_ptr<Manual::Response> response) {
                onManual(*request, *response);
            });
        commissioning_service_ = create_service<Commissioning>("~/commissioning_control",
            [this](const shared_ptr<Commissioning::Request> request,
                   shared_ptr<Commissioning::Response> response) {
                onCommissioning(*request, *response);
            });
        steering_range_service_=create_service<SteeringRange>("~/steering_test_range",
            [this](const shared_ptr<SteeringRange::Request> request,shared_ptr<SteeringRange::Response> response){
                // 2026-11-17: a malformed stamp (sec < 0) is refused here; rclcpp::Time(stamp) threw and ended the node.
                const auto sent=stampSeconds(request->stamp);
                const double age=sent?now().seconds()-*sent:NAN;
                response->accepted=commissioning_&&isfinite(age)&&age>=-limits::kFutureStampToleranceS&&age<=limits::kWifiManualCommandMaxAgeS&&
                    raw_controller_->setSteeringTestSpan(request->span,steadySeconds(),now().seconds());
                response->reason=response->accepted?"steering-only range applied; no actuator command sent":
                    "range refused: stop first, require fresh stationary telemetry, valid span and current command inside new range";
                if(commissioning_){response->servo_min=raw_controller_->steeringTestMin();response->servo_max=raw_controller_->steeringTestMax();}
            });
        start_service_ = create_service<Trigger>("~/start_test",
            [this](const shared_ptr<Trigger::Request>, shared_ptr<Trigger::Response> response) {
                if (commissioning_) {
                    response->success = false;
                    response->message = "commission mode requires explicit raw commissioning_control session";
                    return;
                }
                if (!stabilityReady()) { response->success=false; response->message=stability_decision_.reason; return; }
                response->success = controller_->start(steadySeconds(), now().seconds(), exclusiveDriverReady());
                response->message = controller_->reason();
            });
        stop_service_ = create_service<Trigger>("~/stop",
            [this](const shared_ptr<Trigger::Request>, shared_ptr<Trigger::Response> response) {
                stopAndRelease("operator stop");
                response->success = true;
                response->message = options_.actuation_enabled
                    ? "Trial stopped; owned output released (0A, or VESC brake/handbrake when configured), physical stop must be observed"
                    : "Monitor mode: no actuator output was created or sent";
            });
        reset_service_ = create_service<Trigger>("~/reset",
            [this](const shared_ptr<Trigger::Request>, shared_ptr<Trigger::Response> response) {
                response->success = activeReset(steadySeconds(), now().seconds());
                response->message = response->success ? activeReason()
                    : "Reset refused: need non-running state and fresh stationary telemetry";
            });
#ifdef NOMAD_ENABLE_PLANNING
        setupPlanning();
#endif
        timer_ = create_wall_timer(limits::kControlTick, [this]() { controlTick(); });
        if (commissioning_)
            RCLCPP_INFO(get_logger(), "mode=commission; raw units; trial_max_duration=%.2fs; continuous MANUAL supported; servo_center=%.3f is an unmeasured candidate",
                        raw_options_.max_duration_s, raw_options_.servo_center);
        else
            RCLCPP_INFO(get_logger(), "mode=%s; start is manual; duration=%.2fs (hard maximum 5s)",
                        mode.c_str(), options_.duration_s);
        if (handbrake_pub_ && brake_pub_)
            RCLCPP_WARN(get_logger(), "stop release = VESC brake %.1f A while |erpm| > %.0f, VESC handbrake hold %s at or below (latched until the next drive command); 0A on a latched VESC fault code. SIGKILL/power loss require verified VESC timeout.",
                        stop_output_.config().brake_current_a, stop_output_.config().hold_below_erpm, holdDescription().c_str());
        else if (handbrake_pub_)
            RCLCPP_WARN(get_logger(), "stop release = 0A coast while |erpm| > %.0f, VESC handbrake hold %s at or below (latched until the next drive command); 0A on a latched VESC fault code. SIGKILL/power loss require verified VESC timeout.",
                        stop_output_.config().hold_below_erpm, holdDescription().c_str());
        else if (brake_pub_)
            RCLCPP_WARN(get_logger(), "stop release = VESC brake current %.1f A (not a parking hold); 0A on a latched VESC fault code. SIGKILL/power loss require verified VESC timeout.", stop_output_.config().brake_current_a);
        else
            RCLCPP_WARN(get_logger(), "0A release is coast, not active braking. SIGKILL/power loss require verified VESC timeout.");
        warnUnusedParameters();
        warnMissingParameters();
    }

    // 기본 ROS signal shutdown보다 먼저 호출해 정상 Ctrl+C/SIGTERM 시 정지 출력(0A 또는 브레이크/핸드브레이크)
    // 전송 기회를 확보합니다. 이후 VESC는 timeout_msec(300 ms) 뒤 timeout_brake_current로 풀립니다.
    void prepareShutdown() noexcept override {
        if (!controller_ && !raw_controller_) return;
        activeStop("node shutting down");
        for (int i = 0; i < 5 && rclcpp::ok(); ++i) {
            try { releaseMotor(); } catch (...) { break; }
            if (activeOwnsOutput()) this_thread::sleep_for(limits::kControlTick);
        }
        // 2026-11-19: after the stop output, the end lines of a restart trace or stop ramp cut off by the shutdown
        // (no control tick runs any more; without the per-tick lines they would leave only a start/begin line).
        try {
            const double steady = steadySeconds();
            endRestartTrace(steady, "shutdown");
#ifdef NOMAD_ENABLE_PLANNING
            if (raw_controller_) tickStopRampTrace(steady);  // activeStop already ended the ramp
#endif
        } catch (...) {}
    }

private:
#ifdef NOMAD_ENABLE_PLANNING
    // 팀의 nomad_interfaces를 사용합니다. 별도의 동명 메시지를 임의 생성하지 않습니다.
    void setupPlanning() {
        planning_headless_=parameter<bool>("planning.headless",false);
        // Headless planning drives the raw commission controller only; other modes have no raw controller.
        if(planning_headless_&&!commissioning_)
            throw invalid_argument("planning.headless requires mode=commission");
        planning_resume_after_stop_=parameter<bool>("planning.resume_after_stop",false);
        planning_start_hold_s_=parameter<double>("planning.start_hold_s",0.75);
        planning_restart_cooldown_s_=parameter<double>("planning.restart_cooldown_s",1.0);
        planning_min_start_erpm_=parameter<double>("planning.minimum_start_erpm",0.0);
        planning_feedback_limit_erpm_=parameter<double>("planning.feedback_limit_erpm",0.0);
        planning_measured_speed_control_=parameter<bool>("planning.measured_speed_control",false);
        planning_min_running_erpm_=parameter<double>("planning.minimum_running_erpm",
            planning_headless_&&planning_measured_speed_control_?700.0:0.0);
        if(!isfinite(planning_min_running_erpm_)||planning_min_running_erpm_<0||
           planning_min_running_erpm_>raw_options_.motor_max_erpm||
           (planning_min_running_erpm_>0&&(!planning_headless_||!planning_measured_speed_control_||
             planning_min_running_erpm_>planning_feedback_limit_erpm_)))
            throw invalid_argument("planning running floor requires measured headless mode and bounded ERPM");
        // 2026-11-13: LPP STOP / lost LPP input ramp the speed down over this many seconds first (0 = stop at once).
        // 2026-11-17: after a stop caused by LPP input loss (Wi-Fi), resume only after this long of continuous fresh
        // commands (0 = at once, as before). On 11-16 the car stopped and restarted 0.1-0.44 s later 6 times.
        const double link_resume_s=parameter<double>("planning.link_resume_stable_s",0.3);
        if(!isfinite(link_resume_s)||link_resume_s<0||link_resume_s>2.0)
            throw invalid_argument("planning.link_resume_stable_s="+to_string(link_resume_s)+" outside 0 <= x <= 2");
        link_.setResumeStableSeconds(link_resume_s);
        planning_stop_ramp_s_=parameter<double>("planning.stop_ramp_s",0.0);
        // 2026-11-20: where the ramp command stops falling, separate from the measured handover speed (the handbrake
        // entry, stop_handbrake_below_erpm, 200 if that is 0). 0 = not set: the same as the handover (as before 11-20;
        // the same 0 rule the ramp uses for stop_handbrake_below_erpm); else speed_pid_min_erpm <= x <= the handover.
        // Below the VESC s_pid_min_erpm (speed_pid_min_erpm, 50) the VESC drops the speed PID for a duty-0 brake of a
        // few amps (bemf/R), so the PID's 30-50 A braking on a steep downhill during the 0.6 s wait would be lost
        // (review 11-20); a 0 ERPM command end would be a release. Above the handover the measured speed could not get
        // there on flat ground.
        planning_stop_ramp_command_erpm_=parameter<double>("planning.stop_ramp_command_erpm",0.0);
        if(planning_stop_ramp_command_erpm_!=0.0&&(!isfinite(planning_stop_ramp_command_erpm_)||
           planning_stop_ramp_command_erpm_<speed_pid_min_erpm_||planning_stop_ramp_command_erpm_>stopRampEndErpm()))
            throw invalid_argument("planning.stop_ramp_command_erpm must be 0 (not set: the handover) or within [speed_pid_min_erpm, the handover: stop_handbrake_below_erpm, 200 if 0]");
        if(!isfinite(planning_stop_ramp_s_)||planning_stop_ramp_s_<0||planning_stop_ramp_s_>RawTrialController::kMaxStopRampS||
           (planning_stop_ramp_s_>0&&(!planning_headless_||!planning_resume_after_stop_||!planning_measured_speed_control_)))
            throw invalid_argument("planning.stop_ramp_s must be within 0..1 s and needs headless measured planning that resumes after a stop");
        if(planning_stop_ramp_s_>0)
            RCLCPP_INFO(get_logger(),"[STOP_RAMP] LPP STOP / lost LPP input: speed command ramps to %.0f ERPM over %.2f s and stays there until the measured ERPM is %s (at most %.2f s), then the stop output; faults, operator STOP, overspeed and telemetry/driver loss stop at once",
                        stopRampCommandErpm(),planning_stop_ramp_s_,stopRampHandoverText().c_str(),RawTrialController::kStopRampSettleS);
        if(!isfinite(planning_feedback_limit_erpm_)||planning_feedback_limit_erpm_<0||planning_feedback_limit_erpm_>2500)
            throw invalid_argument("invalid autonomous feedback ERPM limit");
        // 2026-12-03: the measured-speed slowdown (above feedback limit + stationary_erpm) must start below the hard
        // overspeed latch, or a downhill latches (RESET) before the slowdown can act. Deployed 1200 vs 2500.
        if(planning_measured_speed_control_&&
           planning_feedback_limit_erpm_+raw_options_.stationary_erpm>=raw_options_.overspeed_erpm)
            throw invalid_argument("planning.feedback_limit_erpm="+to_string(planning_feedback_limit_erpm_)+
                " + commissioning.stationary_erpm must stay below commissioning.overspeed_erpm="+
                to_string(raw_options_.overspeed_erpm));
        planning_start_gate_=std::make_unique<PlanningStartGate>(planning_start_hold_s_,planning_restart_cooldown_s_,planning_min_start_erpm_);
        if(planning_measured_speed_control_){
            if(!planning_headless_||planning_feedback_limit_erpm_<=0)
                throw invalid_argument("measured speed control requires headless planning and a positive feedback limit");
            planning_speed_feedback_=std::make_unique<PlanningSpeedFeedback>(
                planning_feedback_limit_erpm_,raw_options_.stationary_erpm,1.0,raw_options_.motor_ramp_erpm_s);
        }
        if(planning_resume_after_stop_&&!planning_headless_)
            throw invalid_argument("planning pause resume requires headless mode");
        if(raw_controller_)raw_controller_->setPlanningRecovery(planning_headless_ && planning_resume_after_stop_);
        planning_allow_estimated_=parameter<bool>("planning.allow_estimated_calibration",false);
        if(planning_allow_estimated_&&!planning_headless_)
            throw invalid_argument("estimated calibration opt-in requires headless planning mode");
        planning_calibration_.verified=parameter<bool>("planning.calibration_verified",false);
        planning_calibration_.erpm_per_mps=parameter<double>("planning.erpm_per_mps",0.0);
        planning_calibration_.servo_per_rad=parameter<double>("planning.servo_per_rad",0.0);
        planning_calibration_.servo_zero=parameter<double>("planning.servo_zero",0.5);
        planning_calibration_.max_mps=parameter<double>("planning.max_mps",0.0);
        planning_calibration_.max_rad=parameter<double>("planning.max_rad",0.0);
        planning_calibration_.steering_rads=parameter<vector<double>>("planning.steering_rads",vector<double>{});
        planning_calibration_.steering_servos=parameter<vector<double>>("planning.steering_servos",vector<double>{});
        planning_feedback_sign_=parameter<int>("planning.feedback_erpm_sign",0);
        if(planning_calibration_.verified&&planning_feedback_sign_!=1&&planning_feedback_sign_!=-1)
            throw invalid_argument("planning.feedback_erpm_sign must be measured as +1 or -1");
        auto execution_calibration=planning_calibration_;
        // 초기값 사용 동의는 출력 변환에만 적용합니다. 실측 피드백 유효 상태는 바꾸지 않습니다.
        if(planning_allow_estimated_)execution_calibration.verified=true;
        planning_guard_=std::make_unique<PlanningCommandGuard>(execution_calibration,raw_options_.motor_max_erpm);
        // Reliable, as the team interface contract states (nomad_interfaces/README.md). 11-17: best effort was
        // considered, so that a command lost on Wi-Fi is not re-sent ahead of newer ones. It was not adopted: with best
        // effort, a STOP that the planner sends only once can be lost for good, and in the latching profiles the lease
        // does not cover that. Switching needs the planner to repeat STOP every cycle (planner agreement first).
        planning_sub_=create_subscription<nomad_interfaces::msg::DriveCommand>(
            "/nomad/planning/drive_command",rclcpp::QoS(1).reliable().durability_volatile(),
            [this](nomad_interfaces::msg::DriveCommand::ConstSharedPtr msg){
                PlanningCommand c;
                // The guard keeps the lenient conversion (wire_stamp.hpp). A STOP with a malformed nanosec still
                // clears the live command, and a malformed move is refused through frame "invalid".
                c.stamp=rawStampSeconds(msg->header.stamp);
                c.valid_for=rawStampSeconds(msg->valid_for);
                c.frame=msg->header.frame_id;c.speed_mps=msg->target_speed;
                c.steering_rad=msg->target_steering_angle;c.stop=msg->stop_requested;
                if(msg->header.stamp.nanosec>=1000000000u||msg->valid_for.nanosec>=1000000000u)c.frame="invalid";
                const auto ros=now().seconds(),steady=steadySeconds();
                const auto wire_stamp=stampSeconds(msg->header.stamp); // link figures only: malformed adds no age
                const auto age=wire_stamp?optional<double>{ros-*wire_stamp}:nullopt;
                link_.onCommand(steady,age);
                // STOP도 먼저 guard에 전달해 이전 이동 명령의 stamp 재사용을 막습니다.
                const bool received=planning_guard_->receive(c,ros,steady);
                if(planning_headless_&&c.stop){
                    // An out-of-order STOP rejected by the stamp fence cannot erase a newer live command.
                    if(planning_guard_->target(ros,steady))return;
                    // 2026-11-20: a planner STOP no longer clears the link-loss wait; it is only recorded for
                    // [LPP_BACK] (link_monitor.hpp onPlannerStop). A malformed valid_for counts as none.
                    link_.onPlannerStop(age,msg->valid_for.nanosec<1000000000u?c.valid_for:NAN);
                    onPlanningLost("LPP pause; waiting for fresh command","LPP STOP; reset required",steady,ros);
                    return;
                }
                if(!received&&!c.stop)link_.onRefused(age); // 2026-11-20: counted for [LPP_BACK] after a loss
                if(received){
                    // 2026-11-17: arrivals, for the link-loss resume wait. 2026-11-20: age and lease for [LPP_LOST];
                    // the first accepted command after a loss says what arrived meanwhile (late ones, STOPs).
                    if(const auto back=link_.onAccepted(steady,age,c.valid_for))
                        RCLCPP_INFO(get_logger(),"[LPP_BACK] %s",back->c_str());
                    planning_speed_=c.speed_mps;planning_angle_=c.steering_rad;
                    if(auto target=planning_guard_->target(ros,steady))
                        planning_start_gate_->update(steady,target->erpm,min(limits::kPlanningReceiveLeaseS,c.valid_for-max(0.0,ros-c.stamp)));
                    else planning_start_gate_->reset(steady,true);
                    supervisor_.onFreshCommand();
                }
                if(planning_headless_&&planning_resume_after_stop_&&!planning_guard_->target(ros,steady)){
                    // The car is already stopping in a stop ramp; an invalid or stale message does not cut it short.
                    if(raw_controller_->stopRampActive())return;
                    if(supervisor_.active())linkLost(steady,planning_guard_->targetReason(ros,steady));
                    pausePlanning("planning input unavailable; waiting for fresh command",steady,ros);return;
                }
                // 수동 제어 중 LPP STOP은 수동 세션을 빼앗지 않습니다. 전역 STOP은 모든 모드를 해제합니다.
                if(supervisor_.active()&&!planning_guard_->target(now().seconds(),steadySeconds())) {
                    stopAndRelease("planning stopped or invalid");
                }
            });
        vehicle_state_pub_=create_publisher<nomad_interfaces::msg::VehicleState>(
            "/nomad/control/vehicle_state",rclcpp::QoS(1).reliable().durability_volatile());
        // 2026-11-17 (4a): slip/stuck display from the fused localization pose (slip_monitor.hpp). Display and logs
        // only; no control decision reads it. Same topics and QoS as the planner (sensor data / reliable status).
        slip_enabled_=parameter<bool>("slip.enabled",true);
        slip_monitor_.setErpmPerMps(planning_calibration_.erpm_per_mps); // 0 (not set) keeps the 3721.88 default
        if(slip_enabled_){
            slip_odom_sub_=create_subscription<nav_msgs::msg::Odometry>(
                parameter<string>("slip.odometry_topic","/nomad/localization/odometry"),rclcpp::SensorDataQoS().keep_last(1),
                [this](nav_msgs::msg::Odometry::ConstSharedPtr m){
                    const auto& p=m->pose.pose.position;
                    if(const auto stamp=stampSeconds(m->header.stamp))slip_monitor_.onPose(*stamp,p.x,p.y,p.z,steadySeconds());
                });
            slip_status_sub_=create_subscription<nomad_interfaces::msg::ModuleStatus>(
                parameter<string>("slip.status_topic","/nomad/localization/status"),rclcpp::QoS(1).reliable(),
                [this](nomad_interfaces::msg::ModuleStatus::ConstSharedPtr m){
                    slip_monitor_.onStatus(m->state==nomad_interfaces::msg::ModuleStatus::READY,steadySeconds());
                });
        }
    }
    // One slip/stuck judgement per control tick; one log line when a detection starts or ends.
    void tickSlip(double steady) {
        const double commanded=activeState()==TrialState::Running?max(0.0,raw_controller_->commandedMotorErpm()):0.0;
        const bool driving=commanded>0.0;
        const auto event=slip_monitor_.tick(steady,commanded,stop_output_.holding());
        if(!event)return;
        if(event->state==SlipState::Stuck)
            RCLCPP_WARN(get_logger(),"[SLIP] stuck start: no progress, wheels %.0f ERPM, iq %.1f A, body %.2f m/s (display only; output unchanged)",
                        event->erpm,event->iq_a,event->body_mps);
        else if(event->state==SlipState::BackSlide)
            RCLCPP_WARN(get_logger(),"[SLIP] backslide start: body moving backward %.2f m/s while %s (display only; output unchanged)",
                        -slip_monitor_.alongSpeed().value_or(0.0),driving?"driving forward":"holding");
        else if(event->ended==SlipState::BackSlide)
            RCLCPP_WARN(get_logger(),"[SLIP] backslide end after %.1f s, %.2f m backward",event->duration_s,event->distance_m);
        else
            RCLCPP_INFO(get_logger(),"[SLIP] stuck end after %.1f s",event->duration_s);
    }
    // LPP STOP or lost LPP input (expiry, planner gone): headless auto-resume profiles pause and wait for a
    // fresh command, after a speed ramp when planning.stop_ramp_s > 0; every other profile latches a stop
    // that needs RESET.
    void onPlanningLost(const string& pause_reason,const string& stop_reason,double steady,double ros) {
        if(!planning_headless_||!planning_resume_after_stop_){stopAndRelease(stop_reason);return;}
        if(!beginStopRamp(pause_reason,steady,ros))pausePlanning(pause_reason,steady,ros);
    }
    // 2026-11-13: LPP pauses stopped the car from ~1000 ERPM within ~50 ms and it lurched. Ramp the speed command
    // down to the handbrake entry speed over planning.stop_ramp_s and keep it there until the measured speed is
    // there too (raw_trial beginStopRamp), so the handbrake follows without a brake pulse; the hold current is
    // still chosen from the drive before the ramp (stop_output beginStopRamp). Faults, operator STOP, overspeed and
    // telemetry/driver loss keep stopping at once. True while a ramp runs; false = stop at once.
    bool beginStopRamp(const string& reason,double steady,double ros) {
        if(raw_controller_->stopRampActive())return true;
        if(planning_stop_ramp_s_<=0||!supervisor_.active()||thermal_.stopped())return false;
        const double end=stopRampEndErpm(),command_end=stopRampCommandErpm(),from=raw_controller_->commandedMotorErpm();
        if(!raw_controller_->beginStopRamp(reason,steady,ros,planning_stop_ramp_s_,end,command_end))return false;
        // The command end for both: StopOutput judges the ramp samples when the command reaches it.
        stop_output_.beginStopRamp(steady,command_end);
        planning_guard_->clear();
        // 2026-11-19: the restart summary covers the drive only. Ramp ticks would count the falling command as reached
        // and their braking iq as the peak.
        endRestartTrace(steadySeconds(),"stop_ramp");
        stop_ramp_started_=steady;
        stop_ramp_summary_.emplace(command_end,end);
        // Like raw_trial's end rule, the first ramp tick counts the sample it sees, even one received before the ramp.
        stop_ramp_seen_rx_.reset();
        // end_erpm = the command end; handover_erpm only when it differs (2026-11-20, planning.stop_ramp_command_erpm).
        char handover[40]="";
        if(command_end!=end)snprintf(handover,sizeof(handover)," handover_erpm=%.0f",end);
        RCLCPP_INFO(get_logger(),"[STOP_RAMP] begin reason=%s cmd_erpm=%.0f measured_erpm=%.0f ramp_from_erpm=%.0f end_erpm=%.0f%s ramp_s=%.2f iq_a=%.2f",
                    reason.c_str(),from,last_raw_erpm_,raw_controller_->commandedMotorErpm(),command_end,handover,
                    planning_stop_ramp_s_,last_iq_);
        return true;
    }
    // The ramp hands over at the handbrake entry speed (200 ERPM if the handbrake is off): the measured speed that
    // ends it (raw_trial end_erpm).
    double stopRampEndErpm() const {
        const double hold_below=stop_output_.config().hold_below_erpm;
        return hold_below>0?hold_below:200.0;
    }
    // 2026-11-20: where the ramp command stops falling: planning.stop_ramp_command_erpm, else the handover speed.
    double stopRampCommandErpm() const {
        return planning_stop_ramp_command_erpm_>0?planning_stop_ramp_command_erpm_:stopRampEndErpm();
    }
    // The startup line's handover text: "too" when the command end is the handover speed (as before 11-20).
    string stopRampHandoverText() const {
        if(stopRampCommandErpm()==stopRampEndErpm())return "too";
        char text[48];
        snprintf(text,sizeof(text),"at or below %.0f ERPM",stopRampEndErpm());
        return text;
    }
    // While a stop ramp runs: the summary figures each control tick (and with trace_every_tick one line per
    // tick), then one line on how it ended with the summary (trace_summary.hpp StopRampSummary).
    void tickStopRampTrace(double steady) {
        if(!stop_ramp_started_)return;
        const double t=steady-*stop_ramp_started_;
        if(raw_controller_->stopRampActive()){
            const bool new_sample=last_telemetry_rx_&&last_telemetry_rx_!=stop_ramp_seen_rx_;
            stop_ramp_seen_rx_=last_telemetry_rx_;
            if(stop_ramp_summary_)
                stop_ramp_summary_->onTick(t,raw_controller_->commandedMotorErpm(),last_raw_erpm_,last_iq_,new_sample);
            if(trace_every_tick_)
                RCLCPP_INFO(get_logger(),"[STOP_RAMP] t=%.3f cmd_erpm=%.0f measured_erpm=%.0f iq_a=%.2f",
                            t,raw_controller_->commandedMotorErpm(),last_raw_erpm_,last_iq_);
            return;
        }
        // The raw controller ended the ramp on this tick's sample, before this trace saw it.
        const bool new_sample=last_telemetry_rx_&&last_telemetry_rx_!=stop_ramp_seen_rx_;
        stop_ramp_seen_rx_=last_telemetry_rx_;
        if(stop_ramp_summary_)stop_ramp_summary_->onEndTick(t,last_raw_erpm_,last_iq_,new_sample);
        RCLCPP_INFO(get_logger(),"[STOP_RAMP] end t=%.3f measured_erpm=%.0f state=%s reason=%s %s",
                    t,last_raw_erpm_,trialStateName(activeState()),activeReason().c_str(),stopRampFields().c_str());
        stop_ramp_started_.reset();
        stop_ramp_summary_.reset();
    }
    // A ramp ended on this tick and its [STOP_RAMP] end line is still to come (it is printed last in the tick).
    bool stopRampEndPending() const {
        return stop_ramp_started_&&raw_controller_&&!raw_controller_->stopRampActive();
    }
    string stopRampFields() const { return stop_ramp_summary_?stop_ramp_summary_->fields():string("wait_s=na"); }
    bool planningReady(double steady,double ros) const {
        return commissioning_&&planning_guard_&&planning_sub_&&
            count_publishers(planning_sub_->get_topic_name())==1&&planning_guard_->target(ros,steady).has_value();
    }
    void onAutonomous(const Commissioning::Request& request,Commissioning::Response& response) {
        if(planning_headless_&&request.action!=Commissioning::Request::STOP){
            response.accepted=false;response.reason="headless planner owns output";return;
        }
        // GUI는 목표를 쓰지 않고 승인 세션만 유지합니다. 목표는 매 tick의 최신 LPP 명령입니다.
        handleSession(request,response,[&]{
            const auto steady=steadySeconds(),ros=now().seconds();
            if(!planningReady(steady,ros))return false;
            const bool ok=raw_controller_->start(RawAxis::Manual,0,raw_controller_->commandedServoPosition(),
                0,steady,ros,exclusiveDriverReady());
            // handleSession has already refused malformed or stale stamps; value_or only keeps this conversion non-throwing.
            if(ok){supervisor_.activate();autonomous_heartbeat_=steady-max(0.0,ros-stampSeconds(request.stamp).value_or(ros));commissioning_axis_=4;}
            return ok;
        },[&]{
            const double steady=steadySeconds();
            if(!supervisor_.active())return false;
            if(steady-autonomous_heartbeat_>limits::kOperatorHeartbeatS){activeStop("operator heartbeat expired");return false;}
            const double ros=now().seconds();
            autonomous_heartbeat_=steady-max(0.0,ros-stampSeconds(request.stamp).value_or(ros));return true;
        },limits::kWifiManualCommandMaxAgeS);
        if(!response.accepted&&!supervisor_.active())response.reason="autonomy requires one fresh planner and verified m/s/rad calibration; stop manual control first";
    }
    void resetPlanningSpeedFeedback() {
        if(planning_speed_feedback_)planning_speed_feedback_->reset();
        planning_feedback_tick_.reset();
        planning_feedback_target_=0;
        planning_running_target_=0;
        planning_feedback_reducing_=false;
    }
    double planningExecutionTarget(double requested,double dt) {
        // Positive autonomous requests use the configured running floor; zero releases.
        // Existing measured-overspeed reduction may temporarily lower this demand.
        planning_running_target_=requested>0?max(requested,planning_min_running_erpm_):requested;
        return planning_speed_feedback_->update(planning_running_target_,last_raw_erpm_,dt);
    }
    string planningStartReason(double steady) const {
        if(!planning_measured_speed_control_)return planning_start_gate_->reason(steady);
        if(supervisor_.blocked())return activeReason();
        if(supervisor_.softStopped())return planning_wait_reason_;
        if(raw_controller_&&raw_controller_->stopRampActive())return "speed ramp before stop";
        if(planning_feedback_reducing_)return "measured overspeed; reducing speed command";
        return supervisor_.active()?"measured speed tracking":"waiting for fresh command and measured speed";
    }
    // The stop output needs the patched vesc_driver (handbrake topic); name that case explicitly.
    // Only when the rest of the driver is visible: a stopped driver drops every subscription at once.
    string driverWaitReason() const {
        const bool driver_seen=graph_telemetry_publishers_>0&&graph_speed_subscribers_>0&&graph_current_subscribers_>0;
        if(driver_seen&&handbrake_pub_&&graph_handbrake_subscribers_==0)
            return "VESC handbrake topic has no subscriber (patched vesc_driver required); waiting";
        if(driver_seen&&brake_pub_&&graph_brake_subscribers_==0)return "VESC brake topic has no subscriber; waiting";
        return "driver endpoints unavailable; waiting";
    }
    // 2026-11-19: printed when what it says changes (at most once a second), at the start of a new wait, and
    // otherwise every 10 s (trace_summary.hpp RepeatGate). It used to print every second while waiting: about
    // 400 characters, 10 % of the 11-18 corridor log the team GUI could read. The key leaves out the ages, current
    // and voltage, which change every call.
    void logPlanningWait(const string& reason,double steady,double ros) {
        char counts[160];
        snprintf(counts,sizeof(counts),"|%zu,%zu,%zu,%zu|%zu,%zu,%zu,%zu|%zu,%zu,%zu,%zu|%d|%d",
                 graph_telemetry_publishers_,graph_speed_subscribers_,graph_current_subscribers_,graph_servo_subscribers_,
                 graph_speed_publishers_,graph_current_publishers_,graph_servo_publishers_,graph_other_publishers_,
                 graph_brake_publishers_,graph_brake_subscribers_,graph_handbrake_publishers_,graph_handbrake_subscribers_,
                 static_cast<int>(last_fault_),static_cast<int>(supervisor_.blocked()));
        const string key=reason+"|"+trialStateName(activeState())+"|"+raw_controller_->telemetryIssue()+counts;
        // The [STOP_RAMP] end line of this tick already says state= and reason=. A ~420-byte wait line in the same
        // burst pushed it out of the GUI's 1 KiB read (11-18 corridor: 2 of 5 ends lost). A soft wait is held back
        // 2 s (still waiting then = its detail line). A latched stop (fault, competing publisher) prints at once: no
        // later call repeats it, and its endpoint counts and fault fields are not in the end line.
        if(stopRampEndPending()&&!supervisor_.blocked()&&activeState()!=TrialState::Fault){
            planning_wait_log_.defer(steady,2.0);return;
        }
        if(!planning_wait_log_.due(key,steady))return;
        RCLCPP_WARN(get_logger(),
            "[PLANNING_WAIT] reason=%s state=%s telemetry=%s receive_age=%.3f source_age=%.3f "
            "telemetry_publishers=%zu speed_subscribers=%zu current_subscribers=%zu servo_subscribers=%zu "
            "command_publishers=%zu,%zu,%zu other_publishers=%zu brake_pub_sub=%zu,%zu handbrake_pub_sub=%zu,%zu "
            "fault_code=%d motor_current=%.2f voltage=%.2f reset_required=%d",
            reason.c_str(),trialStateName(activeState()),raw_controller_->telemetryIssue().c_str(),
            raw_controller_->telemetryReceiveAge(steady),raw_controller_->telemetryStampAge(ros),
            graph_telemetry_publishers_,graph_speed_subscribers_,graph_current_subscribers_,graph_servo_subscribers_,
            graph_speed_publishers_,graph_current_publishers_,graph_servo_publishers_,graph_other_publishers_,
            graph_brake_publishers_,graph_brake_subscribers_,graph_handbrake_publishers_,graph_handbrake_subscribers_,
            static_cast<int>(last_fault_),last_current_,last_voltage_,static_cast<int>(supervisor_.blocked()));
    }
    // A missing module/endpoint/telemetry sample releases output and waits. Actual
    // physical faults, clock/timer failures and explicit operator STOP stay latched.
    void pausePlanning(const string& reason,double steady,double ros) {
        if(supervisor_.blocked() || activeState()==TrialState::Fault){
            if(!supervisor_.blocked())activeStop(activeReason());
            supervisor_.onPauseWhileFaulted();
            releaseMotor();return;
        }
        if(!raw_controller_->pausePlanning(reason,steady,ros)){
            const auto fault=activeReason();stopAndRelease(fault);
            logPlanningWait(fault,steady,ros);return;
        }
        planning_wait_reason_=reason;
        planning_guard_->clear();planning_start_gate_->reset(steady,true);
        resetPlanningSpeedFeedback();planning_overspeed_since_.reset();
        const bool raw_stopped=activeState()==TrialState::Stopped;
        supervisor_.onPaused(raw_stopped);
        if(raw_stopped)logRawTransition();
        closeManualSession();releaseMotor();
        logPlanningWait(reason,steady,ros);
    }
    // 2026-11-20: the input was lost while driving autonomously: one [LPP_LOST] line on why, and how old the last
    // accepted command is (link_monitor.hpp lostFields), then the link monitor opens the outage; [LPP_BACK] follows
    // when commands are accepted again. why= is last because it contains spaces. The only [LPP_LOST] writer: called
    // from the DriveCommand callback (an invalid or stale message) and from tickPlanning (expiry, publisher missing).
    void linkLost(double steady,const string& why) {
        RCLCPP_INFO(get_logger(),"[LPP_LOST] %s why=%s",link_.lostFields(steady).c_str(),why.c_str());
        link_.onLost();
    }
    void tickPlanning(double steady,double ros) {
        // 2026-11-17: how long LPP commands have kept arriving, for the link-loss resume wait (link_monitor.hpp).
        link_.updateFlow(steady,planning_guard_&&planning_guard_->target(ros,steady).has_value());
        // ESC over-temperature: release autonomous output; resume path re-arms below 70 C.
        if(thermal_.stopped()&&supervisor_.active()){
            if(planning_headless_&&planning_resume_after_stop_)pausePlanning(escOverTemp()+"; resumes below "+escResumeTemp(),steady,ros);
            else stopAndRelease(escOverTemp()+"; reset required");
            return;
        }
        if(planning_headless_ && planning_resume_after_stop_ && !supervisor_.blocked()){
            const bool driver_ready=exclusiveDriverReady(false);
            if(activeState()==TrialState::Fault || graph_competing_publishers_){
                const auto fault=activeState()==TrialState::Fault?activeReason():"competing command/telemetry publisher";
                stopAndRelease(fault);logPlanningWait(fault,steady,ros);return;
            }
            if(supervisor_.active() && (raw_controller_->planningWaitActive() || !activeHealthy(steady,ros) || !driver_ready)){
                const string reason=raw_controller_->planningWaitActive()?raw_controller_->reason():
                    !driver_ready?driverWaitReason():"telemetry unavailable; waiting";
                pausePlanning(reason,steady,ros);return;
            }
        }
        if(planning_headless_&&planning_resume_after_stop_&&supervisor_.softStopped()&&!supervisor_.blocked()){
            const bool driver_ready=exclusiveDriverReady(false);
            if(activeState()!=TrialState::Stopped){
                stopAndRelease("unexpected raw state during planning wait; reset required");
            }else if(!activeHealthy(steady,ros)||!driver_ready){
                const string issue=raw_controller_->telemetryIssue();
                planning_wait_reason_=!driver_ready?driverWaitReason():
                    issue!="READY"&&issue!="NO_TELEMETRY"?issue:"telemetry unavailable; waiting";
                releaseMotor();logPlanningWait(planning_wait_reason_,steady,ros);
            }else if(supervisor_.resumePending()&&!planning_guard_->target(ros,steady)){
                pausePlanning("planning input expired; waiting for fresh command",steady,ros);
            }else if(supervisor_.resumePending()&&planningReady(steady,ros)&&stabilityReady()&&!thermal_.stopped()){
                if(link_.resumeWaiting(steady)){
                    // A lone late command after a Wi-Fi gap: wait for a steady stream before restarting.
                    char text[96];
                    snprintf(text,sizeof(text),"LPP link recovering: waiting for %.1f s of continuous commands",
                             link_.resumeStableSeconds());
                    planning_wait_reason_=text;logPlanningWait(planning_wait_reason_,steady,ros);
                }else if(planning_measured_speed_control_){
                    const auto next=planning_guard_->target(ros,steady);
                    if(next&&raw_controller_->resumePlanning(next->erpm,next->servo,steady,ros,driver_ready)){
                        supervisor_.activate();commissioning_axis_=4;link_.clearPause();
                        resetPlanningSpeedFeedback();logRawTransition();
                    }
                }else if(planning_start_gate_->ready(steady)&&activeStationary(steady,ros)&&
                         raw_controller_->reset(steady,ros)){
                    supervisor_.onResetResume();link_.clearPause();logRawTransition();
                }
            }
        }
        if(planning_headless_&&!supervisor_.blocked()&&!supervisor_.active()&&
           activeState()==TrialState::Idle&&planningReady(steady,ros)&&
           (planning_measured_speed_control_||planning_start_gate_->ready(steady))&&stabilityReady()&&!thermal_.stopped()){
            if(raw_controller_->start(RawAxis::Manual,0,raw_controller_->commandedServoPosition(),0,
                                      steady,ros,exclusiveDriverReady())){
                supervisor_.activate();commissioning_axis_=4;resetPlanningSpeedFeedback();link_.clearPause();
            }
        }
        if(!supervisor_.active())return;
        const auto target=planning_guard_->target(ros,steady);
        if(raw_controller_->stopRampActive()){
            // A fresh moving LPP command cancels the ramp and the drive goes on; otherwise the raw tick ramps on.
            if(!target||target->erpm<=0||!planningReady(steady,ros))return;
            // 2026-11-20: cmd_age_ms = the fresh command's receipt age (a late one after an outage, or on time).
            RCLCPP_INFO(get_logger(),"[STOP_RAMP] cancelled t=%.3f: fresh LPP command %.0f ERPM at cmd_erpm=%.0f measured_erpm=%.0f cmd_age_ms=%s %s",
                        stop_ramp_started_?steady-*stop_ramp_started_:0.0,target->erpm,
                        raw_controller_->commandedMotorErpm(),last_raw_erpm_,link_.acceptedAgeMs().c_str(),
                        stopRampFields().c_str());
            raw_controller_->cancelStopRamp(steady);
            stop_output_.cancelStopRamp();
            stop_ramp_started_.reset();
            stop_ramp_summary_.reset();
            link_.clearPause(); // the drive goes on
            resetPlanningSpeedFeedback();
        }
        // Legacy mode keeps its original limit. The measured-speed profile reduces
        // the speed request and recovers automatically instead of latching a stop.
        if(!planning_measured_speed_control_&&planning_feedback_limit_erpm_>0&&
           activeHealthy(steady,ros)&&abs(last_raw_erpm_)>planning_feedback_limit_erpm_){
            if(!planning_overspeed_since_)planning_overspeed_since_=steady;
            if(steady-*planning_overspeed_since_>=.2){
                stopAndRelease("autonomous measured ERPM limit exceeded; reset required");return;
            }
        }else planning_overspeed_since_.reset();
        double execution_erpm=target?target->erpm:0;
        if(planning_measured_speed_control_&&target&&activeHealthy(steady,ros)){
            const double dt=planning_feedback_tick_?steady-*planning_feedback_tick_:limits::kControlTickS;
            try {
                // Shape once per accepted autonomous control tick.
                execution_erpm=dt==0?planning_feedback_target_:planningExecutionTarget(target->erpm,dt);
                planning_feedback_tick_=steady;
                planning_feedback_target_=execution_erpm;
                planning_feedback_reducing_=execution_erpm+1e-6<planning_running_target_;
            } catch(const invalid_argument&) {
                stopAndRelease("invalid measured-speed feedback or clock; reset required");return;
            }
        }else if(planning_headless_&&target&&!planning_measured_speed_control_){
            if((target->erpm==0||!planning_start_gate_->ready(steady))&&raw_controller_->targetMotorErpm()>0)
                planning_start_gate_->reset(steady,true);
            if(target->erpm>0&&!planning_start_gate_->ready(steady))execution_erpm=0;
        }
        if(!planningReady(steady,ros)||!target){
            linkLost(steady,target?string("planning publisher missing or competing"):planning_guard_->targetReason(ros,steady));
            onPlanningLost("planning input expired/unavailable; waiting for fresh command","autonomy expired or invalid",steady,ros);
            return;
        }
        if(!planning_headless_&&steady-autonomous_heartbeat_>limits::kOperatorHeartbeatS){
            stopAndRelease("autonomy operator heartbeat expired");
        }else if(!raw_controller_->update(RawAxis::Manual,execution_erpm,target->servo,steady,ros)){
            // A non-critical raw stop (timer stall, current spike, clock rebase) waits and resumes.
            if(planning_headless_&&planning_resume_after_stop_&&raw_controller_->planningWaitActive())
                pausePlanning(raw_controller_->reason(),steady,ros);
            else stopAndRelease(activeState()==TrialState::Fault?activeReason():"autonomy raw update refused");
        }
    }

    void publishVehicleState(bool fresh,bool driver_ready) {
        if(!vehicle_state_pub_)return;
        nomad_interfaces::msg::VehicleState msg;msg.header.stamp=now();msg.header.frame_id="base_link";
        const auto gain=planning_calibration_.erpm_per_mps;
        // 2026-12-04: 핸드브레이크 유지 중에도 speed_valid는 끄지 않습니다(바퀴가 잡혀 있어 속도 0). speed_valid를 필수로 보는
        // planning_command(Python)와 함께 쓰면 "정지 명령만 옴 ↔ 유효 명령이 와야 핸드브레이크 해제"로 재출발이 막히기 때문입니다.
        // ERPM 측정 가능 여부는 status_json의 erpm_valid로 봅니다.
        msg.speed_valid=fresh&&planning_calibration_.verified&&planning_guard_->calibrated()&&(planning_feedback_sign_==1||planning_feedback_sign_==-1);
        msg.speed=msg.speed_valid?last_raw_erpm_*planning_feedback_sign_/gain:0;
        msg.steering_angle=0;msg.steering_valid=false; // 각도 센서 없음: 명령을 측정으로 보고하지 않습니다.
        msg.fault=activeState()==TrialState::Fault;
        // 준비 여부를 LPP 명령 수신에 종속시키면 양측이 서로 기다리는 교착이 생깁니다.
        msg.ready=commissioning_&&fresh&&driver_ready&&planning_guard_->calibrated()&&
            options_.hardware_timeout_verified&&raw_options_.setup_acknowledged&&
            (!stability_enabled_||stability_decision_.allowed)&&!msg.fault&&
            (!planning_headless_||!supervisor_.blocked());
        msg.detail=string(supervisor_.active()?"LPP":"MANUAL/IDLE")+"; steering measurement unavailable; "+activeReason();
        vehicle_state_pub_->publish(msg);
    }
#endif
    // IMU는 차체 x=전방/y=좌측/z=위 축으로 보정된 입력만 허용합니다. 센서 프레임을 임의로 재명명하지 않습니다.
    void loadStability() {
        stability_enabled_=parameter<bool>("stability.enabled",false);
        if (stability_enabled_ && commissioning_)
            throw invalid_argument("stability enforcement needs calibrated m/s and actual steering mapping; raw mode unsupported");
        StabilityConfig c;
        c.geometry_verified=parameter<bool>("stability.geometry_verified",false);
        c.frame_verified=parameter<bool>("stability.frame_verified",false);
        c.track_m=parameter<double>("stability.track_m",0.0);
        c.wheelbase_m=parameter<double>("stability.wheelbase_m",0.0);
        c.cg_height_m=parameter<double>("stability.cg_height_m",0.0);
        c.cg_from_rear_m=parameter<double>("stability.cg_from_rear_m",0.0);
        c.cg_lateral_m=parameter<double>("stability.cg_lateral_m",0.0);
        c.margin=parameter<double>("stability.margin",c.margin);
        c.max_tilt_rad=parameter<double>("stability.max_tilt_rad",c.max_tilt_rad);
        c.max_rate_radps=parameter<double>("stability.max_rate_radps",c.max_rate_radps);
        c.timeout_s=parameter<double>("stability.timeout_s",c.timeout_s);
        c.max_speed_mps=parameter<double>("stability.max_speed_mps",c.max_speed_mps);
        c.max_accel_mps2=parameter<double>("stability.max_accel_mps2",c.max_accel_mps2);
        stability_guard_=std::make_unique<StabilityGuard>(c);
        imu_frame_=parameter<string>("stability.imu_frame","base_link");
        const auto topic=parameter<string>("stability.imu_topic","/nomad/imu_body");
        imu_sub_=create_subscription<sensor_msgs::msg::Imu>(topic,rclcpp::SensorDataQoS().keep_last(1),
            [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
                const auto& q=m->orientation;
                const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
                // covariance=-1/전체 0은 자세 또는 정확도 미제공입니다. 잘못된 자세·프레임은 거부합니다.
                if (m->header.frame_id!=imu_frame_ || !isfinite(norm) || abs(norm-1)>0.01 ||
                    m->header.stamp.nanosec>=1000000000u ||
                    m->angular_velocity_covariance[0]<0 || m->linear_acceleration_covariance[0]<0) {
                    stability_guard_->invalidate(); return;
                }
                for (auto i : {0,4,8}) {
                    if (!isfinite(m->orientation_covariance[i]) || m->orientation_covariance[i]<=0 ||
                        m->orientation_covariance[i]>0.01) { stability_guard_->invalidate(); return; }
                }
                const double n=sqrt(norm),x=q.x/n,y=q.y/n,z=q.z/n,w=q.w/n;
                AttitudeSample s;
                s.stamp_s=rawStampSeconds(m->header.stamp);
                s.roll=atan2(2*(w*x+y*z),1-2*(x*x+y*y));
                s.pitch=asin(clamp(2*(w*y-z*x),-1.0,1.0));
                s.roll_rate=m->angular_velocity.x; s.pitch_rate=m->angular_velocity.y;
                s.force_x=m->linear_acceleration.x; s.force_y=m->linear_acceleration.y; s.force_z=m->linear_acceleration.z;
                stability_guard_->observe(s,steadySeconds(),now().seconds());
            });
    }

    bool stabilityReady() {
        if (!stability_enabled_) return true; // 기존 공중 raw 시험 경로. 지상 운행 허용을 뜻하지 않습니다.
        if (!controller_ || !options_.calibration_verified) {
            stability_decision_={}; stability_decision_.reason="stability needs verified speed/steering calibration"; return false;
        }
        const auto speed=controller_->measuredSpeed();
        if (!speed || count_publishers(imu_sub_->get_topic_name())!=1) {
            stability_decision_={}; stability_decision_.reason="stability needs speed and one IMU publisher"; return false;
        }
        // 조향을 중앙으로 요청해도 이전 명령각이 남아 있는 동안 선회 위험을 낮게 평가하지 않습니다.
        const double steering=max(abs(controller_->options().target_steering_rad),
                                       abs(controller_->commandedSteering()));
        stability_decision_=stability_guard_->evaluate(steadySeconds(),now().seconds(),*speed,steering);
        if (stability_decision_.allowed)
            controller_->setStabilityLimits(stability_decision_.speed_cap_mps,stability_decision_.accel_cap_mps2);
        return stability_decision_.allowed;
    }

    // 2026-11-19: a name set in the params files (or overrides) that this node never read: a typo, or a setting
    // this mode does not use. Nothing changes because of it, so it is a warning only. The Pi4 copies of the yaml
    // files are edited by hand on the board, where a typo used to leave the default in force without a sign.
    // In commission mode the raw controller reads commissioning.<name> instead of these calibrated-mode settings,
    // which are declared in every mode but only the calibrated TrialController uses (review 11-19: e.g.
    // current_limit_a or manual_timeout_s copied from controller.yaml into commissioning.yaml changed nothing).
    void warnUnusedParameters() {
        static const set<string> calibrated_only = {
            "target_speed_mps", "target_steering_rad", "trial_duration_s", "telemetry_timeout_s", "max_tick_gap_s",
            "stationary_hold_s", "stationary_erpm", "stationary_speed_mps", "current_limit_a", "acceleration_mps2",
            "steering_rate_radps", "steering_settle_s", "manual_timeout_s"};
        string unused;
        for (const auto& entry : get_node_parameters_interface()->get_parameter_overrides()) {
            if (has_parameter(entry.first) && !(commissioning_ && calibrated_only.count(entry.first))) continue;
            unused += (unused.empty() ? "" : ", ") + entry.first;
        }
        if (!unused.empty())
            RCLCPP_WARN(get_logger(), "[CONFIG] set but not used (typo, or not used in this mode; default kept): %s",
                        unused.c_str());
    }

    // 2026-12-03: the opposite case: a deployed setting missing from the params files (a key deleted on the board,
    // or a different yaml set). The code default is then used without a sign, and for these it differs from the
    // deployed value (e.g. stop brake/handbrake 0 A = coast). Warning only; the node starts as before.
    // Own tag, not [CONFIG]: the deployed config test reads the [CONFIG] names as unused settings.
    void warnMissingParameters() {
        if (!commissioning_) return;
        vector<string> keys = {"stop_brake_current_a", "stop_handbrake_current_a", "stop_handbrake_min_current_a"};
#ifdef NOMAD_ENABLE_PLANNING
        if (planning_headless_)
            keys.insert(keys.end(), {"planning.erpm_per_mps", "planning.minimum_running_erpm",
                                     "planning.feedback_limit_erpm", "planning.stop_ramp_s"});
#endif
        const auto& overrides = get_node_parameters_interface()->get_parameter_overrides();
        string missing;
        for (const auto& key : keys) {
            if (overrides.count(key) || !has_parameter(key)) continue;
            missing += (missing.empty() ? "" : ", ") + key + "=" + get_parameter(key).value_to_string();
        }
        if (!missing.empty())
            RCLCPP_WARN(get_logger(), "[CONFIG_DEFAULT] not set in the params files, code default used: %s",
                        missing.c_str());
    }

    template <typename T>
    T parameter(const string& name, const T& value) {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true; // ROS 파라미터 변경은 차단합니다. GUI 목표 변경은 검증된 서비스만 거칩니다.
        return declare_parameter<T>(name, value, descriptor);
    }

    // 종료된 세션 ID를 재사용하지 않습니다. 한 프로세스에서 4096회 이후에는 재시작이 필요합니다.
    void closeManualSession() {
        if (!manual_session_.empty()) closed_sessions_.insert(manual_session_);
        manual_session_.clear();
        last_accepted_raw_update_at_.reset();
    }

    // 두 입력 서비스는 같은 세션 방어를 쓰지만 서로 다른 모드의 시험을 시작할 수 없습니다.
    void onManual(const Manual::Request& request, Manual::Response& response) {
        if (commissioning_) {
            response.accepted = false;
            response.reason = "calibrated manual_control is unavailable in raw commission mode";
            return;
        }
        handleSession(request, response,
            [&] { return controller_->startManual(request.speed_mps, request.steering_rad,
                request.duration_s, steadySeconds(), now().seconds(), exclusiveDriverReady()); },
            [&] { return controller_->updateManual(request.speed_mps, request.steering_rad,
                                                   steadySeconds(), now().seconds()); });
    }

    void onCommissioning(const Commissioning::Request& request, Commissioning::Response& response) {
        const double received_at = steadySeconds();
        if (!commissioning_) {
            response.accepted = false;
            response.reason = "raw commissioning_control requires mode=commission";
            return;
        }
#ifdef NOMAD_ENABLE_PLANNING
        if(planning_headless_&&request.action==Commissioning::Request::STOP){
            stopAndRelease("operator STOP in headless mode");
            response.accepted=true;response.reason="headless stopped; reset required";return;
        }
        if(planning_headless_&&request.action!=Commissioning::Request::STOP){
            response.accepted=false;response.reason="headless mode: manual output disabled; use GUI profile for manual control";return;
        }
        if(request.axis==Commissioning::Request::AUTONOMOUS){onAutonomous(request,response);return;}
#endif
        if(supervisor_.active()&&request.action!=Commissioning::Request::STOP){
            response.accepted=false;response.reason="autonomy owns output; STOP before manual control";return;
        }
        // 2026-11-15: manual/keyboard driving is now long on the ground; no new session while the ESC is >= 80 C
        // (until below 70 C), like autonomy.
        if(request.action==Commissioning::Request::START&&thermal_.stopped()){
            response.accepted=false;response.reason=escOverTemp()+"; START allowed below "+escResumeTemp();return;
        }
        // STOP은 axis/목표 필드 없이도 종료된 세션을 기록해야 합니다.
        if (request.action != Commissioning::Request::STOP &&
            request.axis != Commissioning::Request::MOTOR && request.axis != Commissioning::Request::STEERING &&
            request.axis != Commissioning::Request::MANUAL) {
            response.accepted = false;
            response.reason = "commissioning axis must be MOTOR, STEERING or MANUAL";
            return;
        }
        const auto axis = static_cast<RawAxis>(request.axis);
        // handleSession refuses malformed stamps before either lambda runs; value_or keeps this non-throwing.
        const double command_stamp = stampSeconds(request.stamp).value_or(0.0);
        const double max_command_age = limits::commandMaxAge(axis == RawAxis::Manual, raw_options_.manual_timeout_s);
        handleSession(request, response,
            [&] {
                const bool driver_ready = exclusiveDriverReady();
                const double steady_now = steadySeconds(), ros_now = now().seconds();
                const bool accepted = raw_controller_->start(axis, request.motor_erpm, request.servo_position,
                    request.duration_s, steady_now, ros_now, driver_ready, ros_now - command_stamp);
                if (accepted) {
                    commissioning_axis_ = request.axis;
                    if (axis == RawAxis::Motor)
                        RCLCPP_INFO(get_logger(), "raw START accepted axis=MOTOR erpm=%.1f duration=%.2fs; no servo output",
                                    request.motor_erpm, request.duration_s);
                    else if (axis == RawAxis::Steering)
                        RCLCPP_INFO(get_logger(), "raw START accepted axis=STEERING servo=%.4f duration=%.2fs; motor released (0A or stop brake/hold), angle unmeasured",
                                    request.servo_position, request.duration_s);
                    else
                        RCLCPP_INFO(get_logger(), "raw START accepted axis=MANUAL servo=%.4f; continuous heartbeat control; motor starts at 0 ERPM",
                                    request.servo_position);
                }
                return accepted;
            },
            [&] {
                const double steady_now = steadySeconds(), ros_now = now().seconds();
                // 2026-11-15: only this GUI commissioning path may reverse (MANUAL, bounded by manual_reverse_max_erpm).
                return raw_controller_->update(axis, request.motor_erpm, request.servo_position,
                                               steady_now, ros_now, ros_now - command_stamp,
                                               axis == RawAxis::Manual);
            },
            max_command_age);
        // 수락된 갱신 간격만 진단하며 세션 식별자나 목표값은 기록하지 않습니다.
        if (response.accepted && request.axis == Commissioning::Request::MANUAL &&
            (request.action == Commissioning::Request::START || request.action == Commissioning::Request::UPDATE)) {
            if (request.action == Commissioning::Request::UPDATE && last_accepted_raw_update_at_) {
                const double gap_ms = (received_at - *last_accepted_raw_update_at_) * 1000.0;
                if (gap_ms > 150.0) {
                    const double stamp = stampSeconds(request.stamp).value_or(0.0);
                    RCLCPP_INFO(get_logger(), "raw timing action=UPDATE accepted_gap_ms=%.1f command_age_ms=%.1f",
                                gap_ms, (now().seconds() - stamp) * 1000.0);
                }
            }
            last_accepted_raw_update_at_ = received_at;
        }
        logRawTransition();
    }

    template <typename Request, typename Response, typename Start, typename Update>
    void handleSession(const Request& request, Response& response, Start start, Update update,
                       double max_command_age_s = limits::kWiredCommandMaxAgeS) {
        response.accepted = false;
        response.reason = "invalid, expired or closed manual session";
        const bool valid_id = request.session.size() == 32 &&
            all_of(request.session.begin(), request.session.end(), [](unsigned char c) { return isxdigit(c); });
        if (!valid_id) return;
        if (!activeManual()) closeManualSession();
        // STOP이 START보다 먼저 도착해도 나중의 START가 구동을 되살리지 못하게 기록합니다.
        if (request.action == Request::STOP) {
            if (closed_sessions_.size() < 4096) closed_sessions_.insert(request.session);
            else sessions_exhausted_ = true;
            if (manual_session_ == request.session) {
                stopAndRelease("GUI session stopped");
            }
            response.accepted = true;
            response.reason = "session closed; motor released (0A coast or stop brake/hold), observe physical stop";
            return;
        }
        if (!stabilityReady()) {
            response.reason=stability_decision_.reason;
            if (activeState()==TrialState::Running) stopAndRelease(response.reason);
            return;
        }
        const auto wire_stamp = stampSeconds(request.stamp);
        const double stamp = wire_stamp.value_or(0.0);
        const double age = now().seconds() - stamp;
        if (!wire_stamp || stamp <= 0.0 || age < -limits::kFutureStampToleranceS || age > max_command_age_s || sessions_exhausted_ ||
            closed_sessions_.size() >= 4096 || closed_sessions_.count(request.session)) return;
        if (request.action == Request::START) {
            if (!manual_session_.empty()) return;
            response.accepted = start();
            if (response.accepted) { manual_session_ = request.session; manual_sequence_ = request.sequence; }
            else closed_sessions_.insert(request.session);
        } else if (request.action == Request::UPDATE && manual_session_ == request.session &&
                   request.sequence > manual_sequence_) {
            manual_sequence_ = request.sequence;
            response.accepted = update();
        } else return;
        response.reason = activeReason();
        if (!activeManual()) { closeManualSession(); releaseMotor(); }
    }

    // raw ERPM/서보 명령용 독립 설정입니다. 물리 단위의 가상 보정계수는 읽지 않습니다.
    RawOptions loadRawOptions() {
        RawOptions raw;
        raw.enabled = true;
        raw.setup_acknowledged = parameter<bool>("commissioning_setup_acknowledged", false);
        raw.hardware_timeout_verified = options_.hardware_timeout_verified;
        raw.motor_max_erpm = parameter<double>("commissioning.motor_max_erpm", raw.motor_max_erpm);
        raw.manual_reverse_max_erpm = parameter<double>("commissioning.manual_reverse_max_erpm", raw.manual_reverse_max_erpm);
        raw.overspeed_erpm = parameter<double>("commissioning.overspeed_erpm", raw.overspeed_erpm);
        raw.servo_center = parameter<double>("commissioning.servo_center", raw.servo_center);
        raw.servo_min = parameter<double>("commissioning.servo_min", raw.servo_min);
        raw.servo_max = parameter<double>("commissioning.servo_max", raw.servo_max);
        raw.max_duration_s = parameter<double>("commissioning.max_duration_s", raw.max_duration_s);
        raw.telemetry_timeout_s = parameter<double>("commissioning.telemetry_timeout_s", raw.telemetry_timeout_s);
        raw.manual_timeout_s = parameter<double>("commissioning.manual_timeout_s", raw.manual_timeout_s);
        raw.max_tick_gap_s = parameter<double>("commissioning.max_tick_gap_s", raw.max_tick_gap_s);
        raw.stationary_hold_s = parameter<double>("commissioning.stationary_hold_s", raw.stationary_hold_s);
        raw.stationary_erpm = parameter<double>("commissioning.stationary_erpm", raw.stationary_erpm);
        raw.current_limit_a = parameter<double>("commissioning.current_limit_a", raw.current_limit_a);
        raw.motor_current_limit_a = parameter<double>("commissioning.motor_current_limit_a", raw.motor_current_limit_a);
        raw.overcurrent_hard_a = parameter<double>("commissioning.overcurrent_hard_a", raw.overcurrent_hard_a);
        raw.overcurrent_sustain_s = parameter<double>("commissioning.overcurrent_sustain_s", raw.overcurrent_sustain_s);
        raw.overcurrent_spike_limit = parameter<int>("commissioning.overcurrent_spike_limit", raw.overcurrent_spike_limit);
        raw.overcurrent_spike_window_s = parameter<double>("commissioning.overcurrent_spike_window_s", raw.overcurrent_spike_window_s);
        raw.motor_ramp_erpm_s = parameter<double>("commissioning.motor_ramp_erpm_s", raw.motor_ramp_erpm_s);
        raw.motor_deceleration_erpm_s = parameter<double>("commissioning.motor_deceleration_erpm_s", raw.motor_deceleration_erpm_s);
        raw.stall_watchdog_enabled = parameter<bool>("commissioning.stall_watchdog_enabled", raw.stall_watchdog_enabled);
        raw.stall_timeout_s = parameter<double>("commissioning.stall_timeout_s", raw.stall_timeout_s);
        raw.stall_command_erpm = parameter<double>("commissioning.stall_command_erpm", raw.stall_command_erpm);
        raw.stall_feedback_erpm = parameter<double>("commissioning.stall_feedback_erpm", raw.stall_feedback_erpm);
        raw.servo_rate_s = parameter<double>("commissioning.servo_rate_s", raw.servo_rate_s);
        raw.manual_servo_rate_s = parameter<double>("commissioning.manual_servo_rate_s", raw.manual_servo_rate_s);
        speed_pid_min_erpm_ = parameter<double>("speed_pid_min_erpm", 50.0);
        speed_pid_min_erpm_verified_ = parameter<bool>("speed_pid_min_erpm_verified", false);
        if (!isfinite(speed_pid_min_erpm_) || speed_pid_min_erpm_ < 0.0 || speed_pid_min_erpm_ > raw.motor_max_erpm)
            throw invalid_argument("invalid expected VESC speed PID minimum ERPM");
        // 입력 눈금과 사용자 관찰은 표시용 메타데이터이며 실제 각도 보정·속도 하한이 아닙니다.
        steering_input_limit_rad_ = parameter<double>("steering_input_limit_rad", 0.5);
        observed_smooth_start_erpm_ = parameter<double>("observed_smooth_start_erpm", 0.0);
        if (!isfinite(steering_input_limit_rad_) || steering_input_limit_rad_ <= 0.0 ||
            steering_input_limit_rad_ > 0.55)
            throw invalid_argument("invalid candidate steering input limit; expected 0 < radians <= 0.55");
        if (!isfinite(observed_smooth_start_erpm_) || observed_smooth_start_erpm_ < 0.0)
            throw invalid_argument("invalid observed smooth startup ERPM; zero means unset");
        return raw;
    }

    TrialState activeState() const { return commissioning_ ? raw_controller_->state() : controller_->state(); }
    const string& activeReason() const { return commissioning_ ? raw_controller_->reason() : controller_->reason(); }
    bool activeManual() const { return commissioning_ ? raw_controller_->manualActive() : controller_->manualActive(); }
    bool activeOwnsOutput() const { return commissioning_ ? raw_controller_->ownsOutput() : controller_->ownsOutput(); }
    // Latched fault reported by the VESC itself (fault code): release with 0A, never brake/hold.
    bool activeVescFault() const {
        return activeState() == TrialState::Fault &&
            (commissioning_ ? raw_controller_->vescFault() : controller_->vescFault());
    }
    bool activeHealthy(double steady, double ros) const {
        return commissioning_ ? raw_controller_->healthy(steady, ros) : controller_->healthy(steady, ros);
    }
    bool activeStationary(double steady, double ros) const {
        return commissioning_ ? raw_controller_->stationary(steady, ros) : controller_->stationary(steady, ros);
    }
    bool activeReset(double steady, double ros) {
        if (!commissioning_) return controller_->reset(steady, ros);
        const bool accepted = raw_controller_->reset(steady, ros);
#ifdef NOMAD_ENABLE_PLANNING
        if(accepted&&planning_headless_){
            supervisor_.onReset();planning_guard_->clear();link_.clearPause();link_.endOutage();
            planning_start_gate_->reset(steady,true);planning_overspeed_since_.reset();resetPlanningSpeedFeedback();
        }
#endif
        logRawTransition();
        return accepted;
    }
    void activeStop(const string& reason) {
#ifdef NOMAD_ENABLE_PLANNING
        supervisor_.onStop(planning_headless_);
        link_.clearPause(); // an operator/global STOP is not a link loss (review 11-17)
        if(planning_start_gate_)planning_start_gate_->reset(steadySeconds(),true);
        resetPlanningSpeedFeedback();
        planning_overspeed_since_.reset();
        if(planning_guard_)planning_guard_->clear();
#else
        supervisor_.onStop(false);
#endif
        if (commissioning_) { raw_controller_->stop(reason); logRawTransition(); }
        else controller_->stop(reason);
    }
    // The one full stop path: end autonomy/trial, close the GUI session, release the motor (releaseMotor).
    // Takes the reason by value because callers may pass activeReason(), which activeStop overwrites.
    void stopAndRelease(string reason) {
        activeStop(reason);
        closeManualSession();
        releaseMotor();
    }

    // 실제 관찰과 대조할 수 있도록 raw 시험 종료/이상 상태는 전환 시 한 번만 기록합니다.
    void logRawTransition() {
        if (!commissioning_ || !raw_controller_) return;
        const auto state = raw_controller_->state();
        if (state == last_logged_raw_state_) return;
        last_logged_raw_state_ = state;
        if (state == TrialState::Stopped || state == TrialState::Fault)
            RCLCPP_INFO(get_logger(), "raw transition=%s axis=%u raw_erpm=%.1f reason=%s",
                        trialStateName(state), static_cast<unsigned>(commissioning_axis_),
                        last_raw_erpm_, raw_controller_->reason().c_str());
    }

    Calibration loadCalibration() {
        Calibration c = config::kCalibration;
        c.speed_gain = parameter<double>("calibration.speed_gain", c.speed_gain);
        c.speed_offset = parameter<double>("calibration.speed_offset", c.speed_offset);
        c.steering_gain = parameter<double>("calibration.steering_gain", c.steering_gain);
        c.steering_offset = parameter<double>("calibration.steering_offset", c.steering_offset);
        c.command_erpm_sign = parameter<int>("calibration.command_erpm_sign", c.command_erpm_sign);
        c.feedback_erpm_sign = parameter<int>("calibration.feedback_erpm_sign", c.feedback_erpm_sign);
        c.speed_min_mps = parameter<double>("calibration.speed_min_mps", c.speed_min_mps);
        c.speed_max_mps = parameter<double>("calibration.speed_max_mps", c.speed_max_mps);
        c.steering_min_rad = parameter<double>("calibration.steering_min_rad", c.steering_min_rad);
        c.steering_max_rad = parameter<double>("calibration.steering_max_rad", c.steering_max_rad);
        c.servo_min = parameter<double>("calibration.servo_min", c.servo_min);
        c.servo_max = parameter<double>("calibration.servo_max", c.servo_max);
        c.motor_erpm_min = parameter<double>("calibration.motor_erpm_min", c.motor_erpm_min);
        c.motor_erpm_max = parameter<double>("calibration.motor_erpm_max", c.motor_erpm_max);
        return c;
    }

    // 시작 요청은 항상 graph를 새로 검사합니다. 50Hz 제어 중에는 최대 100ms까지만 결과를 재사용합니다.
    bool exclusiveDriverReady(bool force_refresh = true) {
        if (!speed_pub_ || !current_pub_ || !servo_pub_) return false;
        const double steady_now = steadySeconds();
        if (!force_refresh && last_graph_check_at_ && steady_now - *last_graph_check_at_ >= 0.0 &&
            steady_now - *last_graph_check_at_ < 0.1) return cached_driver_ready_;
        last_graph_check_at_ = steady_now;
        graph_telemetry_publishers_=count_publishers(telemetry_sub_->get_topic_name());
        graph_speed_subscribers_=speed_pub_->get_subscription_count();
        graph_current_subscribers_=current_pub_->get_subscription_count();
        graph_servo_subscribers_=servo_pub_->get_subscription_count();
        graph_speed_publishers_=count_publishers(speed_pub_->get_topic_name());
        graph_current_publishers_=count_publishers(current_pub_->get_topic_name());
        graph_servo_publishers_=count_publishers(servo_pub_->get_topic_name());
        graph_other_publishers_=0;
        for(const auto& topic:other_command_topics_)graph_other_publishers_+=count_publishers(topic);
        graph_competing_publishers_=graph_telemetry_publishers_>1||graph_speed_publishers_>1||
            graph_current_publishers_>1||graph_servo_publishers_>1||graph_other_publishers_>0;
        bool brake_ready=true;
        if(brake_pub_){
            graph_brake_publishers_=count_publishers(brake_pub_->get_topic_name());
            graph_brake_subscribers_=brake_pub_->get_subscription_count();
            if(graph_brake_publishers_>1)graph_competing_publishers_=true;
            brake_ready=graph_brake_publishers_==1&&graph_brake_subscribers_>0;
        }
        if(handbrake_pub_){
            graph_handbrake_publishers_=count_publishers(handbrake_pub_->get_topic_name());
            graph_handbrake_subscribers_=handbrake_pub_->get_subscription_count();
            if(graph_handbrake_publishers_>1)graph_competing_publishers_=true;
            brake_ready=brake_ready&&graph_handbrake_publishers_==1&&graph_handbrake_subscribers_>0;
        }
        cached_driver_ready_=brake_ready&&!graph_competing_publishers_&&graph_telemetry_publishers_==1&&
            graph_speed_subscribers_>0&&graph_current_subscribers_>0&&graph_servo_subscribers_>0&&
            graph_speed_publishers_==1&&graph_current_publishers_==1&&graph_servo_publishers_==1;
        return cached_driver_ready_;
    }

    void onTelemetry(const VescState& message) {
        const auto& s = message.state;
        const double stamp = rawStampSeconds(message.header.stamp); // lenient as before (wire_stamp.hpp)
        const TelemetrySample sample{stamp, s.speed, s.current_motor, s.current_input, s.voltage_input, s.fault_code};
        const bool was_running = activeState() == TrialState::Running;
        if (commissioning_) raw_controller_->observe(sample, steadySeconds(), now().seconds());
        else controller_->observe(sample, steadySeconds(), now().seconds());
        last_raw_erpm_ = s.speed;
        last_telemetry_rx_ = steadySeconds();
#ifdef NOMAD_ENABLE_PLANNING
        if (slip_enabled_) slip_monitor_.onTelemetry(*last_telemetry_rx_, s.speed, s.avg_iq);
#endif
        last_voltage_ = s.voltage_input;
        last_current_ = s.current_motor;
        last_iq_ = s.avg_iq;
        last_fault_ = s.fault_code;
        // Display only (status_json, vesc_trace): no control decision uses these.
        vesc_display_ = {true, s.current_input, s.duty_cycle, s.avg_id, s.avg_iq, s.avg_vd, s.avg_vq,
                         {s.ntc_temp_mos1, s.ntc_temp_mos2, s.ntc_temp_mos3},
                         s.charge_drawn, s.charge_regen, s.energy_drawn, s.energy_regen,
                         s.displacement, s.distance_traveled, s.controller_id};
        // Drive current and speed for the load-sized hold (StopOutput ignores them outside a drive).
        motor_output_.observeTelemetry(*last_telemetry_rx_, s.avg_iq, s.speed);
        const auto& heat = thermal_.config();
        if (thermal_.update({s.ntc_temp_mos1, s.ntc_temp_mos2, s.ntc_temp_mos3})) {
            if (thermal_.stopped())
                RCLCPP_WARN(get_logger(), "[ESC_TEMP] STOP %.1f C >= %g C; autonomy pauses and manual sessions end until below %g C",
                            thermal_.temp_c(), heat.stop_c, heat.resume_c);
            else RCLCPP_WARN(get_logger(), "[ESC_TEMP] resume allowed: %.1f C below %g C", thermal_.temp_c(), heat.resume_c);
        }
        if (thermal_.warning() && steadySeconds() - last_thermal_warn_ >= 10.) {
            last_thermal_warn_ = steadySeconds();
            RCLCPP_WARN(get_logger(), "[ESC_TEMP] %s %.1f C (warn %g, stop %g, resume below %g)", thermal_.state().c_str(), thermal_.temp_c(),
                        heat.warn_c, heat.stop_c, heat.resume_c);
        }
        logRawTransition();
        // Fault, or a non-critical stop such as a current spike: release now, not on the next tick.
        if (activeState() == TrialState::Fault || (was_running && activeState() != TrialState::Running))
            releaseMotor();
    }

    void publishScalar(const rclcpp::Publisher<Scalar>::SharedPtr& publisher, double value) {
        Scalar message;
        message.data = value;
        publisher->publish(message);
    }

    // Startup log text for the handbrake hold current (fixed, or load-sized range).
    string holdDescription() const {
        const auto& c = stop_output_.config();
        char text[192];
        if (stop_output_.loadHoldEnabled())
            snprintf(text, sizeof(text), "%.1f..%.1f A sized from the drive load before a settled stop (gain %.2f, rolling %.1f A, margin %.1f A; else same-place previous or %.1f A)",
                     c.hold_min_current_a, c.hold_current_a, c.hold_load_gain, c.hold_rolling_current_a, c.hold_margin_a,
                     c.hold_current_a);
        else
            snprintf(text, sizeof(text), "%.1f A", c.hold_current_a);
        return text;
    }

    // 자신이 시작한 시험에 대해서만 출력합니다. 정지 시 서보를 갑자기 중앙으로 돌리지 않습니다.
    // 2026-11-13: release = StopOutput::decide (stop_output.hpp): 0A on a latched VESC fault code; otherwise
    // the VESC handbrake once fresh telemetry is at or below stop_handbrake_below_erpm and the driver
    // subscribes to the handbrake topic (then latched until the next nonzero drive command, ERPM reported
    // invalid; given up when a sample received within the telemetry timeout, accepted or rejected, reads above
    // StopOutput::holdReleaseErpm() = max(2x, +200) ERPM at least 0.1 s after the hold began, or the handbrake
    // subscriber disappears), else the brake current, else 0A. Repeated every tick while stopped and owned.
    // The hold current is fixed or load-sized (stop_output.hpp); each new hold logs [STOP_OUTPUT] once.
    // 2026-11-20 (refactor 5b): which topic and value is MotorOutputStage's (motor_output.hpp); here only the inputs,
    // the publishing and the log lines. The motor output path (each control tick calls publishOutput once; stops,
    // faults (also on every telemetry sample), pauses/waits and shutdown call releaseMotor in addition, so one tick can
    // release more than once: StopOutput::decide is safe to repeat, and a per-call counter added there would not be):
    //   1. controlTick: the active controller (raw_trial / trial_controller) gives an OutputKind, ERPM and servo
    //      -> publishOutput; stops, faults, pauses and shutdown call releaseMotor directly.
    //   2. publishOutput / releaseMotor (here): pass the owner check (can_release) and stopOutputInput (telemetry,
    //      fault, handbrake subscriber) to MotorOutputStage.
    //   3. MotorOutputStage::output / release (motor_output.hpp, ROS-free): decides the topic and value, for a stop
    //      with StopOutput::decide (stop_output.hpp), and returns one MotorCommand.
    //   4. publishMotorCommand (here): the servo, the [RESTART_TRACE] start, the [STOP_OUTPUT] lines, then the motor
    //      topic, exactly as the command says.
    //   The telemetry callback feeds MotorOutputStage::observeTelemetry (drive current for the load-sized hold).
    // To change what is sent: motor_output.hpp / stop_output.hpp (unit tests: test_motor_output.cpp,
    // test_stop_output.cpp). To change what is published or logged: steps 2 and 4 here (ROS tests).
    void releaseMotor() {
        publishMotorCommand(motor_output_.release(current_pub_ && activeOwnsOutput(), [this] { return stopOutputInput(); }));
    }
    // The StopOutput inputs for a release, from this node's telemetry, fault and graph state.
    StopOutputInput stopOutputInput() {
        const double steady = steadySeconds(), ros = now().seconds();
        StopOutputInput input;
        input.steady_now = steady;
        input.telemetry_healthy = activeHealthy(steady, ros);
        // Any sample (also one the checks rejected, e.g. overspeed) received within the active telemetry timeout.
        const double telemetry_timeout = commissioning_ ? raw_options_.telemetry_timeout_s : options_.telemetry_timeout_s;
        input.erpm_recent = last_telemetry_rx_ && steady - *last_telemetry_rx_ <= telemetry_timeout;
        input.erpm = last_raw_erpm_;
        input.vesc_fault = activeVescFault();
        input.hold_available = graph_handbrake_subscribers_ > 0;
        return input;
    }
    // Publishes one MotorOutputStage command: the servo first, the start of a drive ([RESTART_TRACE]), the stop
    // output log lines, then the motor topic.
    void publishMotorCommand(const MotorCommand& command, double steady = 0.0) {
        if (command.servo) publishScalar(servo_pub_, *command.servo);
        if (command.drive_started) startRestartTrace(command.value, steady, *command.drive_started);
        if (command.fault_release_started)
            RCLCPP_WARN(get_logger(), "[STOP_OUTPUT] VESC fault code %d latched: releasing with 0A (no brake/hold) until RESET",
                        static_cast<int>(last_fault_));
        if (command.hold_started) {
            // load_a = drive load above rolling that sized the hold (stop_output.hpp); none = not used.
            const auto load = stop_output_.holdLoadA();
            char load_text[32] = "none";
            if (load) snprintf(load_text, sizeof(load_text), "%.1f", *load);
            RCLCPP_INFO(get_logger(), "[STOP_OUTPUT] handbrake hold %.1f A basis=%s load_a=%s moved_erev=%.1f",
                        command.hold_a, holdBasisName(stop_output_.holdBasis()), load_text, command.moved_erev);
        }
        switch (command.topic) {
            case MotorTopic::Speed: publishScalar(speed_pub_, command.value); break;
            case MotorTopic::Current: publishScalar(current_pub_, command.value); break;
            case MotorTopic::Brake: publishScalar(brake_pub_, command.value); break;
            case MotorTopic::Handbrake: publishScalar(handbrake_pub_, command.value); break;
            case MotorTopic::None: break;
        }
    }

    // raw 모터 시험의 optional 서보가 비어 있으면 서보 토픽에는 아무것도 보내지 않습니다.
    void publishOutput(OutputKind kind, double erpm, optional<double> servo) {
        const double steady = steadySeconds();
        publishMotorCommand(motor_output_.output(kind, erpm, servo, steady, current_pub_ && activeOwnsOutput(),
                                                 [this] { return stopOutputInput(); }),
                            steady);
    }

    // Restart trace: for restart_trace_s after a not-driving -> driving change, a start line, then one summary
    // line at the end (trace_summary.hpp RestartSummary); with trace_every_tick also one line per control tick.
    // t is seconds since the first speed command; iq_a is the VESC avg_iq (current_a is the sign-weighted
    // avg_motor_current that under-reads at standstill).
    // 2026-11-20: from = the stop output just before the drive (MotorOutputStage, taken before StopOutput::onDrive).
    void startRestartTrace(double erpm, double steady, const RestartFrom& from) {
        if (restart_trace_s_ <= 0.0) return;
        endRestartTrace(steady, "restarted");  // a pause and resume between two ticks never reached tickRestartTrace
        restart_trace_start_ = steady;
        restart_trace_until_ = steady + restart_trace_s_;
        restart_summary_ = RestartSummary{};
        restart_seen_rx_ = last_telemetry_rx_;
        restart_new_samples_ = 0;
        RCLCPP_INFO(get_logger(), "[RESTART_TRACE] start from=%s hold_s=%.2f stop_a=%.1f cmd_erpm=%.0f measured_erpm=%.0f "
                    "current_a=%.2f iq_a=%.2f",
                    from.kind ? stopOutputKindName(*from.kind) : "none", from.hold_s, from.stop_a, erpm, last_raw_erpm_,
                    last_current_, last_iq_);
    }
    // 2026-11-15 GUI reverse: one line when an operator reversal waits for the wheel and one when it ends (still,
    // brake losing, timeout, released, cancelled, stopped), so the wait time can be read from the car log.
    void tickReversalTrace(double steady) {
        const bool waiting=raw_controller_->reversalWaitActive();
        if(waiting&&!reversal_wait_started_){
            reversal_wait_started_=steady;
            RCLCPP_INFO(get_logger(),"[REVERSAL] wait begin target_erpm=%.0f measured_erpm=%.0f",
                        raw_controller_->targetMotorErpm(),last_raw_erpm_);
        } else if(!waiting&&reversal_wait_started_){
            RCLCPP_INFO(get_logger(),"[REVERSAL] wait end t=%.3f reason=%s measured_erpm=%.0f cmd_erpm=%.0f",
                        steady-*reversal_wait_started_,raw_controller_->reversalWaitEnd().c_str(),last_raw_erpm_,
                        raw_controller_->commandedMotorErpm());
            reversal_wait_started_.reset();
        }
    }
    // The end line with the summary: window (restart_trace_s over), stopped, stop_ramp (a planning stop ramp
    // began; its own lines follow), restarted (a new trace replaced it) or shutdown. No-op without a running trace.
    void endRestartTrace(double steady, const char* reason) {
        if (!restart_trace_until_) return;
        RCLCPP_INFO(get_logger(), "[RESTART_TRACE] end t=%.3f reason=%s %s", max(0.0, steady - restart_trace_start_),
                    reason, restart_summary_.fields().c_str());
        restart_trace_until_.reset();
    }
    void tickRestartTrace(double steady, double commanded_erpm) {
        if (!restart_trace_until_) return;
        if (steady > *restart_trace_until_ || !motor_output_.driving()) {
            endRestartTrace(steady, motor_output_.driving() ? "window" : "stopped");
            return;
        }
        const double t = max(0.0, steady - restart_trace_start_);
        const double age_ms = last_telemetry_rx_ ? 1000.0 * (steady - *last_telemetry_rx_) : -1.0;
        if (last_telemetry_rx_ && last_telemetry_rx_ != restart_seen_rx_) {
            ++restart_new_samples_;
            restart_seen_rx_ = last_telemetry_rx_;
        }
        // Current/iq peaks from the second sample received after the speed command (trace_summary.hpp).
        restart_summary_.onTick(t, commanded_erpm, last_raw_erpm_, last_current_, last_iq_, age_ms,
                                restart_new_samples_ >= 2);
        if (!trace_every_tick_) return;
        RCLCPP_INFO(get_logger(), "[RESTART_TRACE] t=%.3f cmd_erpm=%.0f measured_erpm=%.0f current_a=%.2f iq_a=%.2f "
                    "telemetry_age_ms=%.0f state=%s",
                    t, commanded_erpm, last_raw_erpm_, last_current_, last_iq_, age_ms, trialStateName(activeState()));
    }

    void controlTick() {
        const double steady_now = steadySeconds();
        const double ros_now = now().seconds();
        link_.onControlTick(steady_now);
        bool driver_ready = exclusiveDriverReady(false);
#ifdef NOMAD_ENABLE_PLANNING
        if(planning_guard_&&last_tick_ros_&&ros_now<*last_tick_ros_-1e-3){
            planning_guard_->rebaseClock();
            RCLCPP_WARN(get_logger(),"ROS clock moved backwards by %.3f s; planning stamp fence rebased",*last_tick_ros_-ros_now);
        }
        last_tick_ros_=ros_now;
        tickPlanning(steady_now,ros_now);
        // A planning start() forces a fresh graph check; reuse it so the raw tick does not see
        // the older cached value and stop the run it just started.
        driver_ready = exclusiveDriverReady(false);
#endif
        if (!stabilityReady() && activeState()==TrialState::Running) {
            stopAndRelease(stability_decision_.reason);
        }
        // 2026-11-15: ESC over-temperature also ends a manual/GUI session (autonomy pauses in tickPlanning).
        if (thermal_.stopped() && activeState()==TrialState::Running && !supervisor_.active()) {
            stopAndRelease(escOverTemp()+" in manual control; START again below "+escResumeTemp());
        }
        if (commissioning_) {
            double minimum_drive_erpm=0;
#ifdef NOMAD_ENABLE_PLANNING
            if(supervisor_.active()&&planning_measured_speed_control_&&!planning_feedback_reducing_)
                minimum_drive_erpm=planning_min_running_erpm_;
#endif
            const auto output = raw_controller_->tick(steady_now, ros_now, driver_ready,minimum_drive_erpm);
            publishOutput(output.kind, output.motor_erpm, output.servo_position);
            tickRestartTrace(steady_now, output.motor_erpm);
            tickReversalTrace(steady_now);
#ifdef NOMAD_ENABLE_PLANNING
            if(slip_enabled_)tickSlip(steady_now);
#endif
        } else {
            const auto output = controller_->tick(steady_now, ros_now, driver_ready);
            publishOutput(output.kind, output.motor_erpm, output.servo_position);
            tickRestartTrace(steady_now, output.motor_erpm);
        }

        logRawTransition();
        if(activeState()!=TrialState::Running){
#ifdef NOMAD_ENABLE_PLANNING
            if(supervisor_.active()&&planning_headless_&&planning_resume_after_stop_&&
               raw_controller_->planningWaitActive())
                pausePlanning(raw_controller_->reason(),steady_now,ros_now);
            else supervisor_.onRawNotRunning(planning_headless_);
#else
            supervisor_.onRawNotRunning(false);
#endif
        }
#ifdef NOMAD_ENABLE_PLANNING
        // 2026-11-19: after the raw transition and the wait line, so only the 1 s status lines (control_trace,
        // vesc_trace, link_trace, below) can follow the [STOP_RAMP] end line in this tick: the GUI keeps the last
        // 1 KiB of each read, so later bytes push a line out.
        if(commissioning_)tickStopRampTrace(steady_now);
#endif
        if (!activeManual()) closeManualSession();
#ifdef NOMAD_ENABLE_PLANNING
        // 2026-11-17: every control tick (~50 Hz; was 10 Hz, with the status). The Jetson planner holds its output when
        // this state is older than 0.3 s (vehicle_timeout). At 10 Hz, three Wi-Fi packets lost in a row did that; at
        // 50 Hz it takes about fifteen. The publisher stays reliable so a reliable planner subscription still matches.
        publishVehicleState(activeHealthy(steady_now, ros_now), driver_ready);
#endif
        if (steady_now - last_status_at_ < 0.1) return;
        last_status_at_ = steady_now;
        publishStatus(steady_now, ros_now, driver_ready);
    }

    // Status text, status_json and the 1 Hz control_trace (every 0.1 s, from controlTick; 11-15: moved out of
    // controlTick unchanged).
    // 2026-11-19 (refactor): publishStatus in parts. Same text line, same status_json keys and values (the JSON object
    // keeps its keys sorted, so which part adds a key does not change the output), same log lines in the same order.
    // One change: control_trace/vesc_trace keep their 1 s spacing on the steady clock (logStatusTraces).
    void publishStatus(double steady_now, double ros_now, [[maybe_unused]] bool driver_ready) {
        const bool fresh = activeHealthy(steady_now, ros_now);
        const bool stationary = activeStationary(steady_now, ros_now);
        // 2026-11-17 link/loop window (link_stats.hpp), closed once a second; logged as link_trace below.
        [[maybe_unused]] const auto link_window = link_.roll(steady_now);
        const auto speed = commissioning_ ? optional<double>{} : controller_->measuredSpeed();
        optional<ActuatorCommand> preview;
        if (!commissioning_) {
            const auto& active = controller_->options();
            preview = convertTarget(active.target_speed_mps, active.target_steering_rad, calibration_).value;
        }
        publishTextStatus(fresh, stationary, speed, preview);
        nlohmann::json data = baseStatusJson(steady_now, fresh, stationary, driver_ready, speed, preview);
        addVescStatus(data, steady_now);
        const double hold_s = addStopOutputStatus(data, steady_now);
        addLinkStatus(data);
#ifdef NOMAD_ENABLE_PLANNING
        addPlanningStatus(data, steady_now, ros_now, fresh);
        if(commissioning_){
            const auto requested=planning_guard_->target(ros_now,steady_now);
            data["planning_requested_erpm"]=requested?nlohmann::json(requested->erpm):nlohmann::json(nullptr);
            logStatusTraces(steady_now, requested, hold_s, link_window);
        }
        data["planning_speed_mps"]=isfinite(planning_speed_)?nlohmann::json(planning_speed_):nlohmann::json(nullptr);
        data["planning_steering_rad"]=isfinite(planning_angle_)?nlohmann::json(planning_angle_):nlohmann::json(nullptr);
#else
        (void)hold_s;
        data["planning_supported"]=false;data["planning_ready"]=false;
        data["estimated_speed_mps"]=nullptr;data["estimated_speed_verified"]=false;
#endif
        std_msgs::msg::String status;
        status.data = data.dump();
        status_json_pub_->publish(status);
    }
    // The plain-text ~/status line (key=value, older tools).
    void publishTextStatus(bool fresh, bool stationary, const optional<double>& speed,
                           const optional<ActuatorCommand>& preview) {
        ostringstream text;
        text << "state=" << trialStateName(activeState()) << " telemetry_fresh=" << fresh
             << " control_units=" << (commissioning_ ? "raw" : "calibrated")
             << " calibration_verified=" << (!commissioning_ && options_.calibration_verified)
             << " stationary=" << stationary << " raw_erpm=" << last_raw_erpm_ << " speed_mps=";
        if (speed) text << *speed; else text << "unavailable";
        text << " voltage_v=" << last_voltage_ << " current_motor_a=" << last_current_
             << " fault_code=" << last_fault_ << " steering_measured=false";
        if (preview) text << " preview_erpm=" << preview->motor_erpm << " preview_servo=" << preview->servo_position;
        text << " reason=" << activeReason();
        std_msgs::msg::String status;
        status.data = text.str();
        status_pub_->publish(status);
    }
    // State, mode, stability, browser/keyboard timing and the raw or calibrated limits.
    nlohmann::json baseStatusJson(double steady_now, bool fresh, bool stationary, bool driver_ready,
                                  const optional<double>& speed, const optional<ActuatorCommand>& preview) {
        nlohmann::json data = {
            {"state", trialStateName(activeState())}, {"telemetry_fresh", fresh},
            {"control_units", commissioning_ ? "raw" : "calibrated"}, {"commissioning", commissioning_},
            {"calibration_verified", !commissioning_ && options_.calibration_verified},
            {"hardware_timeout_verified", options_.hardware_timeout_verified},
            {"driver_ready", driver_ready}, {"stationary", stationary},
            {"raw_erpm", last_raw_erpm_}, {"voltage_v", last_voltage_}, {"current_a", last_current_},
            {"fault_code", last_fault_}, {"steering_measured", false},
            {"manual_active", activeManual()},
            {"remaining_s", commissioning_ ? raw_controller_->remaining(steady_now) : controller_->remaining(steady_now)},
            {"reason", activeReason()},
            {"manual_timeout_s", commissioning_ ? raw_options_.manual_timeout_s : options_.manual_timeout_s}
        };
        data["speed_mps"] = speed ? nlohmann::json(*speed) : nlohmann::json(nullptr);
        data["stability_enabled"]=stability_enabled_;
        data["stability_ready"]=stability_enabled_ && stability_decision_.allowed;
        data["ground_drive_supported"]=false;
        data["stability_reason"]=stability_enabled_?stability_decision_.reason:"raised bench only; stability protection disabled";
        data["stability_speed_cap_mps"]=stability_enabled_ && stability_decision_.allowed?
            nlohmann::json(stability_decision_.speed_cap_mps):nlohmann::json(nullptr);
        data["preview_erpm"] = preview ? nlohmann::json(preview->motor_erpm) : nlohmann::json(nullptr);
        data["preview_servo"] = preview ? nlohmann::json(preview->servo_position) : nlohmann::json(nullptr);
        const bool wifi_manual = commissioning_ && limits::wifiManualProfile(raw_options_.manual_timeout_s);
        data["wifi_manual_profile"] = wifi_manual;
        const double command_max_age = wifi_manual ? limits::kWifiManualCommandMaxAgeS : limits::kWiredCommandMaxAgeS;
        data["command_max_age_s"] = command_max_age;
        data["browser_freshness_s"] = command_max_age;
        data["browser_request_timeout_ms"] = wifi_manual ? 1500 : 600;
        if (commissioning_) {
            data["commissioning_setup_acknowledged"] = raw_options_.setup_acknowledged;
            data["commissioning_axis"] = commissioning_axis_;
            data["motor_max_erpm"] = raw_options_.motor_max_erpm;
            data["manual_reverse_max_erpm"] = raw_options_.manual_reverse_max_erpm;
            // True while an operator reversal is released until the wheel stops (at most 0.5 s).
            data["manual_reversal_wait"] = raw_controller_->reversalWaitActive();
            data["servo_min"] = raw_options_.servo_min;
            data["servo_max"] = raw_options_.servo_max;
            data["servo_center"] = raw_options_.servo_center;
            data["servo_center_is_candidate"] = true;
            data["steering_range_config_supported"]=true;
            data["steering_test_servo_min"]=raw_controller_->steeringTestMin();
            data["steering_test_servo_max"]=raw_controller_->steeringTestMax();
            data["steering_test_span_max"]=min(raw_options_.servo_center,1.0-raw_options_.servo_center);
            data["steering_outside_drive_range"]=raw_controller_->outsideDriveRange();
            data["max_duration_s"] = raw_options_.max_duration_s;
            data["continuous_manual_supported"] = true;
            data["continuous_manual_active"] = raw_controller_->continuousManualActive();
            // 명령값만 공개합니다. 서보 위치 센서나 실측 조향각을 의미하지 않습니다.
            data["commanded_servo_position"] = raw_controller_->commandedServoPosition();
            data["commanded_motor_erpm"] = raw_controller_->commandedMotorErpm();
            data["target_motor_erpm"] = raw_controller_->targetMotorErpm();
            data["requested_servo_position"] = raw_controller_->requestedServoPosition();
            data["servo_rate_s"] = raw_options_.manual_servo_rate_s;
            data["motor_control_mode"] = "vesc_speed_pid";
            data["speed_pid_min_erpm"] = speed_pid_min_erpm_;
            data["speed_pid_min_erpm_verified"] = speed_pid_min_erpm_verified_;
            data["steering_input_limit_rad"] = steering_input_limit_rad_;
            data["observed_smooth_start_erpm"] = observed_smooth_start_erpm_;
            data["observed_smooth_start_note"] = "공중 시험 · 사용자 관찰 · 실제 주행 최저속도 미보정";
            data["control_tick_hz"] = 50;
            data["motor_acceleration_erpm_s"] = raw_options_.motor_ramp_erpm_s;
            data["motor_deceleration_erpm_s"] = raw_options_.motor_deceleration_erpm_s;
            data["stall_watchdog_enabled"] = raw_options_.stall_watchdog_enabled;
            data["motor_current_limit_a"] = raw_options_.motor_current_limit_a;
            data["input_current_limit_a"] = raw_options_.current_limit_a;
            data["overcurrent_hard_a"] = raw_options_.overcurrent_hard_a;
        } else {
            data["speed_min"] = calibration_.speed_min_mps;
            data["speed_max"] = calibration_.speed_max_mps;
            data["steering_min"] = calibration_.steering_min_rad;
            data["steering_max"] = calibration_.steering_max_rad;
        }
        data["autonomous_active"]=supervisor_.active();
        data["restart_trace_active"]=restart_trace_until_.has_value();
        return data;
    }
    // ESC temperature and the VESC values for the team GUI.
    void addVescStatus(nlohmann::json& data, double steady_now) {
        data["esc_temp_c"]=thermal_.valid()?nlohmann::json(thermal_.temp_c()):nlohmann::json(nullptr);
        data["esc_temp_state"]=thermal_.state();
        // 2026-11-16: more VESC values for the team GUI (display only; null before the first telemetry sample).
        // input_current_a is the VESC estimate (no DC-bus shunt); Ah/Wh/tacho count from VESC power-up.
        data["fault_name"]=vescFaultName(last_fault_);
        data["telemetry_age_s"]=last_telemetry_rx_?nlohmann::json(max(0.0,steady_now-*last_telemetry_rx_)):nlohmann::json(nullptr);
        {
            const auto& v=vesc_display_;
            const auto shown=[&](auto value){return v.received?nlohmann::json(value):nlohmann::json(nullptr);};
            data["input_current_a"]=shown(v.input_current_a);
            data["input_power_w"]=shown(inputPowerW(last_voltage_,v.input_current_a));
            data["iq_a"]=shown(v.iq_a);
            data["id_a"]=shown(v.id_a);
            data["duty"]=shown(v.duty);
            data["vd_v"]=shown(v.vd_v);
            data["vq_v"]=shown(v.vq_v);
            data["esc_mos_temps_c"]=v.received?nlohmann::json(v.mos_temp_c):nlohmann::json(nullptr);
            data["charge_drawn_ah"]=shown(v.charge_drawn_ah);
            data["charge_regen_ah"]=shown(v.charge_regen_ah);
            data["energy_drawn_wh"]=shown(v.energy_drawn_wh);
            data["energy_regen_wh"]=shown(v.energy_regen_wh);
            data["tacho"]=shown(v.tacho);
            data["tacho_abs"]=shown(v.tacho_abs);
            data["vesc_controller_id"]=shown(v.controller_id);
        }
        data["vesc_fault"]=activeVescFault();
    }
    // Stop output: configuration, what it does now, the long-hold estimate and [HOLD_LONG]. Returns the hold time
    // (vesc_trace hold_s).
    double addStopOutputStatus(nlohmann::json& data, double steady_now) {
        // Stop output configured on this node (0 = not used); see releaseMotor for how it is chosen.
        data["stop_brake_current_a"]=brake_pub_?stop_output_.config().brake_current_a:0.0;
        data["stop_handbrake_current_a"]=handbrake_pub_?stop_output_.config().hold_current_a:0.0;
        data["stop_handbrake_below_erpm"]=stop_output_.config().hold_below_erpm;
        // 2026-11-13 load-sized hold: min 0 = fixed stop_handbrake_current_a; otherwise min..max from the drive load.
        data["stop_handbrake_min_current_a"]=handbrake_pub_&&stop_output_.loadHoldEnabled()?stop_output_.config().hold_min_current_a:0.0;
        data["stop_handbrake_load_gain"]=stop_output_.config().hold_load_gain;
        data["stop_handbrake_rolling_current_a"]=stop_output_.config().hold_rolling_current_a;
        data["stop_handbrake_margin_a"]=stop_output_.config().hold_margin_a;
        data["stop_hold_basis"]=holdBasisName(stop_output_.holdBasis());
        {
            const auto load=stop_output_.holdLoadA();
            data["stop_hold_load_a"]=load?nlohmann::json(*load):nlohmann::json(nullptr);
        }
        // What the stop output is doing now: none while driving or before the first stop.
        data["stop_output"]=stop_output_.last()?stopOutputKindName(stop_output_.last()->kind):"none";
        data["stop_output_a"]=stop_output_.last()?stop_output_.last()->current_a:0.0;
        data["stop_hold_s"]=stop_output_.holdSeconds(steady_now);
        // 2026-11-17 long hold (stop_output.hpp): an estimate for the GUI; the hold current is not changed and the
        // motor temperature is not measured.
        const double hold_a=stop_output_.holding()&&stop_output_.last()?stop_output_.last()->current_a:0.0;
        const double hold_s=hold_a>0.0?stop_output_.holdSeconds(steady_now):0.0;
        data["stop_hold_heat_w"]=holdCopperLossW(hold_a);
        data["stop_hold_long"]=longHold(hold_s,hold_a);
        if(long_hold_warning_.due(hold_s,hold_a))
            RCLCPP_WARN(get_logger(),"[HOLD_LONG] handbrake %.1f A held %.0f s (basis=%s); estimated motor copper loss ~%.0f W; "
                        "the motor temperature is not measured",hold_a,hold_s,holdBasisName(stop_output_.holdBasis()),
                        holdCopperLossW(hold_a));
        // false while the handbrake is held: the VESC then reports a frozen ERPM 0, not a measurement.
        data["erpm_valid"]=stop_output_.erpmValid();
        data["stop_holds_abandoned"]=stop_output_.holdsAbandoned();
        return hold_s;
    }
    // The last closed link/loop window (link_* keys).
    void addLinkStatus(nlohmann::json& data) const {
        {
            // Last closed link/loop window (null before the first one); see link_stats.hpp.
            const auto& w=link_.last();
            const auto ms=[](optional<double> seconds){
                return seconds?nlohmann::json(1000.0*(*seconds)):nlohmann::json(nullptr);};
            data["link_window_s"]=w?nlohmann::json(w->length_s):nlohmann::json(nullptr);
            data["link_commands"]=w?nlohmann::json(w->commands):nlohmann::json(nullptr);
            data["link_cmd_max_gap_ms"]=w?ms(w->max_gap_s):nlohmann::json(nullptr);
            data["link_cmd_age_min_ms"]=w?ms(w->min_age_s):nlohmann::json(nullptr);
            data["link_cmd_age_max_ms"]=w?ms(w->max_age_s):nlohmann::json(nullptr);
            data["link_expiries"]=w?nlohmann::json(w->expiries):nlohmann::json(nullptr);
            data["control_tick_max_ms"]=w?ms(w->max_tick_s):nlohmann::json(nullptr);
        }
    }
#ifdef NOMAD_ENABLE_PLANNING
    // LPP planning, the stop ramp and the slip/stuck display.
    void addPlanningStatus(nlohmann::json& data, double steady_now, double ros_now, bool fresh) {
        data["planning_supported"]=true;
        data["planning_calibration_verified"]=planning_calibration_.verified;
        data["planning_headless"]=planning_headless_;
        data["planning_resume_after_stop"]=planning_resume_after_stop_;
        data["planning_soft_stopped"]=supervisor_.softStopped();
        data["planning_estimated_execution"]=planning_allow_estimated_&&!planning_calibration_.verified;
        data["planning_reset_required"]=supervisor_.blocked();
        data["planning_supervisor_state"]=planningSupervisorStateName(supervisor_.state());
        data["planning_ready"]=planningReady(steady_now,ros_now);
        data["planning_reason"]=planning_guard_->targetReason(ros_now,steady_now);
        data["planning_start_reason"]=planningStartReason(steady_now);
        data["planning_wait_reason"]=supervisor_.softStopped()?planning_wait_reason_:string();
        data["planning_start_ready"]=planning_measured_speed_control_?
            (planningReady(steady_now,ros_now)&&fresh&&!supervisor_.blocked()):planning_start_gate_->ready(steady_now);
        data["planning_measured_speed_control"]=planning_measured_speed_control_;
        data["planning_minimum_running_erpm"]=planning_min_running_erpm_;
        data["planning_running_target_erpm"]=planning_running_target_;
        data["planning_feedback_target_erpm"]=planning_feedback_target_;
        data["planning_feedback_reducing"]=planning_feedback_reducing_;
        data["planning_minimum_start_erpm"]=planning_measured_speed_control_?0:planning_min_start_erpm_;
        data["planning_minimum_start_mps"]=!planning_measured_speed_control_&&planning_calibration_.erpm_per_mps>0?planning_min_start_erpm_/planning_calibration_.erpm_per_mps:0;
        // Wheel speed from the VESC ERPM estimate and planning.erpm_per_mps (not ground speed; frozen at 0 while
        // the handbrake holds, see erpm_valid). estimated_speed_verified mirrors the planning calibration flag.
        data["estimated_speed_mps"]=planning_calibration_.erpm_per_mps>0?
            nlohmann::json(last_raw_erpm_/planning_calibration_.erpm_per_mps):nlohmann::json(nullptr);
        data["estimated_speed_verified"]=planning_calibration_.verified;
        data["planning_feedback_limit_erpm"]=planning_feedback_limit_erpm_;
        data["planning_stop_ramp_s"]=planning_stop_ramp_s_;
        data["planning_link_resume_stable_s"]=link_.resumeStableSeconds();
        // 2026-11-17 (4a) slip/stuck display (slip_monitor.hpp): off = no judgement (see slip_off_reason).
        data["slip_enabled"]=slip_enabled_;
        data["slip_state"]=slip_enabled_?slipStateName(slip_monitor_.state()):"off";
        data["slip_off_reason"]=slip_enabled_?slip_monitor_.offReason():string("slip.enabled is false");
        data["slip_state_s"]=slip_enabled_?max(0.0,steady_now-slip_monitor_.since()):0.0;
        {
            const auto body=slip_monitor_.bodySpeed(),along=slip_monitor_.alongSpeed();
            data["body_speed_mps"]=slip_enabled_&&body?nlohmann::json(*body):nlohmann::json(nullptr);
            data["body_along_mps"]=slip_enabled_&&along?nlohmann::json(*along):nlohmann::json(nullptr);
        }
        data["slip_events"]=slip_monitor_.events();
        data["slip_last_backslide_m"]=slip_monitor_.lastBackslideM();
        data["planning_link_pause"]=link_.paused();
        data["stop_ramp_active"]=raw_controller_&&raw_controller_->stopRampActive();
    }
    // The 1 s status lines the team GUI tails in autonomy (control_trace, vesc_trace) and link_trace.
    // 2026-11-19: the 1 s spacing is kept on the steady clock. RCLCPP_INFO_THROTTLE uses the ROS clock and prints only
    // when now >= last + 1 s, so a wall clock set back (the Pi4 clock has been days off and was corrected by hand)
    // would have silenced both lines for that long; it was also one static per call site, shared by all nodes.
    void logStatusTraces(double steady_now, const optional<PlanningTarget>& requested, double hold_s,
                         const optional<LinkWindow>& link_window) {
        if(status_trace_every_.due(steady_now)){
            RCLCPP_INFO(get_logger(),
                "control_trace source=%s phase=%s requested_erpm=%.1f target_erpm=%.1f output_erpm=%.1f measured_erpm=%.1f current_a=%.2f esc_temp_c=%.1f thermal=%s stop=%s stop_a=%.1f erpm_valid=%d start_gate=%s reset_required=%d",
                supervisor_.active()?"LPP":"IDLE/MANUAL",trialStateName(activeState()),requested?requested->erpm:0,
                raw_controller_->targetMotorErpm(),raw_controller_->commandedMotorErpm(),last_raw_erpm_,last_current_,
                thermal_.temp_c(),thermal_.state().c_str(),
                stop_output_.last()?stopOutputKindName(stop_output_.last()->kind):"none",stop_output_.last()?stop_output_.last()->current_a:0.0,
                static_cast<int>(stop_output_.erpmValid()),
                planningStartReason(steady_now).c_str(),static_cast<int>(supervisor_.blocked()));
            // 2026-11-16: VESC values for the team GUI in autonomy (no HTTP status there; the GUI tails this log).
            // A separate line: control_trace stays as the GUI and log tools parse it, and each line stays under
            // the GUI tail's 400-character cut. servo_cmd is the command sent, not a measured steering position.
            const auto& v=vesc_display_;
            RCLCPP_INFO(get_logger(),
                "vesc_trace voltage_v=%.2f input_current_a=%.2f power_w=%.1f iq_a=%.2f duty=%.3f fault_code=%d fault=%s servo_cmd=%.3f servo_target=%.3f hold_basis=%s telemetry_age_ms=%.0f hold_s=%.1f",
                last_voltage_,v.input_current_a,inputPowerW(last_voltage_,v.input_current_a),v.iq_a,v.duty,last_fault_,
                vescFaultName(last_fault_),raw_controller_->commandedServoPosition(),raw_controller_->requestedServoPosition(),
                holdBasisName(stop_output_.holdBasis()),
                last_telemetry_rx_?1000.0*max(0.0,steady_now-*last_telemetry_rx_):-1.0,hold_s);
        }
        // 2026-11-17: the link/loop window as another separate line, only for a window with news and otherwise
        // every 10 s (link_monitor.hpp traceDue: the GUI reads about 1 KiB of this log per second); status_json
        // carries every window.
        if(link_window&&link_.traceDue(*link_window,steady_now))
            RCLCPP_INFO(get_logger(),"link_trace %s",LinkMonitor::traceFields(*link_window).c_str());
    }
#endif

    bool commissioning_ = false;
    optional<double> reversal_wait_started_; // steady time a manual reversal wait began ([REVERSAL] trace)
    PlanningSupervisor supervisor_; // who owns LPP output: idle/active/soft-stopped/resume-pending/blocked
#ifdef NOMAD_ENABLE_PLANNING
    PlanningCalibration planning_calibration_;
    unique_ptr<PlanningCommandGuard> planning_guard_;
    unique_ptr<PlanningStartGate> planning_start_gate_;
    unique_ptr<PlanningSpeedFeedback> planning_speed_feedback_;
    double planning_running_target_=0;
    double planning_min_running_erpm_=0;
    double planning_stop_ramp_s_=0;          // planning.stop_ramp_s; 0 = LPP stops stop at once
    double planning_stop_ramp_command_erpm_=0.0; // planning.stop_ramp_command_erpm; 0 = the handover speed
    bool slip_enabled_=false;                // slip.enabled (2026-11-17, 4a)
    SlipMonitor slip_monitor_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr slip_odom_sub_;
    rclcpp::Subscription<nomad_interfaces::msg::ModuleStatus>::SharedPtr slip_status_sub_;
    optional<double> stop_ramp_started_;     // steady time the running stop ramp began ([STOP_RAMP] trace)
    optional<StopRampSummary> stop_ramp_summary_; // the running ramp's figures for its end line (2026-11-19)
    optional<double> stop_ramp_seen_rx_;     // last_telemetry_rx_ at the previous ramp tick (new-sample test)
    RepeatGate planning_wait_log_;           // [PLANNING_WAIT] repeat rule (2026-11-19)
    bool planning_measured_speed_control_=false,planning_feedback_reducing_=false;
    double planning_feedback_target_=0;
    optional<double> planning_feedback_tick_;
    double planning_start_hold_s_=.75,planning_restart_cooldown_s_=1,planning_min_start_erpm_=0,planning_feedback_limit_erpm_=0;
    optional<double> planning_overspeed_since_;
    bool planning_headless_=false,planning_allow_estimated_=false;
    bool planning_resume_after_stop_=false;
    rclcpp::Subscription<nomad_interfaces::msg::DriveCommand>::SharedPtr planning_sub_;
    rclcpp::Publisher<nomad_interfaces::msg::VehicleState>::SharedPtr vehicle_state_pub_;
    double autonomous_heartbeat_=0,planning_speed_=NAN,planning_angle_=NAN;
    int planning_feedback_sign_=0;
    optional<double> last_tick_ros_;
#endif
    bool stability_enabled_=false;
    string imu_frame_;
    unique_ptr<StabilityGuard> stability_guard_;
    StabilityDecision stability_decision_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    uint8_t commissioning_axis_ = 0;
    TrialState last_logged_raw_state_ = TrialState::Idle;
    RawOptions raw_options_;
    double speed_pid_min_erpm_ = 50.0;
    bool speed_pid_min_erpm_verified_ = false;
    double steering_input_limit_rad_ = 0.5;
    rclcpp::Service<SteeringRange>::SharedPtr steering_range_service_;
    double observed_smooth_start_erpm_ = 0.0;
    unique_ptr<RawTrialController> raw_controller_;
    TrialOptions options_;
    Calibration calibration_{};
    unique_ptr<TrialController> controller_;
    rclcpp::Publisher<Scalar>::SharedPtr speed_pub_, current_pub_, servo_pub_, brake_pub_, handbrake_pub_;
    StopOutput stop_output_;
    MotorOutputStage motor_output_{stop_output_};  // 2026-11-20: what each output sends (motor_output.hpp)
    double restart_trace_s_ = 3.0, restart_trace_start_ = 0.0, last_iq_ = 0.0;
    optional<double> restart_trace_until_;
    RestartSummary restart_summary_;         // 2026-11-19: the running restart trace's end-line figures
    optional<double> restart_seen_rx_;       // last_telemetry_rx_ at the previous restart tick (new-sample test)
    int restart_new_samples_ = 0;            // samples received since the speed command (peaks from the 2nd)
    bool trace_every_tick_ = false;          // trace_every_tick: per-tick [RESTART_TRACE]/[STOP_RAMP] lines
    optional<double> last_telemetry_rx_;
    size_t graph_telemetry_publishers_=0,graph_speed_subscribers_=0,graph_current_subscribers_=0,graph_servo_subscribers_=0;
    size_t graph_speed_publishers_=0,graph_current_publishers_=0,graph_servo_publishers_=0,graph_other_publishers_=0;
    bool graph_competing_publishers_=false;
    size_t graph_brake_publishers_=0,graph_brake_subscribers_=0,graph_handbrake_publishers_=0,graph_handbrake_subscribers_=0;
    string planning_wait_reason_="LPP pause; waiting for fresh command";
    // 2026-11-12: ESC MOSFET temperature guard (warn 65, stop 80, resume below 70 C).
    nomad_thermal::ThermalGuard thermal_;double last_thermal_warn_=0;
    // 과열 정지 사유 문구: 기준 온도는 ThermalConfig에서 가져옵니다(예: "ESC over-temperature (>=80 C)", "70 C").
    static string celsiusText(double c) { char text[16]; snprintf(text, sizeof text, "%g", c); return text; }
    string escOverTemp() const { return "ESC over-temperature (>=" + celsiusText(thermal_.config().stop_c) + " C)"; }
    string escResumeTemp() const { return celsiusText(thermal_.config().resume_c) + " C"; }
    rclcpp::Subscription<VescState>::SharedPtr telemetry_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, status_json_pub_;
    rclcpp::Service<Manual>::SharedPtr manual_service_;
    rclcpp::Service<Commissioning>::SharedPtr commissioning_service_;
    string manual_session_;
    set<string> closed_sessions_;
    uint64_t manual_sequence_ = 0;
    optional<double> last_accepted_raw_update_at_;
    bool sessions_exhausted_ = false;
    rclcpp::Service<Trigger>::SharedPtr start_service_, stop_service_, reset_service_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr time_guard_;
    vector<string> other_command_topics_;
    optional<double> last_graph_check_at_;
    bool cached_driver_ready_ = false;
    double last_status_at_ = 0.0;
    double last_raw_erpm_ = 0.0, last_voltage_ = 0.0, last_current_ = 0.0;
    int last_fault_ = -1;
    VescDisplay vesc_display_;
    LinkMonitor link_;                  // 2026-11-19: link/loop window, link-loss resume wait, link_trace rule
    PeriodGate status_trace_every_{1.0};  // 2026-11-19: control_trace/vesc_trace spacing on the steady clock
    LongHoldWarning long_hold_warning_; // 2026-11-17 [HOLD_LONG] warning lines
};
} // namespace

shared_ptr<ControllerNode> ControllerNode::create(const rclcpp::NodeOptions& options) {
    return std::make_shared<ControllerNodeImpl>(options);
}
} // namespace nomad
