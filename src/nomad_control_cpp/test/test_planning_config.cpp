// LPP 계획 설정(planning_config.hpp)을 ROS 없이 확인한다: 기본값과 읽는(선언하는) 순서, 배포 설정 4개의 값,
// 노드와 ROS 시험이 기대하는 거부 문구, 여러 값이 잘못됐을 때 먼저 걸리는 검사, 감속 설정 확인 함수가 불리는 자리.
#include "nomad_control_cpp/planning_config.hpp"
#include "test_support.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>
using namespace std;
using namespace nomad;

namespace {
using nomad_test::checks; using nomad_test::failures; using nomad_test::expect;
using Value = variant<bool, int, double, vector<double>>;

// params 파일 대신 쓰는 설정 값과, 읽힌 이름의 순서
struct Params {
    map<string, Value> values;
    vector<string> declared;
    PlanningConfig load(const PlanningConfigContext& context) {
        declared.clear();
        return loadPlanningConfig(context, [this](const string& name, const auto& value) {
            using T = decay_t<decltype(value)>;
            declared.push_back(name);
            const auto it = values.find(name);
            return it == values.end() ? value : get<T>(it->second);
        });
    }
};

// 노드가 읽는 planning.* 이름 순서(read-only ROS 파라미터 선언 순서)
const vector<string> kDeclareOrder = {
    "planning.headless", "planning.resume_after_stop", "planning.start_hold_s", "planning.restart_cooldown_s",
    "planning.minimum_start_erpm", "planning.feedback_limit_erpm", "planning.measured_speed_control",
    "planning.minimum_running_erpm", "planning.link_resume_stable_s", "planning.stop_ramp_s",
    "planning.stop_ramp_command_erpm", "planning.allow_estimated_calibration", "planning.calibration_verified",
    "planning.erpm_per_mps", "planning.servo_per_rad", "planning.servo_zero", "planning.max_mps", "planning.max_rad",
    "planning.steering_rads", "planning.steering_servos", "planning.feedback_erpm_sign"};

// commissioning.yaml 배포값(commission 모드, 최대 1850, 과속 2500, 정지 판정 50, 램프 1200, 핸드브레이크 진입 200)
PlanningConfigContext deployedContext() {
    PlanningConfigContext context;
    context.commissioning = true;
    context.motor_max_erpm = 1850.0;
    context.speed_pid_min_erpm = 50.0;
    context.stop_ramp_end_erpm = 200.0;
    context.max_stop_ramp_s = 1.0;
    context.stationary_erpm = 50.0;
    context.overspeed_erpm = 2500.0;
    context.motor_ramp_erpm_s = 1200.0;
    return context;
}

// planning.yaml + planning_headless.yaml의 planning.* 값(nomad_vehicle_ready.yaml에는 planning.* 없음)
map<string, Value> deployedValues() {
    return {
        {"planning.calibration_verified", false}, {"planning.erpm_per_mps", 3721.882617894008},
        {"planning.feedback_erpm_sign", 0}, {"planning.servo_per_rad", 0.0}, {"planning.servo_zero", 0.5},
        {"planning.max_mps", 0.25}, {"planning.max_rad", 0.6108652381980153},
        {"planning.steering_rads", vector<double>{-0.6108652381980153, 0.0, 0.6108652381980153}},
        {"planning.steering_servos", vector<double>{0.0, 0.5, 1.0}},
        {"planning.headless", true}, {"planning.resume_after_stop", true}, {"planning.measured_speed_control", true},
        {"planning.minimum_running_erpm", 1000.0}, {"planning.feedback_limit_erpm", 1200.0},
        {"planning.stop_ramp_s", 0.3}, {"planning.link_resume_stable_s", 0.3},
        {"planning.allow_estimated_calibration", true}};
}

// 설정을 읽다가 나온 거부 문구(거부하지 않으면 빈 문자열)
string refusal(map<string, Value> values, const PlanningConfigContext& context = deployedContext()) {
    Params params{move(values), {}};
    try { params.load(context); } catch (const invalid_argument& error) { return error.what(); }
    return "";
}

void testDefaults() {
    Params params;
    const auto c = params.load(PlanningConfigContext{});
    expect(params.declared == kDeclareOrder, "defaults: every planning.* name is read once, in the node's order");
    expect(!c.headless && !c.resume_after_stop && !c.measured_speed_control && !c.allow_estimated,
           "defaults: headless, resume, measured speed and estimated calibration off");
    expect(c.start_hold_s == 0.75 && c.restart_cooldown_s == 1.0 && c.min_start_erpm == 0.0 &&
           c.feedback_limit_erpm == 0.0 && c.min_running_erpm == 0.0,
           "defaults: start hold 0.75 s, cooldown 1 s, start/feedback/running ERPM 0");
    expect(c.link_resume_stable_s == 0.3 && c.stop_ramp_s == 0.0 && c.stop_ramp_command_erpm == 0.0,
           "defaults: link resume 0.3 s, no stop ramp, ramp command end 0 (the handover)");
    expect(!c.calibration.verified && c.calibration.erpm_per_mps == 0.0 && c.calibration.servo_per_rad == 0.0 &&
           c.calibration.servo_zero == 0.5 && c.calibration.max_mps == 0.0 && c.calibration.max_rad == 0.0 &&
           c.calibration.steering_rads.empty() && c.calibration.steering_servos.empty() && c.feedback_sign == 0,
           "defaults: unverified empty calibration, servo zero 0.5, feedback sign 0");
    // headless + 측정 속도 제어일 때만 최소 주행 ERPM 기본값이 700이다.
    Params measured{{{"planning.headless", true}, {"planning.measured_speed_control", true},
                     {"planning.feedback_limit_erpm", 1200.0}}, {}};
    PlanningConfigContext commission;
    commission.commissioning = true;
    expect(measured.load(commission).min_running_erpm == 700.0, "defaults: headless measured running floor 700 ERPM");
}

void testDeployed() {
    Params params{deployedValues(), {}};
    int ramp_checks = 0;
    PlanningConfig seen;
    const auto c = loadPlanningConfig(deployedContext(),
        [&params](const string& name, const auto& value) {
            using T = decay_t<decltype(value)>;
            params.declared.push_back(name);
            const auto it = params.values.find(name);
            return it == params.values.end() ? value : get<T>(it->second);
        },
        [&](const PlanningConfig& partial) { ++ramp_checks; seen = partial; });
    expect(params.declared == kDeclareOrder, "deployed: the same declaration order");
    expect(c.headless && c.resume_after_stop && c.measured_speed_control && c.allow_estimated,
           "deployed: headless measured planning that resumes, estimated calibration allowed");
    expect(c.min_running_erpm == 1000.0 && c.feedback_limit_erpm == 1200.0 && c.stop_ramp_s == 0.3 &&
           c.link_resume_stable_s == 0.3 && c.stop_ramp_command_erpm == 0.0,
           "deployed: running floor 1000, feedback limit 1200, stop ramp 0.3 s, link resume 0.3 s");
    expect(!c.calibration.verified && c.calibration.erpm_per_mps == 3721.882617894008 &&
           c.calibration.max_mps == 0.25 && c.calibration.max_rad == 0.6108652381980153 &&
           c.calibration.steering_rads.size() == 3 && c.calibration.steering_servos == vector<double>{0.0, 0.5, 1.0} &&
           c.feedback_sign == 0 && c.calibration.validSteering(),
           "deployed: estimated calibration 3721.88 ERPM per m/s, +/-0.6109 rad steering table");
    expect(ramp_checks == 1 && seen.stop_ramp_s == 0.3 && seen.stop_ramp_command_erpm == 0.0 &&
           !seen.allow_estimated && seen.calibration.erpm_per_mps == 0.0,
           "deployed: the stop ramp hook runs once, after the ramp settings and before the calibration");
}

void testRefusals() {
    const auto deployed = deployedValues();
    const auto with = [&](map<string, Value> extra) {
        auto values = deployed;
        for (auto& entry : extra) values[entry.first] = entry.second;
        return values;
    };
    PlanningConfigContext bench = deployedContext();
    bench.commissioning = false;
    expect(refusal({{"planning.headless", true}}, bench) == "planning.headless requires mode=commission",
           "refused: headless outside commission mode");
    Params headless_bench{{{"planning.headless", true}}, {}};
    try { headless_bench.load(bench); } catch (const invalid_argument&) {}
    expect(headless_bench.declared == vector<string>{"planning.headless"}, "refused: nothing is read after a refusal");
    expect(refusal({{"planning.minimum_running_erpm", 500.0}}) ==
           "planning running floor requires measured headless mode and bounded ERPM",
           "refused: running floor without measured headless mode");
    expect(refusal(with({{"planning.minimum_running_erpm", 1300.0}})) ==
           "planning running floor requires measured headless mode and bounded ERPM",
           "refused: running floor above the feedback limit");
    expect(refusal({{"planning.link_resume_stable_s", 2.5}}) == "planning.link_resume_stable_s=2.500000 outside 0 <= x <= 2",
           "refused: link resume wait above 2 s");
    const string command_end = "planning.stop_ramp_command_erpm must be 0 (not set: the handover) or within "
                               "[speed_pid_min_erpm, the handover: stop_handbrake_below_erpm, 200 if 0]";
    for (double value : {-1.0, 49.0, 200.5, numeric_limits<double>::quiet_NaN()})
        expect(refusal(with({{"planning.stop_ramp_command_erpm", value}})) == command_end,
               "refused: stop ramp command end outside [50, 200]");
    for (double value : {0.0, 50.0, 150.0, 200.0})
        expect(refusal(with({{"planning.stop_ramp_command_erpm", value}})).empty(),
               "accepted: stop ramp command end 0, 50, 150, 200");
    const string ramp = "planning.stop_ramp_s must be within 0..1 s and needs headless measured planning that resumes after a stop";
    for (double value : {-0.1, 1.01, numeric_limits<double>::quiet_NaN()})
        expect(refusal(with({{"planning.stop_ramp_s", value}})) == ramp, "refused: stop ramp time outside 0..1 s");
    expect(refusal(with({{"planning.resume_after_stop", false}})) == ramp, "refused: stop ramp without resume");
    expect(refusal(with({{"planning.stop_ramp_s", 1.0}})).empty(), "accepted: stop ramp 1 s");
    expect(refusal({{"planning.feedback_limit_erpm", 3000.0}}) == "invalid autonomous feedback ERPM limit",
           "refused: feedback limit above 2500");
    expect(refusal(with({{"planning.feedback_limit_erpm", 2460.0}})) ==
           "planning.feedback_limit_erpm=2460.000000 + commissioning.stationary_erpm must stay below "
           "commissioning.overspeed_erpm=2500.000000",
           "refused: measured slowdown would start above the overspeed latch");
    expect(refusal({{"planning.start_hold_s", -1.0}}) == "invalid planning start gate configuration",
           "refused: negative start hold (start gate check)");
    expect(refusal({{"planning.measured_speed_control", true}}) ==
           "measured speed control requires headless planning and a positive feedback limit",
           "refused: measured speed control outside headless mode");
    PlanningConfigContext no_ramp = deployedContext();
    no_ramp.motor_ramp_erpm_s = 0.0;
    expect(refusal(deployed, no_ramp) == "invalid planning speed feedback configuration",
           "refused: speed feedback without a positive recovery ramp");
    expect(refusal({{"planning.resume_after_stop", true}}) == "planning pause resume requires headless mode",
           "refused: pause resume outside headless mode");
    expect(refusal({{"planning.allow_estimated_calibration", true}}) ==
           "estimated calibration opt-in requires headless planning mode",
           "refused: estimated calibration outside headless mode");
    expect(refusal(with({{"planning.calibration_verified", true}})) ==
           "planning.feedback_erpm_sign must be measured as +1 or -1",
           "refused: verified calibration without a measured feedback sign");
    expect(refusal(with({{"planning.calibration_verified", true}, {"planning.feedback_erpm_sign", -1}})).empty(),
           "accepted: verified calibration with feedback sign -1");
}

// 여러 값이 잘못되면 노드와 같은 순서로 먼저 걸리는 검사의 문구가 나온다.
void testOrder() {
    expect(refusal({{"planning.start_hold_s", -1.0}, {"planning.resume_after_stop", true}}) ==
           "invalid planning start gate configuration", "order: start gate check before the resume check");
    expect(refusal({{"planning.link_resume_stable_s", 3.0}, {"planning.feedback_limit_erpm", 3000.0}}) ==
           "planning.link_resume_stable_s=3.000000 outside 0 <= x <= 2", "order: link resume before feedback limit");
    // 감속 설정 확인 함수(노드의 [STOP_RAMP] 시작 줄)는 되먹임 한계 검사보다 먼저 불린다.
    auto values = deployedValues();
    values["planning.minimum_running_erpm"] = 0.0;
    values["planning.feedback_limit_erpm"] = 3000.0;
    Params params{values, {}};
    int ramp_checks = 0;
    string error;
    try {
        loadPlanningConfig(deployedContext(),
            [&params](const string& name, const auto& value) {
                using T = decay_t<decltype(value)>;
                const auto it = params.values.find(name);
                return it == params.values.end() ? value : get<T>(it->second);
            },
            [&](const PlanningConfig&) { ++ramp_checks; });
    } catch (const invalid_argument& refused) { error = refused.what(); }
    expect(ramp_checks == 1 && error == "invalid autonomous feedback ERPM limit",
           "order: the stop ramp hook runs before the feedback limit refusal");
}
} // namespace

int main() {
    testDefaults();
    testDeployed();
    testRefusals();
    testOrder();
    cout << checks << " checks, " << failures << " failures\n";
    return failures ? 1 : 0;
}
