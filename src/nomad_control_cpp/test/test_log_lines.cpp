// 팀 GUI와 현장 로그 도구가 읽는 로그 줄(log_lines.hpp)의 문구를 ROS 없이 글자 그대로 고정한다.
// 기대 문자열이 바뀌면 GUI 파서(developer_control.py, vesc_status.py)와 기록 도구도 함께 확인해야 한다.
#include "nomad_control_cpp/log_lines.hpp"
#include "test_support.hpp"
#include <iostream>
#include <string>
using namespace std;
using namespace nomad;

namespace {
using nomad_test::checks; using nomad_test::failures; using nomad_test::expect;

// 기대와 다르면 두 줄을 함께 출력해 어디가 달라졌는지 보이게 한다.
void expectLine(const string& actual, const string& expected, const char* name) {
    expect(actual == expected, name);
    if (actual != expected) cerr << "  actual:   " << actual << "\n  expected: " << expected << '\n';
}

// control_trace: 자율 주행 중과 대기 중, 정지 출력이 없을 때의 "none"/0.0.
void controlTrace() {
    expectLine(controlTraceLine("LPP", "RUNNING", 930.5, 900.04, 875.06, -12.34, 3.456, 41.26, "ok", "brake", 20.0, 1,
                                "ready", 0),
               "control_trace source=LPP phase=RUNNING requested_erpm=930.5 target_erpm=900.0 output_erpm=875.1 "
               "measured_erpm=-12.3 current_a=3.46 esc_temp_c=41.3 thermal=ok stop=brake stop_a=20.0 erpm_valid=1 "
               "start_gate=ready reset_required=0",
               "control_trace while driving");
    expectLine(controlTraceLine("IDLE/MANUAL", "IDLE", 0, 0, -0.0, 0, 0, 0, "unknown", "none", 0.0, 0, "no_command", 1),
               "control_trace source=IDLE/MANUAL phase=IDLE requested_erpm=0.0 target_erpm=0.0 output_erpm=-0.0 "
               "measured_erpm=0.0 current_a=0.00 esc_temp_c=0.0 thermal=unknown stop=none stop_a=0.0 erpm_valid=0 "
               "start_gate=no_command reset_required=1",
               "control_trace while idle (a negative zero command prints -0.0)");
}

// vesc_trace: 텔레메트리가 있을 때와 없을 때(fault_code=-1, telemetry_age_ms=-1).
void vescTrace() {
    expectLine(vescTraceLine(16.789, 2.347, 39.4, 5.678, 0.1234, 0, "NONE", 0.5126, 0.5, "load", 12.7, 0.0),
               "vesc_trace voltage_v=16.79 input_current_a=2.35 power_w=39.4 iq_a=5.68 duty=0.123 fault_code=0 "
               "fault=NONE servo_cmd=0.513 servo_target=0.500 hold_basis=load telemetry_age_ms=13 hold_s=0.0",
               "vesc_trace with telemetry");
    expectLine(vescTraceLine(0, 0, 0, 0, 0, -1, "NO_TELEMETRY", 0.5, 0.5, "unknown", -1.0, 12.34),
               "vesc_trace voltage_v=0.00 input_current_a=0.00 power_w=0.0 iq_a=0.00 duty=0.000 fault_code=-1 "
               "fault=NO_TELEMETRY servo_cmd=0.500 servo_target=0.500 hold_basis=unknown telemetry_age_ms=-1 hold_s=12.3",
               "vesc_trace without telemetry");
}

// [STOP_RAMP] begin: handover_erpm은 명령 끝과 다를 때만, 그 글자는 40바이트 버퍼에서 잘린다.
void stopRampBegin() {
    expectLine(stopRampBeginLine("planner_stop", 930.0, 912.4, 930.0, 400.0, 200.0, 1.5, -3.21),
               "[STOP_RAMP] begin reason=planner_stop cmd_erpm=930 measured_erpm=912 ramp_from_erpm=930 end_erpm=400 "
               "handover_erpm=200 ramp_s=1.50 iq_a=-3.21",
               "stop ramp begin with a separate handover speed");
    expectLine(stopRampBeginLine("planner_stop", 930.0, 912.4, 930.0, 200.0, 200.0, 1.5, -3.21),
               "[STOP_RAMP] begin reason=planner_stop cmd_erpm=930 measured_erpm=912 ramp_from_erpm=930 end_erpm=200 "
               "ramp_s=1.50 iq_a=-3.21",
               "stop ramp begin without handover_erpm when the command ends at the handover speed");
    // 2^100은 정확히 표현되는 31자리 수: 앞의 " handover_erpm="(15자)과 합쳐 39자에서 잘린다.
    // volatile: 컴파일러가 상수로 잘림을 미리 계산해 경고하지 않도록 실행 중 값으로 넘긴다.
    volatile double huge_erpm = 1267650600228229401496703205376.0;
    expectLine(stopRampBeginLine("x", 0, 0, 0, 0, huge_erpm, 0, 0),
               "[STOP_RAMP] begin reason=x cmd_erpm=0 measured_erpm=0 ramp_from_erpm=0 end_erpm=0 "
               "handover_erpm=126765060022822940149670 ramp_s=0.00 iq_a=0.00",
               "stop ramp begin keeps the 39-character handover text");
}

// [STOP_RAMP] end: 요약 필드는 그대로 뒤에 붙고, 긴 줄도 자르지 않는다(rclcpp 로그와 같음).
void stopRampEnd() {
    expectLine(stopRampEndLine(0.734, 180.4, "STOPPED_OUTPUT", "LPP STOP", "wait_s=na"),
               "[STOP_RAMP] end t=0.734 measured_erpm=180 state=STOPPED_OUTPUT reason=LPP STOP wait_s=na",
               "stop ramp end");
    const string fields = "wait_s=0.12 end_samples=2 end_above=1 erpm_last=260/190/150 iq_peak_a=-8.40";
    expectLine(stopRampEndLine(1.2345, -0.4, "IDLE", "planner_stop", fields.c_str()),
               "[STOP_RAMP] end t=1.234 measured_erpm=-0 state=IDLE reason=planner_stop " + fields,
               "stop ramp end with the summary fields");
    const string long_fields(3000, 'x');
    const string line = stopRampEndLine(0, 0, "IDLE", "r", long_fields.c_str());
    expect(line.size() == string("[STOP_RAMP] end t=0.000 measured_erpm=0 state=IDLE reason=r ").size() + 3000 &&
           line.compare(line.size() - 3000, 3000, long_fields) == 0,
           "a line longer than any fixed buffer is kept whole");
}
}  // namespace

int main() {
    controlTrace();
    vescTrace();
    stopRampBegin();
    stopRampEnd();
    cout << checks << " log line checks, " << failures << " failures\n";
    return failures == 0 ? 0 : 1;
}
