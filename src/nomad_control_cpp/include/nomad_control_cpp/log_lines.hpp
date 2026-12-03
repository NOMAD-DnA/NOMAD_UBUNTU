#pragma once
// 팀 GUI와 현장 로그 도구가 읽는 로그 줄의 문구. 노드는 이 함수가 만든 줄을 그대로 출력하고(RCLCPP_INFO "%s"),
// ROS가 없어 단위 시험(test_log_lines.cpp)이 글자 그대로 고정한다. 키·순서·소수 자리를 바꾸면 GUI 파서
// (developer_control.py trace_from_line, vesc_status.py vesc_trace_from_line)도 함께 바꿔야 한다.
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

namespace nomad {

namespace log_line_detail {
// printf 형식 그대로, 길이 제한 없이 문자열을 만든다(rclcpp 로그와 같은 vsnprintf 결과).
#if defined(__GNUC__)
__attribute__((__format__(__printf__, 1, 2)))
#endif
inline std::string printfText(const char* format_text, ...) {
    va_list args;
    va_start(args, format_text);
    va_list measure;
    va_copy(measure, args);
    const int size = std::vsnprintf(nullptr, 0, format_text, measure);
    va_end(measure);
    std::vector<char> text(size > 0 ? static_cast<std::size_t>(size) + 1 : 1, '\0');
    if (size > 0) std::vsnprintf(text.data(), text.size(), format_text, args);
    va_end(args);
    return std::string(text.data());
}
}  // namespace log_line_detail

// 1초 상태 줄 control_trace: 출력 소유자, 상태, 요청·목표·출력·측정 ERPM, 전류, ESC 온도, 정지 출력, 출발 조건.
inline std::string controlTraceLine(const char* source, const char* phase, double requested_erpm, double target_erpm,
                                    double output_erpm, double measured_erpm, double current_a, double esc_temp_c,
                                    const char* thermal, const char* stop, double stop_a, int erpm_valid,
                                    const char* start_gate, int reset_required) {
    return log_line_detail::printfText(
        "control_trace source=%s phase=%s requested_erpm=%.1f target_erpm=%.1f output_erpm=%.1f measured_erpm=%.1f current_a=%.2f esc_temp_c=%.1f thermal=%s stop=%s stop_a=%.1f erpm_valid=%d start_gate=%s reset_required=%d",
        source, phase, requested_erpm, target_erpm, output_erpm, measured_erpm, current_a, esc_temp_c, thermal, stop,
        stop_a, erpm_valid, start_gate, reset_required);
}

// 1초 상태 줄 vesc_trace: VESC 전압·전류·전력·duty·고장, 조향 명령, 정지 유지 근거, 텔레메트리 나이(없으면 -1).
inline std::string vescTraceLine(double voltage_v, double input_current_a, double power_w, double iq_a, double duty,
                                 int fault_code, const char* fault, double servo_cmd, double servo_target,
                                 const char* hold_basis, double telemetry_age_ms, double hold_s) {
    return log_line_detail::printfText(
        "vesc_trace voltage_v=%.2f input_current_a=%.2f power_w=%.1f iq_a=%.2f duty=%.3f fault_code=%d fault=%s servo_cmd=%.3f servo_target=%.3f hold_basis=%s telemetry_age_ms=%.0f hold_s=%.1f",
        voltage_v, input_current_a, power_w, iq_a, duty, fault_code, fault, servo_cmd, servo_target, hold_basis,
        telemetry_age_ms, hold_s);
}

// 정지 램프 시작 줄 [STOP_RAMP] begin. handover_erpm은 명령 끝(end_erpm)과 다를 때만 붙는다(39자 버퍼).
inline std::string stopRampBeginLine(const char* reason, double cmd_erpm, double measured_erpm, double ramp_from_erpm,
                                     double end_erpm, double handover_erpm, double ramp_s, double iq_a) {
    char handover[40] = "";
    if (end_erpm != handover_erpm) std::snprintf(handover, sizeof(handover), " handover_erpm=%.0f", handover_erpm);
    return log_line_detail::printfText(
        "[STOP_RAMP] begin reason=%s cmd_erpm=%.0f measured_erpm=%.0f ramp_from_erpm=%.0f end_erpm=%.0f%s ramp_s=%.2f iq_a=%.2f",
        reason, cmd_erpm, measured_erpm, ramp_from_erpm, end_erpm, handover, ramp_s, iq_a);
}

// 정지 램프 끝 줄 [STOP_RAMP] end: 경과 시간, 측정 ERPM, 끝난 뒤 상태와 이유, 요약 필드(StopRampSummary::fields).
inline std::string stopRampEndLine(double t, double measured_erpm, const char* state, const char* reason,
                                   const char* fields) {
    return log_line_detail::printfText("[STOP_RAMP] end t=%.3f measured_erpm=%.0f state=%s reason=%s %s", t,
                                       measured_erpm, state, reason, fields);
}

}  // namespace nomad
