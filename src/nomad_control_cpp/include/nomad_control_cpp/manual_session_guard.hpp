#pragma once
// GUI 수동 세션 방어(manual_control / commissioning_control 서비스). 노드는 요청 순서(ID 검사 → STOP → 안정성 →
// 명령 신선도 → START/UPDATE)와 출력·응답 문구를 맡고, 이 클래스는 그 판단에 쓰는 세션 상태만 가진다.
// - 세션 ID는 16진 32자. 끝난 세션 ID(STOP, 거부된 START, 닫힌 세션)는 다시 쓰지 못한다(한 프로세스에서 4096개까지,
//   그 뒤에는 모든 세션을 거부하므로 재시작이 필요하다).
// - 명령 stamp가 없거나 0 이하이거나, 미래로 kFutureStampToleranceS보다 앞서거나 허용 나이보다 오래되면 거부한다.
//   허용 나이는 노드가 정한다(유선 0.30 s, Wi-Fi 수동 프로필의 MANUAL 1.5 s: control_limits.hpp commandMaxAge).
// - UPDATE는 열린 세션의 더 큰 순번만 받는다.
// - GUI 자율 승인 세션의 운용자 heartbeat(kOperatorHeartbeatS)도 여기서 잰다.
// ROS 없이 단위 시험(test_manual_session_guard.cpp)으로 확인한다.
#include "nomad_control_cpp/control_limits.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <string>

namespace nomad {

class ManualSessionGuard {
public:
    static constexpr std::size_t kMaxClosedSessions = 4096;  // 기억하는 끝난 세션 ID 수의 상한

    // 세션 ID 형식: 16진 숫자 32자.
    static bool validId(const std::string& session) {
        return session.size() == 32 &&
            std::all_of(session.begin(), session.end(), [](unsigned char c) { return std::isxdigit(c); });
    }

    // 명령 stamp가 받을 수 없는 값인지: 없음(형식 오류), 0 이하, 너무 먼 미래, max_command_age_s보다 오래됨.
    static bool staleCommand(std::optional<double> wire_stamp, double ros_now, double max_command_age_s) {
        const double stamp = wire_stamp.value_or(0.0);
        const double age = ros_now - stamp;
        return !wire_stamp || stamp <= 0.0 || age < -limits::kFutureStampToleranceS || age > max_command_age_s;
    }

    // STOP 요청: START보다 먼저 와도 나중의 START가 구동을 되살리지 못하게 ID를 기록한다. 기록 공간이 다 찼으면
    // 이후 모든 세션을 거부한다. 지금 열린 세션의 STOP이면 true(노드가 출력을 멈춘다).
    bool stop(const std::string& session) {
        if (closed_.size() < kMaxClosedSessions) closed_.insert(session);
        else exhausted_ = true;
        return current_ == session;
    }

    // 이 ID로 START/UPDATE를 받을 수 있는지: 기록 공간이 남았고 이미 끝난 세션이 아님.
    bool usable(const std::string& session) const {
        return !exhausted_ && closed_.size() < kMaxClosedSessions && !closed_.count(session);
    }

    // 열린 세션이 있는지(있으면 새 START를 받지 않는다).
    bool open() const { return !current_.empty(); }

    // START 결과: 수락이면 열린 세션과 순번이 되고, 거부면 그 ID는 다시 쓰지 못한다.
    void onStart(const std::string& session, std::uint64_t sequence, bool accepted) {
        if (accepted) { current_ = session; sequence_ = sequence; }
        else closed_.insert(session);
    }

    // UPDATE: 열린 세션의 이전보다 큰 순번이면 그 순번을 기록하고 true. 끝난 ID인지는 노드가 먼저 usable()로 본다.
    bool acceptUpdate(const std::string& session, std::uint64_t sequence) {
        if (current_ != session || sequence <= sequence_) return false;
        sequence_ = sequence;
        return true;
    }

    // 열린 세션을 닫는다. 닫힌 ID는 다시 쓰지 못한다.
    void close() {
        if (!current_.empty()) closed_.insert(current_);
        current_.clear();
    }

    // GUI 자율 승인 세션의 heartbeat 갱신: 명령이 보내진 시각을 steady 시계로 옮겨 기록한다.
    void refreshHeartbeat(double steady_now, double ros_now, double command_stamp) {
        heartbeat_ = steady_now - std::max(0.0, ros_now - command_stamp);
    }
    // 마지막 heartbeat가 kOperatorHeartbeatS보다 오래됐는지.
    bool heartbeatExpired(double steady_now) const {
        return steady_now - heartbeat_ > limits::kOperatorHeartbeatS;
    }

private:
    std::string current_;            // 열린 세션 ID(없으면 빈 문자열)
    std::set<std::string> closed_;   // 다시 쓰지 못하는 끝난 세션 ID
    std::uint64_t sequence_ = 0;     // 열린 세션이 마지막으로 받은 순번
    bool exhausted_ = false;         // 끝난 세션 기록 공간이 다 참
    double heartbeat_ = 0.0;         // 자율 승인 세션의 마지막 heartbeat(steady 시각)
};

} // namespace nomad
