// GUI 수동 세션 방어(manual_session_guard.hpp)를 ROS 없이 확인한다: 세션 ID 형식, 끝난 ID 재사용 금지와 4096개 상한,
// 명령 stamp 신선도(유선·Wi-Fi 수동 프로필), UPDATE 순번, 자율 승인 세션의 운용자 heartbeat.
#include "nomad_control_cpp/manual_session_guard.hpp"
#include "test_support.hpp"
#include <cstdio>
#include <iostream>
#include <optional>
#include <string>
using namespace std;
using namespace nomad;

namespace {
using nomad_test::checks; using nomad_test::failures; using nomad_test::expect;

// i번째 시험용 세션 ID(16진 32자)
string sessionId(unsigned i) {
    char text[40];
    snprintf(text, sizeof(text), "%032x", i);
    return text;
}

// 세션 ID는 16진 숫자 32자만 받는다.
void idFormat() {
    expect(ManualSessionGuard::validId(string(32, 'a')), "32 lowercase hex digits are a valid id");
    expect(ManualSessionGuard::validId("0123456789ABCDEFabcdef0123456789"), "mixed-case hex digits are a valid id");
    expect(!ManualSessionGuard::validId(string(31, 'a')), "31 digits are refused");
    expect(!ManualSessionGuard::validId(string(33, 'a')), "33 digits are refused");
    expect(!ManualSessionGuard::validId(string(31, 'a') + "g"), "a non-hex character is refused");
    expect(!ManualSessionGuard::validId(""), "an empty id is refused");
}

// 명령 stamp: 없음·0 이하·너무 먼 미래·허용 나이 초과는 거부. 허용 나이는 유선 0.30 s, Wi-Fi 수동 MANUAL 1.5 s.
void freshness() {
    const double now = 100.0, wired = limits::kWiredCommandMaxAgeS;
    expect(ManualSessionGuard::staleCommand(nullopt, now, wired), "a malformed stamp is stale");
    expect(ManualSessionGuard::staleCommand(0.0, now, 1e9), "a zero stamp is stale");
    expect(ManualSessionGuard::staleCommand(-1.0, now, 1e9), "a negative stamp is stale");
    expect(!ManualSessionGuard::staleCommand(now - 0.10, now, wired), "a 0.10 s old command is fresh on the wired limit");
    expect(ManualSessionGuard::staleCommand(now - 0.40, now, wired), "a 0.40 s old command is stale on the wired limit");
    expect(!ManualSessionGuard::staleCommand(now + 0.04, now, wired), "a stamp 0.04 s ahead is within the clock skew allowance");
    expect(ManualSessionGuard::staleCommand(now + 0.06, now, wired), "a stamp 0.06 s ahead is refused");
    // Wi-Fi 수동 프로필(manual_timeout_s > 0.35)은 MANUAL 축만 1.5 s까지 받는다.
    const double wifi_manual = limits::commandMaxAge(true, 0.50), wifi_motor = limits::commandMaxAge(false, 0.50);
    expect(!ManualSessionGuard::staleCommand(now - 1.0, now, wifi_manual), "Wi-Fi MANUAL accepts a 1.0 s old command");
    expect(ManualSessionGuard::staleCommand(now - 1.6, now, wifi_manual), "Wi-Fi MANUAL refuses a 1.6 s old command");
    expect(ManualSessionGuard::staleCommand(now - 1.0, now, wifi_motor), "Wi-Fi MOTOR/STEERING keep the wired limit");
    expect(ManualSessionGuard::staleCommand(now - 1.0, now, limits::commandMaxAge(true, 0.35)),
           "manual_timeout_s 0.35 is still the wired profile");
}

// START·UPDATE·닫기: 열린 세션의 더 큰 순번만 받고, 닫힌 ID는 다시 쓰지 못한다.
void startUpdateClose() {
    ManualSessionGuard guard;
    const string a = sessionId(1), b = sessionId(2);
    expect(!guard.open() && guard.usable(a), "a new guard has no open session and accepts a new id");
    guard.onStart(a, 5, true);
    expect(guard.open() && guard.usable(a), "an accepted START opens the session");
    expect(!guard.acceptUpdate(a, 5), "an UPDATE with the START sequence is refused");
    expect(!guard.acceptUpdate(a, 4), "an older sequence is refused");
    expect(guard.acceptUpdate(a, 6), "a newer sequence is accepted");
    expect(!guard.acceptUpdate(a, 6), "the same sequence again is refused");
    expect(!guard.acceptUpdate(b, 7), "an UPDATE of another session is refused");
    expect(guard.acceptUpdate(a, 7), "a refused UPDATE of another session does not move the sequence");
    guard.close();
    expect(!guard.open() && !guard.usable(a), "a closed session id cannot be used again");
    expect(!guard.acceptUpdate(a, 8), "no UPDATE after close");
    expect(guard.usable(b), "another id stays usable");
    guard.close();
    expect(guard.usable(b), "closing without an open session closes nothing");
}

// START가 거부되면 그 ID는 끝난 ID가 된다.
void refusedStart() {
    ManualSessionGuard guard;
    const string a = sessionId(3);
    guard.onStart(a, 1, false);
    expect(!guard.open() && !guard.usable(a), "a refused START id cannot be used again");
}

// STOP: START보다 먼저 와도 그 ID를 막고, 열린 세션의 STOP이면 true(노드가 출력을 멈추고 세션을 닫는다).
void stopRules() {
    ManualSessionGuard guard;
    const string early = sessionId(4), active = sessionId(5);
    expect(!guard.stop(early), "a STOP before START is not the open session");
    expect(!guard.usable(early), "a later START of a stopped id is refused");
    guard.onStart(active, 1, true);
    expect(!guard.stop(early), "a STOP of another id does not stop the open session");
    expect(guard.stop(active), "a STOP of the open session reports it");
    // 노드는 START/UPDATE 전에 usable()을 먼저 보므로, 멈춘 세션의 명령은 여기서 막힌다.
    expect(!guard.usable(active), "the stopped session takes no more commands");
    expect(guard.open(), "the session stays open until the node closes it");
    guard.close();
    expect(!guard.open(), "closed by the node");
}

// 끝난 ID는 4096개까지 기억한다. 그 뒤에는 모든 세션을 거부한다(재시작 필요).
void closedLimit() {
    ManualSessionGuard guard;
    for (unsigned i = 0; i < ManualSessionGuard::kMaxClosedSessions - 1; ++i) guard.stop(sessionId(100000 + i));
    expect(guard.usable(sessionId(7)), "4095 closed ids still leave room for a new session");
    guard.stop(sessionId(200000));
    expect(!guard.usable(sessionId(7)), "4096 closed ids refuse every new session");
    expect(!guard.stop(sessionId(7)) && !guard.usable(sessionId(8)), "a STOP beyond the limit keeps refusing");
}

// 운용자 heartbeat: 명령이 보내진 시각을 steady로 옮겨 기록하고, 2 s보다 오래되면 만료.
void heartbeat() {
    ManualSessionGuard guard;
    expect(!guard.heartbeatExpired(1.0) && guard.heartbeatExpired(2.5), "before any refresh the heartbeat counts from 0");
    guard.refreshHeartbeat(10.0, 100.0, 99.5);  // 0.5 s 전에 보낸 명령 -> steady 9.5
    expect(!guard.heartbeatExpired(11.4), "1.9 s after the command is not expired");
    expect(guard.heartbeatExpired(11.6), "2.1 s after the command is expired");
    guard.refreshHeartbeat(20.0, 100.0, 100.04);  // 미래 stamp는 지금으로 본다
    expect(!guard.heartbeatExpired(21.9) && guard.heartbeatExpired(22.1), "a future stamp counts from now");
}
}  // namespace

int main() {
    idFormat();
    freshness();
    startUpdateClose();
    refusedStart();
    stopRules();
    closedLimit();
    heartbeat();
    cout << checks << " manual session guard checks, " << failures << " failures\n";
    return failures == 0 ? 0 : 1;
}
