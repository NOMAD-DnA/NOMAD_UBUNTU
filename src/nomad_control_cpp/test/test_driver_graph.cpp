// VESC 드라이버 graph 검사(driver_graph.hpp)를 ROS 없이 확인한다: 혼자 쓸 수 있는 조건, 경쟁 publisher,
// 브레이크·핸드브레이크 토픽, 대기 사유 문구, 0.1 s 결과 재사용과 시작 요청의 새 검사.
#include "nomad_control_cpp/driver_graph.hpp"
#include "test_support.hpp"
#include <iostream>
#include <string>
using namespace std;
using namespace nomad;

namespace {
using nomad_test::checks; using nomad_test::failures; using nomad_test::expect;

// 드라이버 하나와 이 노드만 있는 graph(브레이크·핸드브레이크 토픽도 정상)
DriverGraphCounts healthy() {
    DriverGraphCounts n;
    n.telemetry_publishers = 1; n.speed_subscribers = 1; n.current_subscribers = 1; n.servo_subscribers = 1;
    n.speed_publishers = 1; n.current_publishers = 1; n.servo_publishers = 1; n.other_publishers = 0;
    n.brake_publishers = 1; n.brake_subscribers = 1; n.handbrake_publishers = 1; n.handbrake_subscribers = 1;
    return n;
}

// 세는 함수: 부른 횟수를 센다.
struct Counter {
    DriverGraphCounts counts = healthy();
    int calls = 0;
    bool ready(DriverGraph& graph, double steady, bool force_refresh) {
        return graph.ready(steady, force_refresh, [this] { ++calls; return counts; });
    }
};

// 브레이크·핸드브레이크 출력이 없을 때: 명령·텔레메트리 토픽만 본다.
void withoutStopTopics() {
    DriverGraph graph;
    expect(graph.counts().telemetry_publishers == 0 && !graph.competing(), "before the first check all counts are 0");
    Counter c;
    expect(c.ready(graph, 1.0, true), "one driver and this node: ready");
    c.counts.brake_publishers = 2; c.counts.handbrake_subscribers = 0;
    expect(c.ready(graph, 2.0, true) && graph.counts().brake_publishers == 0 && !graph.competing(),
           "brake/handbrake counts are not used without those outputs");
    c.counts = healthy(); c.counts.speed_publishers = 2;
    expect(!c.ready(graph, 3.0, true) && graph.competing(), "a second speed publisher competes");
    c.counts = healthy(); c.counts.telemetry_publishers = 2;
    expect(!c.ready(graph, 4.0, true) && graph.competing(), "a second telemetry publisher competes");
    c.counts = healthy(); c.counts.other_publishers = 1;
    expect(!c.ready(graph, 5.0, true) && graph.competing(), "a duty/position publisher competes");
    c.counts = healthy(); c.counts.servo_subscribers = 0;
    expect(!c.ready(graph, 6.0, true) && !graph.competing(), "no servo subscriber: not ready, not competing");
    c.counts = healthy(); c.counts.telemetry_publishers = 0;
    expect(!c.ready(graph, 7.0, true) && !graph.competing(), "no telemetry: not ready");
    expect(graph.waitReason() == "driver endpoints unavailable; waiting", "wait reason without stop outputs");
}

// 브레이크·핸드브레이크 출력이 있을 때: 그 토픽도 publisher 1개·subscriber 1개 이상이어야 한다.
void withStopTopics() {
    DriverGraph graph;
    graph.setStopTopics(true, true);
    Counter c;
    expect(c.ready(graph, 1.0, true) && graph.counts().handbrake_subscribers == 1, "driver with brake and handbrake: ready");
    c.counts.handbrake_subscribers = 0;
    expect(!c.ready(graph, 2.0, true) && !graph.competing(), "no handbrake subscriber: not ready");
    expect(graph.waitReason() == "VESC handbrake topic has no subscriber (patched vesc_driver required); waiting",
           "unpatched driver named in the wait reason");
    c.counts = healthy(); c.counts.brake_subscribers = 0;
    expect(!c.ready(graph, 3.0, true), "no brake subscriber: not ready");
    expect(graph.waitReason() == "VESC brake topic has no subscriber; waiting", "missing brake subscriber named");
    c.counts = healthy(); c.counts.brake_subscribers = 0; c.counts.handbrake_subscribers = 0;
    c.ready(graph, 4.0, true);
    expect(graph.waitReason() == "VESC handbrake topic has no subscriber (patched vesc_driver required); waiting",
           "the handbrake reason comes first");
    c.counts.speed_subscribers = 0;
    c.ready(graph, 5.0, true);
    expect(graph.waitReason() == "driver endpoints unavailable; waiting", "a stopped driver: endpoints unavailable");
    c.counts = healthy(); c.counts.handbrake_publishers = 2;
    expect(!c.ready(graph, 6.0, true) && graph.competing(), "a second handbrake publisher competes");
    c.counts = healthy(); c.counts.brake_publishers = 2;
    expect(!c.ready(graph, 7.0, true) && graph.competing(), "a second brake publisher competes");
}

// 제어 주기(force_refresh=false)는 0.1 s 안의 결과를 다시 쓰고, 시작 요청(true)은 항상 새로 센다.
void caching() {
    DriverGraph graph;
    Counter c;
    expect(c.ready(graph, 10.0, false) && c.calls == 1, "the first check counts even without force");
    c.counts.speed_publishers = 2;
    expect(c.ready(graph, 10.05, false) && c.calls == 1, "within 0.1 s the cached result is reused");
    expect(!c.ready(graph, 10.15, false) && c.calls == 2, "after 0.1 s the graph is counted again");
    c.counts = healthy();
    expect(c.ready(graph, 10.16, true) && c.calls == 3, "a start request always counts again");
    expect(c.ready(graph, 10.0, false) && c.calls == 4, "a steady clock that went back counts again");
    c.counts.servo_subscribers = 0;
    expect(c.ready(graph, 10.05, false) && c.calls == 4, "the cache window restarts at each count");
}
}  // namespace

int main() {
    withoutStopTopics();
    withStopTopics();
    caching();
    cout << checks << " driver graph checks, " << failures << " failures\n";
    return failures == 0 ? 0 : 1;
}
