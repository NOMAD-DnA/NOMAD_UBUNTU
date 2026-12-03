#pragma once
// VESC 드라이버 graph 검사: 드라이버 토픽의 publisher/subscriber 수로 이 노드가 모터를 혼자 쓸 수 있는지 본다.
// - 텔레메트리 publisher 1개, 속도·전류·서보 명령 publisher 각 1개(이 노드)와 subscriber 1개 이상, 다른 명령 토픽
//   (duty, position, 쓰지 않는 brake/handbrake) publisher 0개. 브레이크·핸드브레이크 출력을 쓰면 그 토픽도
//   publisher 1개·subscriber 1개 이상. publisher가 둘 이상이면 경쟁(competing)이다.
// - 시작 요청은 항상 새로 센다. 50Hz 제어 중에는 마지막으로 센 지 0.1 s 안이면 그 결과를 다시 쓴다.
// 세는 일은 노드가 count 함수로 넘기므로 ROS 없이 단위 시험(test_driver_graph.cpp)으로 확인한다.
#include <cstddef>
#include <optional>
#include <string>

namespace nomad {

// 한 번 센 드라이버 토픽별 publisher/subscriber 수
struct DriverGraphCounts {
    std::size_t telemetry_publishers = 0, speed_subscribers = 0, current_subscribers = 0, servo_subscribers = 0;
    std::size_t speed_publishers = 0, current_publishers = 0, servo_publishers = 0, other_publishers = 0;
    std::size_t brake_publishers = 0, brake_subscribers = 0, handbrake_publishers = 0, handbrake_subscribers = 0;
};

class DriverGraph {
public:
    static constexpr double kCacheS = 0.1;  // 제어 주기에서 결과를 다시 쓰는 최대 시간

    // 이 노드가 브레이크·핸드브레이크 토픽에 출력하는지(생성자에서 한 번).
    void setStopTopics(bool brake, bool handbrake) { brake_ = brake; handbrake_ = handbrake; }

    // 드라이버를 혼자 쓸 수 있는지. force_refresh가 거짓이면 0.1 s 안의 결과를 다시 쓰고, 아니면 count()로 새로 센다.
    // count()는 DriverGraphCounts를 돌려준다. 브레이크·핸드브레이크를 쓰지 않으면 그 수는 쓰지 않고 0으로 둔다.
    template <class Count>
    bool ready(double steady_now, bool force_refresh, Count count) {
        if (!force_refresh && last_check_at_ && steady_now - *last_check_at_ >= 0.0 &&
            steady_now - *last_check_at_ < kCacheS) return cached_ready_;
        last_check_at_ = steady_now;
        const DriverGraphCounts n = count();
        const auto& c = counts_;
        counts_.telemetry_publishers = n.telemetry_publishers;
        counts_.speed_subscribers = n.speed_subscribers;
        counts_.current_subscribers = n.current_subscribers;
        counts_.servo_subscribers = n.servo_subscribers;
        counts_.speed_publishers = n.speed_publishers;
        counts_.current_publishers = n.current_publishers;
        counts_.servo_publishers = n.servo_publishers;
        counts_.other_publishers = n.other_publishers;
        competing_ = c.telemetry_publishers > 1 || c.speed_publishers > 1 ||
            c.current_publishers > 1 || c.servo_publishers > 1 || c.other_publishers > 0;
        bool brake_ready = true;
        if (brake_) {
            counts_.brake_publishers = n.brake_publishers;
            counts_.brake_subscribers = n.brake_subscribers;
            if (c.brake_publishers > 1) competing_ = true;
            brake_ready = c.brake_publishers == 1 && c.brake_subscribers > 0;
        }
        if (handbrake_) {
            counts_.handbrake_publishers = n.handbrake_publishers;
            counts_.handbrake_subscribers = n.handbrake_subscribers;
            if (c.handbrake_publishers > 1) competing_ = true;
            brake_ready = brake_ready && c.handbrake_publishers == 1 && c.handbrake_subscribers > 0;
        }
        cached_ready_ = brake_ready && !competing_ && c.telemetry_publishers == 1 &&
            c.speed_subscribers > 0 && c.current_subscribers > 0 && c.servo_subscribers > 0 &&
            c.speed_publishers == 1 && c.current_publishers == 1 && c.servo_publishers == 1;
        return cached_ready_;
    }

    // 마지막으로 센 수(처음 세기 전에는 모두 0)
    const DriverGraphCounts& counts() const { return counts_; }
    // 마지막으로 셌을 때 경쟁 publisher가 있었는지
    bool competing() const { return competing_; }

    // 드라이버를 기다리는 사유. 정지 출력에는 패치된 vesc_driver(핸드브레이크 토픽)가 필요하므로 그 경우를 따로 말한다.
    // 드라이버의 나머지가 보일 때만: 드라이버가 멈추면 구독이 한꺼번에 사라진다.
    std::string waitReason() const {
        const auto& c = counts_;
        const bool driver_seen = c.telemetry_publishers > 0 && c.speed_subscribers > 0 && c.current_subscribers > 0;
        if (driver_seen && handbrake_ && c.handbrake_subscribers == 0)
            return "VESC handbrake topic has no subscriber (patched vesc_driver required); waiting";
        if (driver_seen && brake_ && c.brake_subscribers == 0) return "VESC brake topic has no subscriber; waiting";
        return "driver endpoints unavailable; waiting";
    }

private:
    bool brake_ = false, handbrake_ = false;  // 이 노드의 브레이크·핸드브레이크 출력 여부
    DriverGraphCounts counts_;                // 마지막으로 센 수
    bool competing_ = false;                  // 마지막으로 셌을 때 경쟁 publisher 있음
    std::optional<double> last_check_at_;     // 마지막으로 센 steady 시각
    bool cached_ready_ = false;               // 마지막 판단 결과
};

} // namespace nomad
