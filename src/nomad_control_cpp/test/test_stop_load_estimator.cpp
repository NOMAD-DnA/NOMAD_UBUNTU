// 정지 부하 추정(StopLoadEstimator) 단위시험: 유지 전류 근거(고정, 표본 없음, 정착 부하, 포기 뒤 최대), 이동 거리,
// 감속 정지 상태, 같은 주행에서 StopOutput과 같은 결과.
#include "nomad_control_cpp/stop_load_estimator.hpp"
#include "nomad_control_cpp/stop_output.hpp"
#include "test_support.hpp"
#include <cmath>
#include <iostream>
using namespace std;
using namespace nomad;

namespace {
using nomad_test::checks; using nomad_test::failures; using nomad_test::expect;
// 배포 후보 설정: 브레이크 20 A, 핸드브레이크 12.5..30 A, 이득 1.45, 구름 6 A, 여유 8 A.
const StopOutputConfig kLoad{20.0, 30.0, 200.0, 12.5, 1.45, 6.0, 8.0};
// 평지 정속 1000 ERPM, 10 A: 구름 6 A 위 부하 4 A -> 1.45 * 4 + 8 = 13.8 A.
const double kCruiseHold = 1.45 * 4.0 + 8.0;
// 50 Hz 표본으로 seconds 동안 주행한다(노드처럼 tick마다 onDrive 뒤 observeDrive).
template <typename Target>
double drive(Target& target, double t, double seconds, double command, double measured, double iq) {
    const double end = t + seconds;
    for (; t <= end + 1e-9; t += 0.02) { target.onDrive(command); target.observeDrive(t, iq, measured); }
    return t;
}
bool near(double a, double b) { return abs(a - b) < 1e-9; }
}

int main() {
    {
        StopLoadEstimator estimator(kLoad);
        const auto none = estimator.selectHold(true);
        expect(none.basis == HoldBasis::Unknown && none.current_a == 30.0 && !none.load_a,
               "no drive samples: maximum hold (unknown)");
    }
    {
        StopLoadEstimator estimator(kLoad);
        drive(estimator, 0.0, 1.0, 1000.0, 1000.0, 10.0);
        estimator.endDrive();
        const auto fixed = estimator.selectHold(false);
        expect(fixed.basis == HoldBasis::Fixed && fixed.current_a == 30.0 && !fixed.load_a,
               "load sizing off: fixed maximum hold");
    }
    {
        StopLoadEstimator estimator(kLoad);
        drive(estimator, 0.0, 1.0, 1000.0, 1000.0, 10.0);
        expect(abs(estimator.movedErev() - 50.0 / 3.0) < 1e-6, "1 s at 1000 ERPM moves 16.7 electrical revolutions");
        estimator.endDrive();
        const auto load = estimator.selectHold(true);
        expect(load.basis == HoldBasis::Load && near(load.current_a, kCruiseHold) && load.load_a && near(*load.load_a, 4.0),
               "settled cruise: hold sized from the load above rolling");
        expect(estimator.movedErev() == 0.0, "a load hold restarts the distance");

        StopOutput output(kLoad);
        const double t = drive(output, 0.0, 1.0, 1000.0, 1000.0, 10.0);
        const auto command = output.decide({t, true, true, 0.0, false, true});
        expect(command.kind == StopOutputKind::Hold && command.current_a == load.current_a &&
               output.holdBasis() == load.basis && output.holdLoadA() == load.load_a,
               "StopOutput holds with the estimator's current, basis and load");
    }
    {
        StopLoadEstimator estimator(kLoad);
        double t = drive(estimator, 0.0, 1.0, 1000.0, 1000.0, 10.0);
        estimator.endDrive();
        estimator.markEscalated();
        const auto escalated = estimator.selectHold(true);
        expect(escalated.basis == HoldBasis::Escalated && escalated.current_a == 30.0 && !escalated.load_a,
               "a hold given up for reading high: maximum hold until the next drive");
        t = drive(estimator, t, 1.0, 1000.0, 1000.0, 10.0);
        estimator.endDrive();
        const auto again = estimator.selectHold(true);
        expect(again.basis == HoldBasis::Load && near(again.current_a, kCruiseHold), "a new drive record clears the escalation");
    }
    {
        StopLoadEstimator estimator(kLoad);
        estimator.beginStopRamp(0.0);
        expect(!estimator.stopRampActive(), "no stop ramp outside a drive");
        const double t = drive(estimator, 0.0, 0.5, 1000.0, 1000.0, 10.0);
        estimator.beginStopRamp(t);
        expect(estimator.stopRampActive(), "a stop ramp starts inside a drive");
        estimator.cancelStopRamp();
        expect(!estimator.stopRampActive(), "a cancelled stop ramp ends the drive record");
    }
    cout << checks << " checks, " << failures << " failures\n";
    return failures ? 1 : 0;
}
