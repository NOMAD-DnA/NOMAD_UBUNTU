#pragma once
// ROS 없는 단위 시험의 공용 검사 도우미: 실패해도 멈추지 않고 세어 두었다가 main이 종료 코드로 알린다.
#include <iostream>
#include <string>

namespace nomad_test {

// 지금까지 수행한 검사 수와 그중 실패한 수
inline int checks = 0, failures = 0;

// 검사 하나: 거짓이면 실패로 세고 "FAIL: <이름>"을 stderr에 출력한다.
inline void expect(bool ok, const std::string& name) {
    ++checks;
    if (!ok) { ++failures; std::cerr << "FAIL: " << name << '\n'; }
}

}  // namespace nomad_test
