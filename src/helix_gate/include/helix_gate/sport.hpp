// Twist to Unitree sport request. Only two requests exist here: Move and StopMove.
// Damp lets the legs go and the robot falls. It has no name here, and tests check that it is never sent.
#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

namespace helix_gate {

enum class SportApi : int64_t { StopMove = 1003, Move = 1008 };
constexpr bool sport_allowed(int64_t id) {
  return id == static_cast<int64_t>(SportApi::StopMove) || id == static_cast<int64_t>(SportApi::Move);
}

struct SportRequest {
  SportApi api = SportApi::StopMove;
  std::string parameter;
};

// Zero, tiny and non-finite commands all become StopMove.
inline SportRequest to_sport(double vx, double vy, double wz) {
  const auto r = [](double v) { return std::isfinite(v) ? std::round(v * 1e4) : NAN; };
  const double x = r(vx), y = r(vy), z = r(wz);
  if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) || (x == 0 && y == 0 && z == 0)) return {};
  if (std::fabs(x) > 1e8 || std::fabs(y) > 1e8 || std::fabs(z) > 1e8) return {};
  // Digits from integers, so that no locale can turn the decimal point into a comma.
  const auto text = [](double v) {
    const long long n = static_cast<long long>(v), a = n < 0 ? -n : n;
    char b[40];
    std::snprintf(b, sizeof b, "%s%lld.%04lld", n < 0 ? "-" : "", a / 10000, a % 10000);
    return std::string(b);
  };
  return {SportApi::Move, "{\"x\":" + text(x) + ",\"y\":" + text(y) + ",\"z\":" + text(z) + "}"};
}

}  // namespace helix_gate
