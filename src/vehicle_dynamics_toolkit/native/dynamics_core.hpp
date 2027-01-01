#pragma once
// Canonical native plant shared by ROS2, standalone replay and the FMU.
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <vector>

namespace vehicle_dynamics {
constexpr double gravity = 9.8;
constexpr double pi = 3.14159265358979323846;
struct Parameters {
  double mass = 1500, max_torque = 250, cd = 0.30, area = 2.2;
  double rolling_coeff = 0.015, wheel_radius = 0.32, final_drive = 4.06;
  double efficiency = 0.90, wheelbase = 2.65, a = 1.2;
  double cf = 80000, cr = 70000, idle_rpm = 800, max_rpm = 6200;
  std::vector<double> gears{3.55, 2.11, 1.42, 1.00, 0.78};
};
struct State {
  double t = 0, vx = 0, ax = 0, vy = 0, ay = 0, yaw_rate = 0;
  double heading = 0, position_x = 0, position_y = 0;
  int gear = 0;
  double engine_rpm = 0, engine_torque = 0;
};
class Model {
 public:
  explicit Model(Parameters parameters = Parameters{}, double initial_vx = 0, double initial_time = 0)
      : p_(parameters) {
    for (double value : {p_.mass, p_.max_torque, p_.wheel_radius, p_.final_drive,
                         p_.efficiency, p_.wheelbase, p_.a, p_.cf, p_.cr,
                         p_.idle_rpm, p_.max_rpm}) {
      if (!std::isfinite(value) || value <= 0) throw std::invalid_argument("positive finite parameters required");
    }
    if (p_.a >= p_.wheelbase || p_.efficiency > 1 || p_.idle_rpm >= p_.max_rpm || p_.gears.empty())
      throw std::invalid_argument("invalid vehicle geometry or powertrain");
    for (double value : {p_.cd, p_.area, p_.rolling_coeff, initial_vx})
      if (!std::isfinite(value) || value < 0) throw std::invalid_argument("non-negative parameters required");
    for (double gear : p_.gears)
      if (!std::isfinite(gear) || gear <= 0) throw std::invalid_argument("invalid gear ratio");
    const std::map<int, double> normalized{{800,.30},{1000,.50},{1500,.70},{2000,.86},
      {2500,.93},{3000,.97},{3500,1},{4000,.99},{4500,.95},{5000,.88},{5500,.78},{6000,.67}};
    for (auto [rpm, ratio] : normalized)
      if (rpm >= p_.idle_rpm && rpm <= p_.max_rpm) curve_[rpm] = ratio * p_.max_torque;
    for (double endpoint : {p_.idle_rpm, p_.max_rpm}) {
      auto closest = normalized.begin();
      for (auto it = normalized.begin(); it != normalized.end(); ++it)
        if (std::abs(it->first - endpoint) < std::abs(closest->first - endpoint)) closest = it;
      curve_[endpoint] = closest->second * p_.max_torque;
    }
    if (!std::isfinite(initial_time) || initial_time < 0) throw std::invalid_argument("invalid initial time");
    s_.vx = initial_vx;
    s_.t = initial_time;
  }
  const State& state() const { return s_; }
  const State& step(double dt, double throttle, double brake, double steer) {
    for (double value : {dt, throttle, brake, steer})
      if (!std::isfinite(value)) throw std::invalid_argument("finite controls required");
    if (dt <= 0 || dt > .1) throw std::invalid_argument("0 < dt <= 0.1 required");
    throttle = std::clamp(throttle, 0.0, 1.0);
    brake = std::clamp(brake, 0.0, 1.0);
    steer = std::clamp(steer, -.7, .7);
    const double old_vx = s_.vx, old_vy = s_.vy;
    const int gear = s_.vx > 0 ? select_gear(s_.vx) : (throttle > 0 ? 1 : 0);
    const double ratio = gear ? p_.gears[gear - 1] * p_.final_drive : 0;
    const double rpm = s_.vx * ratio * 60 / (2 * pi * p_.wheel_radius);
    const double drive = throttle * torque(rpm) * ratio * p_.efficiency / p_.wheel_radius;
    // Round each force before summing as in Python. Fusing a product into
    // the sum can flip the stop gear even without fast-math.
    const volatile double rolling = p_.rolling_coeff * p_.mass * gravity;
    const volatile double aero = .5 * 1.225 * p_.cd * p_.area * (s_.vx * s_.vx);
    const double resistance = rolling + aero;
    const volatile double brake_force = brake * p_.mass * gravity * .8;
    double ax = (drive - resistance - brake_force) / p_.mass;
    if (s_.vx == 0) ax = std::max(0.0, ax);
    const double moving_time = ax < 0 ? std::min(dt, -s_.vx / ax) : dt;
    const double distance = std::max(0.0, s_.vx * moving_time + .5 * ax * moving_time * moving_time);
    const double dv = ax * dt;
    s_.vx = std::max(0.0, old_vx + dv);
    // FastTwoSum plus the product residual, as in DynamicsModel.step.
    const double tail = vx_tail_;
    vx_tail_ = 0;
    if (ax < 0 && old_vx >= -dv) {
      const double low = (dv - (s_.vx - old_vx)) + std::fma(ax, dt, -dv) + tail;
      const double corrected = std::max(0.0, s_.vx + low);
      if (corrected > 0) vx_tail_ = low - (corrected - s_.vx);
      s_.vx = corrected;
    }
    s_.ax = (s_.vx - old_vx) / dt;
    advance_motion(old_vx, moving_time, distance, steer);
    if (s_.vx == 0) {
      s_.ay = -old_vy / dt;
    } else {
      const auto [fyf, fyr] = forces(steer, s_.vx);
      s_.ay = (fyf + fyr) / p_.mass;
    }
    s_.gear = s_.vx > 0 ? select_gear(s_.vx) : (throttle > 0 ? 1 : 0);
    const double raw_rpm = s_.gear ? s_.vx * p_.gears[s_.gear-1] * p_.final_drive * 60
      / (2 * pi * p_.wheel_radius) : 0;
    s_.engine_rpm = s_.gear ? std::clamp(raw_rpm, p_.idle_rpm, p_.max_rpm) : 0;
    s_.engine_torque = throttle * torque(raw_rpm);
    s_.t += dt;
    return s_;
  }
 private:
  Parameters p_;
  State s_;
  double vx_tail_ = 0;
  std::map<double, double> curve_;
  bool over_redline(double rpm) const { return rpm > p_.max_rpm * (1 + 1e-12); }
  int select_gear(double vx) const {
    const auto tallest = std::min_element(p_.gears.begin(), p_.gears.end());
    if (over_redline(vx * (*tallest) * p_.final_drive * 60 / (2 * pi * p_.wheel_radius)))
      return static_cast<int>(tallest - p_.gears.begin()) + 1;
    double best = std::numeric_limits<double>::infinity();
    int selected = 1;
    for (size_t i = 0; i < p_.gears.size(); ++i) {
      const double rpm = vx * p_.gears[i] * p_.final_drive * 60 / (2 * pi * p_.wheel_radius);
      if (rpm < p_.idle_rpm || over_redline(rpm)) continue;
      if (std::abs(rpm - 2000) < best) { best = std::abs(rpm - 2000); selected = static_cast<int>(i) + 1; }
    }
    return selected;
  }
  double torque(double rpm) const {
    if (over_redline(rpm)) return 0;
    auto hi = curve_.lower_bound(rpm);
    if (hi == curve_.begin()) return hi->second;
    if (hi == curve_.end()) return curve_.rbegin()->second;
    auto lo = std::prev(hi);
    return lo->second + (hi->second - lo->second) * (rpm - lo->first) / (hi->first - lo->first);
  }
  void advance_motion(double start, double moving, double distance, double steer) {
    const double loss = std::max(0.0, start - s_.vx);
    // Mirror the speed grid in DynamicsModel._advance_motion.
    const double segments = (steer || s_.vy || s_.yaw_rate) ? std::min(64., loss * 100) : 0.;
    const int count = std::max(1, static_cast<int>(std::ceil(segments)));
    double previous = 0;
    double u = start;
    for (int i = 0; i < count; ++i) {
      const double end = i + 1 == count ? 1. : (i + 1) / segments;
      const double h = moving * (end - previous);
      previous = end;
      const double v = s_.vx + loss * (1. - end);
      const double dx = count == 1 ? distance : .5 * (u + v) * h;
      const double y = s_.vy, r = s_.yaw_rate;
      if (v > 0) integrate_lateral(v, steer, h);
      else s_.vy = s_.yaw_rate = 0;
      double turn = s_.yaw_rate * h;
      if (u > v) turn += .5 * r * ((u - v) / u) * h;
      const double mid = s_.heading + .5 * turn;
      const double dy = .5 * (y + s_.vy) * h;
      s_.position_x += dx * std::cos(mid) - dy * std::sin(mid);
      s_.position_y += dx * std::sin(mid) + dy * std::cos(mid);
      s_.heading += turn;
      u = v;
    }
  }
  void integrate_lateral(double v, double steer, double dt) {
    const double b = p_.wheelbase - p_.a;
    const double iz = p_.mass * p_.a * b;
    double implicit_vy = 0, implicit_r = 0;
    if (v < 1) {
      // Backward Euler in [vy/v, r/v], matching integrate_lateral.
      constexpr int steps = 16;
      const double h = dt / steps;
      const double cross = p_.a * p_.cf - b * p_.cr;
      const double aa = v + h * (p_.cf + p_.cr) / p_.mass;
      const double ab = h * (cross / p_.mass + v * v);
      const double ba = h * cross / iz;
      const double bb = v + h * (p_.a * p_.a * p_.cf + b * b * p_.cr) / iz;
      const double det = aa * bb - ab * ba;
      implicit_vy = s_.vy;
      implicit_r = s_.yaw_rate;
      for (int i = 0; i < steps; ++i) {
        const double y = implicit_vy + h * p_.cf * steer / p_.mass;
        const double z = implicit_r + h * p_.a * p_.cf * steer / iz;
        implicit_vy = v * (bb * y - ab * z) / det;
        implicit_r = v * (aa * z - ba * y) / det;
      }
    }
    if (v > .5) {
      const double rate = (p_.cf + p_.cr) / (p_.mass * v)
        + (p_.a * p_.a * p_.cf + b * b * p_.cr) / (iz * v);
      const int n = std::max(1, static_cast<int>(std::ceil(dt * rate / .2)));
      const double h = dt / n;
      for (int i = 0; i < n; ++i) {
        const auto [fyf, fyr] = forces(steer, v);
        s_.vy += h * ((fyf + fyr) / p_.mass - v * s_.yaw_rate);
        s_.yaw_rate += h * (p_.a * fyf - b * fyr) / iz;
      }
    }
    if (v < 1) {
      const double w = std::max(0., 2 * v - 1);
      s_.vy = implicit_vy + w * (s_.vy - implicit_vy);
      s_.yaw_rate = implicit_r + w * (s_.yaw_rate - implicit_r);
    }
  }
  std::pair<double, double> forces(double steer, double v) const {
    return {-p_.cf * ((s_.vy + p_.a * s_.yaw_rate) / v - steer),
            -p_.cr * ((s_.vy - (p_.wheelbase - p_.a) * s_.yaw_rate) / v)};
  }
};
}  // namespace vehicle_dynamics
