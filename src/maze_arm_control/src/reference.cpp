#include "maze_arm_control/reference.hpp"

#include <algorithm>
#include <cmath>

namespace maze_arm_control
{

ReferenceShaper::ReferenceShaper(const ReferenceParams & params)
: p_(params)
{
  for (int i = 0; i < 2; ++i) {
    notch_ic1_[i].assign(p_.notch_freq[i].size(), 0.0);
    notch_ic2_[i].assign(p_.notch_freq[i].size(), 0.0);
  }
}

void ReferenceShaper::reset(const Eigen::Vector2d & measured)
{
  // the arm may sit past max_tilt (a droop, an overshoot); the reference starts inside the limit
  command_ = ramp_from_ = held_ = filtered_ = value_ = target_ = measured.cwiseMax(-p_.max_tilt).cwiseMin(p_.max_tilt);
  ramp_start_ = time_;
  last_change_ = -1.0;  // the next command starts no period; period_ (the publisher's rate) is kept
  for (int i = 0; i < 2; ++i) {  // at rest on the measured tilt: every notch passes it unchanged
    std::fill(notch_ic1_[i].begin(), notch_ic1_[i].end(), 0.0);
    std::fill(notch_ic2_[i].begin(), notch_ic2_[i].end(), value_[i]);
  }
  rate_.setZero();
  filtered_rate_.setZero();
  command_rate_.setZero();
  feedforward_.setZero();
}

bool ReferenceShaper::set_command(const Eigen::Vector2d & tilt)
{
  if (!tilt.allFinite()) {
    return false;
  }
  const Eigen::Vector2d clamped = tilt.cwiseMax(-p_.max_tilt).cwiseMin(p_.max_tilt);
  if (clamped == command_) {
    return true;
  }
  if (last_change_ >= 0.0) {
    const double interval = time_ - last_change_;
    if (interval > 0.0 && interval <= kMaxCommandPeriod) {
      // a light average: a late or early message moves the ramp's length only halfway
      period_ = period_ > 0.0 ? 0.5 * (period_ + interval) : interval;
    }
  }
  last_change_ = time_;
  ramp_from_ = held_;  // from where the hold is now: no jump when a command comes early
  ramp_start_ = time_;
  command_ = clamped;
  return true;
}

void ReferenceShaper::step(double dt)
{
  if (!(dt > 0.0)) {
    return;
  }
  time_ += dt;
  // first-order hold: reach the latest command one command period after it came, then hold it (also
  // when commands stop: the watchdog handles that). Before a period is known, a command is a step.
  const double s = period_ > 0.0 ? std::min((time_ - ramp_start_) / period_, 1.0) : 1.0;
  held_ = ramp_from_ + s * (command_ - ramp_from_);

  // notches in series (state-variable filter, trapezoidal integration with the centre prewarped): out = in - band
  Eigen::Vector2d notched = held_;
  const double k = 1.0 / p_.notch_q;
  for (int i = 0; i < 2; ++i) {
    for (size_t j = 0; j < p_.notch_freq[i].size(); ++j) {
      const double f = p_.notch_freq[i][j];
      if (!(f > 0.0) || M_PI * f * dt >= 0.5 * M_PI) {
        continue;
      }
      double & ic1 = notch_ic1_[i][j];
      double & ic2 = notch_ic2_[i][j];
      const double g = std::tan(M_PI * f * dt);
      const double a1 = 1.0 / (1.0 + g * (g + k)), a2 = g * a1, a3 = g * a2;
      const double v3 = notched[i] - ic2;
      const double v1 = a1 * ic1 + a2 * v3;  // band-pass
      const double v2 = ic2 + a2 * ic1 + a3 * v3;  // low-pass
      ic1 = 2.0 * v1 - ic1;
      ic2 = 2.0 * v2 - ic2;
      notched[i] -= k * v1;
    }
  }

  const double alpha = p_.smoothing_tau > 0.0 ? 1.0 - std::exp(-dt / p_.smoothing_tau) : 1.0;
  const Eigen::Vector2d previous = filtered_;
  filtered_ += alpha * (notched - filtered_);
  const double beta = 1.0 - std::exp(-dt / kCommandRateTau);
  command_rate_ += beta * ((filtered_ - previous) / dt - command_rate_);
  filtered_rate_ = command_rate_.cwiseMax(-p_.max_rate).cwiseMin(p_.max_rate);

  const double a = p_.max_accel, dv = a * dt;
  // the fastest speed that still stops within distance d: this step at v, then braking at a
  // (v dt + v^2 / 2a <= d)
  const auto stop_speed = [a, dt](double d) {return a * (std::sqrt(dt * dt + 2.0 * d / a) - dt);};
  for (int i = 0; i < 2; ++i) {
    // follow the filtered command's rate, plus the fastest approach that can still brake to a stop on it
    const double e = filtered_[i] - value_[i];
    // (near e = 0 proportional, |e| / kCorrectionTau: the stop law alone switches by dv per step there)
    const double correction = std::min(stop_speed(std::abs(e)), std::abs(e) / kCorrectionTau);
    double v_des = filtered_rate_[i] + std::copysign(correction, e);
    // never faster toward the command itself than allows stopping on it: the filtered command
    // brakes harder (tau) than max_accel can follow
    const double e_cmd = command_[i] - value_[i];
    const double v_stop = stop_speed(std::abs(e_cmd));
    v_des = e_cmd >= 0.0 ? std::min(v_des, v_stop) : std::max(v_des, -v_stop);
    double v = std::clamp(v_des, rate_[i] - dv, rate_[i] + dv);
    v = std::clamp(v, -p_.max_rate, p_.max_rate);
    // last step onto a still target: land on it rather than step over (when the acceleration allows).
    // Not while the command moves: there it replaced the rate with ~e / dt, ~0, for one step.
    if (std::abs(filtered_rate_[i]) <= kStillRate && std::abs(e) < std::abs(v) * dt &&
      std::abs(e / dt - rate_[i]) <= dv)
    {
      v = e / dt;
    }
    double next = std::clamp(value_[i] + v * dt, -p_.max_tilt, p_.max_tilt);
    rate_[i] = (next - value_[i]) / dt;
    value_[i] = next;
  }
  const double gamma = p_.feedforward_tau > 0.0 ? 1.0 - std::exp(-dt / p_.feedforward_tau) : 1.0;
  feedforward_ += gamma * (rate_ - feedforward_);
  // the same filter on the position: its difference quotient follows the same recursion as feedforward_
  target_ += gamma * (value_ - target_);
}

}  // namespace maze_arm_control
