// The tilt reference the arm follows, shaped from /board/tilt_cmd (30-500 Hz):
// clamp to max_tilt -> first-order hold (each new command is reached linearly over the measured command
// period, so a 30-60 Hz staircase becomes a ramp instead of a velocity pulse per stair; on the robot those
// pulses faulted wrist_1, C306A3) -> first-order low-pass (smoothing_tau) -> second-order follower with a rate limit
// (max_rate) and an acceleration limit (max_accel) that brakes in time to stop on its target.
// The limits come last so the hard limits hold on the reference itself; the low-pass and the
// acceleration limit make the rate (used as feed-forward) continuous instead of a spike at every 60 Hz
// command, and without an abrupt stop at the end of a ramp, which a lagging arm would overshoot.
// The feed-forward the controller adds is that rate low-passed once more (feedforward_tau): the
// acceleration limit still lets the rate change by max_accel * dt in one step, and on the robot every
// such one-step change (a late command, real-time jitter) made the joints ring audibly.
// That low-pass lags the feed-forward feedforward_tau behind the reference: the arm falls behind while
// the reference speeds up and runs past it while it brakes (~max_accel * feedforward_tau / k_pos, ~0.2 deg,
// on any step). filter_position low-passes the position the controller tracks the same way (target()),
// so position and feed-forward agree again, at feedforward_tau more lag; false: target() = value().
// Optional notches per axis sit between the hold and the low-pass (notch_freq, notch_q), in series: they
// take bands out of the command before the arm sees it. On the robot (2026-12-16 sine sweep, L1) the board's
// tilt_x has a lightly damped mode at ~8 Hz (f_n 8.1-8.2 Hz, zeta ~0.03; forced peak ~13x at 7.5 Hz) with
// the joints at ~1x, and a 10-12 Hz twist; with one 8 Hz notch the board still moved 4-6x the joints over
// all of 6.5-12 Hz (robot A/B). Two notches, 7.5 and 11 Hz at Q 1.5, pass <= 0.34 of 6.5-12 Hz. Off (0) by default until a lab A/B.
#pragma once

#include <array>
#include <vector>

#include <Eigen/Dense>

namespace maze_arm_control
{

struct ReferenceParams
{
  double max_tilt;       // per axis, rad
  double max_rate;       // per axis, rad/s
  double max_accel;      // per axis, rad/s^2
  double smoothing_tau;  // s
  double feedforward_tau;  // s, low-pass on rate() for feedforward(); 0: none
  bool filter_position = false;  // target(): value() low-passed with feedforward_tau too
  // Notch centres per axis (tilt_x, tilt_y), Hz, applied in series; 0 entries are skipped. Unity gain at DC.
  std::array<std::vector<double>, 2> notch_freq{};
  double notch_q = 2.0;  // centre / -3 dB width, all notches; lower: wider, more lag in the ball loop's band
};

class ReferenceShaper
{
public:
  explicit ReferenceShaper(const ReferenceParams & params);

  // Start (or restart) from the measured tilt, at rest. The command is set to it too.
  void reset(const Eigen::Vector2d & measured);
  // A new command; non-finite values are ignored (returns false), others are clamped. A repeat of the
  // current command changes nothing (it carries no timing: the hold measures the period between changes).
  bool set_command(const Eigen::Vector2d & tilt);
  void step(double dt);

  Eigen::Vector2d value() const {return value_;}
  Eigen::Vector2d rate() const {return rate_;}
  // rate() low-passed (feedforward_tau): what the controller adds to its pose-error term
  Eigen::Vector2d feedforward() const {return feedforward_;}
  // The position the controller tracks: value(), low-passed like feedforward() with filter_position
  // (its rate then equals feedforward()); value() itself without.
  Eigen::Vector2d target() const {return p_.filter_position ? target_ : value_;}
  Eigen::Vector2d command() const {return command_;}
  // The first-order hold's output, which the low-pass follows; the measured command period (0: none yet).
  Eigen::Vector2d held() const {return held_;}
  double command_period() const {return period_;}

  // Commands farther apart than this are separate steps, not samples of one signal: they don't update
  // the period. Half the watchdog's 0.2 s command timeout.
  static constexpr double kMaxCommandPeriod = 0.1;  // s
  // Near the filtered command the correction toward it is at most |error| / kCorrectionTau: the
  // square-root stop law alone is dead-beat there and switches by up to max_accel * dt each step.
  static constexpr double kCorrectionTau = 0.02;  // s
  // Low-pass on the filtered command's rate: dt jitter makes its difference quotient jump.
  static constexpr double kCommandRateTau = 0.006;  // s
  // 'Land on target' (end exactly on the command) only while the filtered command moves slower than
  // this: while tracking a moving command it set the rate to ~error / dt, ~0, for one step.
  static constexpr double kStillRate = 1e-4;  // rad/s

private:
  ReferenceParams p_;
  Eigen::Vector2d command_ = Eigen::Vector2d::Zero();
  // first-order hold: from ramp_from_ (at ramp_start_) to command_ over period_
  Eigen::Vector2d ramp_from_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d held_ = Eigen::Vector2d::Zero();
  // notch states (trapezoidal state-variable filters, stable for any dt): two integrators per notch
  std::array<std::vector<double>, 2> notch_ic1_{}, notch_ic2_{};
  double time_ = 0.0, ramp_start_ = 0.0, last_change_ = -1.0, period_ = 0.0;
  Eigen::Vector2d filtered_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d filtered_rate_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d value_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d rate_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d command_rate_ = Eigen::Vector2d::Zero();  // filtered_'s rate, low-passed
  Eigen::Vector2d feedforward_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d target_ = Eigen::Vector2d::Zero();
};

}  // namespace maze_arm_control
