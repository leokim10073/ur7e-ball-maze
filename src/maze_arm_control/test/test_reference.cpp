// The reference shaper: clamp, ignore non-finite, low-pass, hard rate limit.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "maze_arm_control/reference.hpp"
#include "test_support.hpp"

using maze_arm_control::ReferenceShaper;

namespace
{
constexpr double kDt = 0.002;
}

TEST(Reference, ClampsToMaxTilt)
{
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  EXPECT_TRUE(ref.set_command({0.5, -0.5}));
  EXPECT_DOUBLE_EQ(ref.command()[0], 0.087);
  EXPECT_DOUBLE_EQ(ref.command()[1], -0.087);
  for (int i = 0; i < 2000; ++i) {ref.step(kDt);}
  EXPECT_NEAR(ref.value()[0], 0.087, 1e-6);
  EXPECT_NEAR(ref.value()[1], -0.087, 1e-6);
}

TEST(Reference, IgnoresNonFinite)
{
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0.01, 0.02});
  EXPECT_FALSE(ref.set_command({std::nan(""), 0.0}));
  EXPECT_FALSE(ref.set_command({0.0, std::numeric_limits<double>::infinity()}));
  EXPECT_EQ(ref.command(), Eigen::Vector2d(0.01, 0.02));
  ref.step(kDt);
  EXPECT_TRUE(ref.value().allFinite());
}

TEST(Reference, RateNeverExceedsLimit)
{
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  ref.set_command({0.087, -0.087});
  double max_rate = 0.0;
  for (int i = 0; i < 1000; ++i) {
    ref.step(kDt);
    max_rate = std::max(max_rate, ref.rate().cwiseAbs().maxCoeff());
  }
  EXPECT_LE(max_rate, 0.5 + 1e-9);
  EXPECT_GT(max_rate, 0.49);  // a full-range step does hit it
}

TEST(Reference, StartsFromMeasuredTilt)
{
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0.03, -0.02});
  ref.step(kDt);
  EXPECT_NEAR(ref.value()[0], 0.03, 1e-12);
  EXPECT_NEAR(ref.value()[1], -0.02, 1e-12);
  EXPECT_EQ(ref.rate(), Eigen::Vector2d::Zero());
}

TEST(Reference, SmoothsSixtyHertzStaircase)
{
  // A 0.5 Hz, 5 deg sine sent at 60 Hz (zero-order hold): unfiltered, the rate would jump by
  // ~(step/dt) every 1/60 s. Filtered, consecutive rates differ by a small amount.
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  const double amp = 5.0 * M_PI / 180.0;
  double max_jump = 0.0;
  Eigen::Vector2d prev_rate = Eigen::Vector2d::Zero();
  for (int k = 0; k < 2000; ++k) {
    const double t = k * kDt;
    ref.set_command({amp * std::sin(M_PI * std::floor(t * 60.0) / 60.0), 0.0});
    ref.step(kDt);
    if (k > 0) {max_jump = std::max(max_jump, (ref.rate() - prev_rate).cwiseAbs().maxCoeff());}
    prev_rate = ref.rate();
  }
  // one 60 Hz step of this sine is at most amp*pi/60 = 4.6 mrad. Unfiltered the rate would jump
  // by step/dt = 2.3 rad/s (to the 0.5 rad/s limit); through the low-pass by step*(1-exp(-dt/tau))/dt,
  // 0.29 rad/s at tau = 15 ms
  EXPECT_LT(max_jump, 0.3);
}

TEST(Reference, AccelerationLimitedAndNoOvershoot)
{
  // A full-range step: the reference's rate ramps up and down at most max_accel (trapezoid), and it
  // stops at the clamped command without passing it (the arm lags the rate; an abrupt stop overshoots)
  const auto p = test_support::reference_params();
  ReferenceShaper ref(p);
  ref.reset({0, 0});
  ref.set_command({0.2, -0.04});
  Eigen::Vector2d prev_rate = Eigen::Vector2d::Zero();
  double max_acc = 0.0, max_x = 0.0, min_y = 0.0;
  for (int i = 0; i < 1000; ++i) {
    ref.step(kDt);
    max_acc = std::max(max_acc, ((ref.rate() - prev_rate) / kDt).cwiseAbs().maxCoeff());
    prev_rate = ref.rate();
    max_x = std::max(max_x, ref.value()[0]);
    min_y = std::min(min_y, ref.value()[1]);
  }
  EXPECT_LE(max_acc, p.max_accel * (1 + 1e-9));
  EXPECT_LE(max_x, 0.087 + 1e-12);
  EXPECT_GE(min_y, -0.04 - 1e-5);
  EXPECT_NEAR(ref.value()[0], 0.087, 1e-6);
  EXPECT_NEAR(ref.value()[1], -0.04, 1e-6);
}

TEST(Reference, FollowsARampWithLittleLag)
{
  // the ball controller's own rate limit (0.3 rad/s) as a 60 Hz ramp
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({-0.08, 0});
  double max_lag = 0.0;
  for (int k = 0; k < 250; ++k) {
    const double t = k * kDt;
    const double cmd = -0.08 + 0.3 * (std::floor(t * 60.0) / 60.0);
    ref.set_command({cmd, 0.0});
    ref.step(kDt);
    if (t > 0.2) {max_lag = std::max(max_lag, std::abs(cmd - ref.value()[0]));}
  }
  // behind the held command by no more than the low-pass delay plus one 60 Hz period at that rate:
  // the acceleration limit adds no lag of its own once the ramp is under way
  const double tau = test_support::reference_params().smoothing_tau;
  EXPECT_LT(max_lag, 0.3 * (tau + 1.0 / 60.0) + 5e-4);
}

TEST(Reference, ResetOutsideTheLimitStartsInsideIt)
{
  // the arm can sit past max_tilt (a droop, an overshoot): the reference must not start there and then
  // jump back inside at more than max_rate
  const auto p = test_support::reference_params();
  ReferenceShaper ref(p);
  ref.reset({0.087 + 0.0105, -0.2});
  EXPECT_LE(ref.value().cwiseAbs().maxCoeff(), p.max_tilt);
  for (int i = 0; i < 200; ++i) {
    ref.step(kDt);
    EXPECT_LE(ref.rate().cwiseAbs().maxCoeff(), p.max_rate + 1e-9) << i;
  }
}

namespace
{
// RMS of x's content between f_lo and f_hi (Hz), x sampled every kDt: a direct DFT over the band.
double band_rms(const std::vector<double> & x, double f_lo, double f_hi)
{
  const double n = static_cast<double>(x.size()), df = 1.0 / (n * kDt);
  double power = 0.0;
  for (int b = static_cast<int>(std::ceil(f_lo / df)); b * df <= f_hi; ++b) {
    double re = 0.0, im = 0.0;
    for (size_t k = 0; k < x.size(); ++k) {
      const double ph = 2.0 * M_PI * b * static_cast<double>(k) / n;
      re += x[k] * std::cos(ph);
      im -= x[k] * std::sin(ph);
    }
    power += 2.0 * (re * re + im * im) / (n * n);  // one-sided: the bin's share of the mean square
  }
  return std::sqrt(power);
}

struct SineRun
{
  double ripple_lo;   // 25-35 Hz rate RMS, rad/s
  double ripple_hi;   // 50-70 Hz rate RMS, rad/s
  double max_error;   // reference vs the true sine, rad
};

// tilt_probe's 3 deg, 0.5 Hz sine on x, published at rate_hz (zero-order hold between messages) into
// the 500 Hz loop. Measured over 1-5 s.
SineRun run_sine(double rate_hz)
{
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  const double amp = 3.0 * M_PI / 180.0;
  std::vector<double> rate;
  double max_error = 0.0, next_msg = 0.0;
  for (int k = 0; k < 2500; ++k) {  // to 5 s: the window holds two whole periods of the sine (no leakage)
    const double t = k * kDt;
    if (t + 1e-9 >= next_msg) {
      ref.set_command({amp * std::sin(M_PI * t), 0.0});
      next_msg += 1.0 / rate_hz;
    }
    ref.step(kDt);
    if (k >= 500) {
      rate.push_back(ref.rate()[0]);
      max_error = std::max(max_error, std::abs(ref.value()[0] - amp * std::sin(M_PI * (t + kDt))));
    }
  }
  return {band_rms(rate, 25.0, 35.0), band_rms(rate, 50.0, 70.0), max_error};
}
}  // namespace

TEST(Reference, LowRateCommandsGiveNoRateRipple)
{
  // At 30 or 60 Hz the command is a staircase; chased stair by stair it became a velocity pulse every
  // message (on the robot, 60 Hz: wrist_1 shook and faulted, C306A3). With the first-order hold the
  // rate's content at the command rate is about what a 500 Hz command gives.
  const SineRun fast = run_sine(500.0), r60 = run_sine(60.0), r30 = run_sine(30.0);
  RecordProperty("ripple_500", std::to_string(fast.ripple_hi));
  std::printf("rate ripple, rad/s RMS  25-35 Hz / 50-70 Hz; max error, deg\n"
    "  500 Hz: %.5f / %.5f; %.3f\n   60 Hz: %.5f / %.5f; %.3f\n   30 Hz: %.5f / %.5f; %.3f\n",
    fast.ripple_lo, fast.ripple_hi, fast.max_error * 180 / M_PI, r60.ripple_lo, r60.ripple_hi,
    r60.max_error * 180 / M_PI, r30.ripple_lo, r30.ripple_hi, r30.max_error * 180 / M_PI);
  // before the hold, rad/s at the command rate: 0.0148 (60 Hz), 0.034 (30 Hz); 0 at 500 Hz. After:
  // 0.0017 and 0.0014, what is left being the 2 ms loop's jitter on the 60 Hz message times
  EXPECT_LT(r60.ripple_hi, fast.ripple_hi + 0.0025);
  EXPECT_LT(r30.ripple_lo, fast.ripple_lo + 0.0025);
  EXPECT_LT(r30.ripple_hi, fast.ripple_hi + 0.0025);
  // the hold lags one command period: 3 deg at 0.5 Hz moves up to 0.16 deg in 1/60 s, 0.31 in 1/30 s
  // (before: 0.23 and 0.37 deg, 0.15 at 500 Hz, the low-pass's lag)
  EXPECT_LT(r60.max_error, fast.max_error + 0.16 * M_PI / 180.0);
  EXPECT_LT(r30.max_error, fast.max_error + 0.31 * M_PI / 180.0);
}

TEST(Reference, HoldsWhenCommandsStop)
{
  // a 60 Hz ramp that stops: the reference settles on the last command, it does not extrapolate
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  double last = 0.0;
  for (int k = 0; k < 500; ++k) {
    const double t = k * kDt;
    if (k % 8 == 0 && t < 0.3) {  // 62.5 Hz
      last = 0.2 * t;
      ref.set_command({last, 0.0});
    }
    ref.step(kDt);
  }
  EXPECT_NEAR(ref.command_period(), 0.016, 1e-9);
  EXPECT_NEAR(ref.value()[0], last, 1e-6);
  EXPECT_NEAR(ref.rate()[0], 0.0, 1e-9);
}

TEST(Reference, StepAfterAPauseIsNotStretched)
{
  // commands farther apart than kMaxCommandPeriod don't set the period: a first command is a step
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  ref.set_command({0.01, 0.0});
  for (int k = 0; k < 100; ++k) {ref.step(kDt);}  // 0.2 s
  ref.set_command({0.02, 0.0});
  EXPECT_EQ(ref.command_period(), 0.0);
  ref.step(kDt);
  EXPECT_EQ(ref.held()[0], 0.02);
}

TEST(Reference, IrregularCommandTimesGiveNoRateRipple)
{
  // A ball controller's messages don't come on a clean 60 Hz grid: camera frame jitter, a dropped frame.
  // 1 deg, 1 Hz sine at 60 Hz, each message up to 4 ms early or late and 5% of them lost: the rate's
  // content at the command rate stays near the clean 60 Hz run's, the error within a lost message.
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  const double amp = M_PI / 180.0;
  uint32_t seed = 1;
  const auto uniform = [&seed]() {  // deterministic, in [0, 1)
      seed = seed * 1664525u + 1013904223u;
      return static_cast<double>(seed >> 8) / 16777216.0;
    };
  std::vector<double> rate;
  double max_error = 0.0, next_msg = 0.0;
  for (int k = 0; k < 2500; ++k) {  // 5 s: five whole periods of the sine in the window
    const double t = k * kDt;
    if (t + 1e-9 >= next_msg) {
      const double sample_t = std::max(next_msg + 0.008 * (uniform() - 0.5), 0.0);
      if (uniform() >= 0.05) {
        ref.set_command({amp * std::sin(2.0 * M_PI * sample_t), 0.0});
      }
      next_msg += 1.0 / 60.0;
    }
    ref.step(kDt);
    if (k >= 500) {
      rate.push_back(ref.rate()[0]);
      max_error = std::max(max_error, std::abs(ref.value()[0] - amp * std::sin(2.0 * M_PI * (t + kDt))));
    }
  }
  const double ripple = band_rms(rate, 50.0, 70.0);
  std::printf("irregular 60 Hz: rate ripple %.5f rad/s RMS (50-70 Hz), max error %.3f deg\n", ripple,
    max_error * 180 / M_PI);
  EXPECT_LT(ripple, 0.006);                        // before the hold, a clean 60 Hz staircase: 0.0148
  EXPECT_LT(max_error, 0.4 * M_PI / 180.0);        // a lost message adds one more period of lag
}

namespace
{
// Replays test/data/tilt_cmd_sine_robot_timing.csv (a robot run's tilt_cmd values and joint-state
// stamps in the order tilt_control got them) and returns the feed-forward rate at each control step
// of the sine, plus the largest gap between the reference and the command.
std::vector<double> replay_robot_timing(ReferenceShaper & ref, double * max_error)
{
  const std::string path = std::string(MAZE_ARM_CONTROL_TEST_DATA) + "/tilt_cmd_sine_robot_timing.csv";
  FILE * f = std::fopen(path.c_str(), "r");
  EXPECT_NE(f, nullptr) << path;
  std::vector<double> ff;
  if (!f) {return ff;}
  char line[128];
  double last_stamp = -1.0, cmd = 0.0;
  int commands = 0;
  *max_error = 0.0;
  while (std::fgets(line, sizeof line, f)) {
    double x;
    if (std::sscanf(line, "C,%lf", &x) == 1) {
      ref.set_command({x, 0.0});
      cmd = x;
      ++commands;
    } else if (std::sscanf(line, "S,%lf", &x) == 1) {
      if (last_stamp >= 0.0) {
        ref.step(x - last_stamp);
      }
      last_stamp = x;
      if (commands > 100) {  // the sine, after its first 0.2 s
        ff.push_back(ref.feedforward()[0]);
        *max_error = std::max(*max_error, std::abs(ref.value()[0] - cmd));
      }
    }
  }
  std::fclose(f);
  return ff;
}
}  // namespace

TEST(Reference, RobotTimingGivesNoOneStepRateSpikes)
{
  // On the robot the reference's rate (the feed-forward) jumped by up to max_accel * dt (16 mrad/s) for
  // one 2 ms step and back, ~50 times in a 3 deg, 0.5 Hz sine: each one made the joints ring audibly.
  // Causes: 'land on target' firing while tracking a moving command (the rate dropped to ~e/dt, ~0),
  // the square-root stop law switching at e ~ 0, and late commands. A spike: a sample this far from
  // the mean of its neighbours.
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  double max_error = 0.0;
  const std::vector<double> ff = replay_robot_timing(ref, &max_error);
  ASSERT_GT(ff.size(), 5000u);
  int spikes = 0;
  double largest = 0.0;
  for (size_t k = 1; k + 1 < ff.size(); ++k) {
    const double d = std::abs(ff[k] - 0.5 * (ff[k - 1] + ff[k + 1]));
    largest = std::max(largest, d);
    spikes += d > 0.0035;
  }
  std::printf("robot timing: %d spikes > 3.5 mrad/s, largest %.1f mrad/s, max error %.3f deg\n", spikes,
    largest * 1e3, max_error * 180 / M_PI);
  EXPECT_LE(spikes, 2);                       // before: 50
  EXPECT_LT(largest, 0.005);                  // before: 14.5 mrad/s
  EXPECT_LT(max_error, 0.15 * M_PI / 180.0);  // a 3 deg, 0.5 Hz sine: ~0.1 deg of lag
}

TEST(Reference, SettlesOnAStillCommand)
{
  // 'land on target' is kept for a command that stays put: the reference settles on it, at rest
  // (on the filtered command, which nears it exponentially).
  ReferenceShaper ref(test_support::reference_params());
  ref.reset({0, 0});
  ref.set_command({0.03, -0.01});
  for (int k = 0; k < 1000; ++k) {ref.step(kDt);}
  EXPECT_NEAR(ref.value()[0], 0.03, 1e-9);
  EXPECT_NEAR(ref.value()[1], -0.01, 1e-9);
  EXPECT_NEAR(ref.rate().cwiseAbs().maxCoeff(), 0.0, 1e-9);
  EXPECT_NEAR(ref.feedforward().cwiseAbs().maxCoeff(), 0.0, 1e-9);
}

TEST(Reference, FilteredPositionMovesAtTheFeedforwardRate)
{
  // filter_position: target() is value() low-passed with feedforward_tau, so its rate is feedforward()
  // (the controller's position and feed-forward agree); without it target() is value().
  auto p = test_support::reference_params();
  p.filter_position = false;
  ReferenceShaper plain(p);
  p.filter_position = true;
  ReferenceShaper ref(p);
  plain.reset({0, 0});
  ref.reset({0, 0});
  double worst = 0.0, lag_peak = 0.0;
  Eigen::Vector2d last = ref.target();
  for (int k = 0; k < 2000; ++k) {
    const double t = k * kDt;
    const Eigen::Vector2d cmd(0.05 * std::sin(2 * M_PI * 0.5 * t), t > 1.0 ? 0.087 : 0.0);  // sine x, step y
    plain.set_command(cmd);
    ref.set_command(cmd);
    plain.step(kDt);
    ref.step(kDt);
    EXPECT_EQ(plain.target(), plain.value());
    worst = std::max(worst, ((ref.target() - last) / kDt - ref.feedforward()).cwiseAbs().maxCoeff());
    EXPECT_LE(std::abs(ref.target()[1]), p.max_tilt + 1e-12);  // the step to the limit: not past it
    lag_peak = std::max(lag_peak, std::abs(ref.target()[0] - ref.value()[0]));
    last = ref.target();
  }
  std::printf("filtered position: rate - feedforward %.2g rad/s, lag behind value %.2f mrad\n", worst,
    lag_peak * 1e3);
  EXPECT_LT(worst, 1e-9);
  EXPECT_LT(lag_peak, 0.05 * 2 * M_PI * 0.5 * p.feedforward_tau * 1.05);  // ~amplitude * omega * tau
}

namespace
{
// Amplitude and phase (rad) of x at frequency f over samples taken every kDt, by projection.
std::pair<double, double> tone(const std::vector<double> & x, double f)
{
  double c = 0.0, s = 0.0;
  for (size_t k = 0; k < x.size(); ++k) {
    c += x[k] * std::cos(2 * M_PI * f * k * kDt);
    s += x[k] * std::sin(2 * M_PI * f * k * kDt);
  }
  return {2.0 * std::hypot(c, s) / x.size(), std::atan2(c, s)};
}

// Drive a sine of amplitude a at f on both axes (a new command every step, as at 500 Hz), notch on x
// only; returns the steady x and y responses (the last `keep` seconds, a whole number of periods).
std::pair<std::vector<double>, std::vector<double>> sine_both_axes(
  double f, double a, std::vector<double> notch_x, double settle, double keep, double q = 2.0)
{
  auto p = test_support::reference_params();
  p.notch_freq[0] = notch_x;
  p.notch_freq[1].clear();
  p.notch_q = q;
  ReferenceShaper ref(p);
  ref.reset({0, 0});
  std::vector<double> x, y;
  const int n_settle = static_cast<int>(std::lround(settle / kDt));
  const int n_keep = static_cast<int>(std::lround(keep / kDt));
  for (int k = 0; k < n_settle + n_keep; ++k) {
    const double u = a * std::sin(2 * M_PI * f * k * kDt);
    ref.set_command({u, u});
    ref.step(kDt);
    if (k >= n_settle) {
      x.push_back(ref.value()[0]);
      y.push_back(ref.value()[1]);
    }
  }
  return {x, y};
}
}  // namespace

TEST(Reference, NotchOffByDefault)
{
  const auto p = test_support::reference_params();
  for (const auto & axis : p.notch_freq) {
    for (double f : axis) {EXPECT_EQ(f, 0.0);}
  }
}

TEST(Reference, NotchRemovesItsFrequencyOnItsAxisOnly)
{
  // 7.5 Hz, the forced peak of the board x mode on the robot (2026-12-16 sweep): x is notched, y is not.
  const auto [x, y] = sine_both_axes(7.5, 0.002, {7.5}, 2.0, 2.0);
  const double ax = tone(x, 7.5).first, ay = tone(y, 7.5).first;
  std::printf("7.5 Hz through the notch: x %.3g, y %.3g rad\n", ax, ay);
  EXPECT_GT(ay, 0.8 * 0.002);
  EXPECT_LT(ax, 0.05 * ay);
}

TEST(Reference, NotchBarelyTouchesTheBallLoopBand)
{
  // The ball controllers work at 0.5-3 Hz: at 2 Hz the notch (Q 2) keeps the amplitude within 3 % and
  // adds under 15 ms of lag.
  const auto [x, y] = sine_both_axes(2.0, 0.02, {7.5}, 2.0, 2.0);
  const auto [ax, px] = tone(x, 2.0);
  const auto [ay, py] = tone(y, 2.0);
  const double lag = std::remainder(py - px, 2 * M_PI) / (2 * M_PI * 2.0);
  std::printf("2 Hz: amplitude x/y %.3f, extra lag %.1f ms\n", ax / ay, lag * 1e3);
  EXPECT_NEAR(ax / ay, 1.0, 0.03);
  EXPECT_GT(lag, 0.0);
  EXPECT_LT(lag, 0.015);
}

TEST(Reference, NotchSettlesOnAStepAndKeepsTheLimits)
{
  auto p = test_support::reference_params();
  p.notch_freq[0] = {7.5, 11.0};
  p.notch_freq[1] = {7.5};
  p.notch_q = 2.0;
  ReferenceShaper ref(p);
  ref.reset({0, 0});
  ref.set_command({0.087, -0.03});
  double max_rate = 0.0, max_tilt = 0.0;
  for (int k = 0; k < 2000; ++k) {
    ref.step(kDt);
    max_rate = std::max(max_rate, ref.rate().cwiseAbs().maxCoeff());
    max_tilt = std::max(max_tilt, ref.value().cwiseAbs().maxCoeff());
  }
  EXPECT_NEAR(ref.value()[0], 0.087, 1e-6);
  EXPECT_NEAR(ref.value()[1], -0.03, 1e-6);
  EXPECT_LE(max_rate, p.max_rate + 1e-9);
  EXPECT_LE(max_tilt, p.max_tilt + 1e-12);
}

TEST(Reference, NotchStartsAtRestFromTheMeasuredTilt)
{
  auto p = test_support::reference_params();
  p.notch_freq[0] = {7.5, 11.0};
  p.notch_q = 2.0;
  ReferenceShaper ref(p);
  ref.reset({0.03, -0.02});
  for (int k = 0; k < 200; ++k) {
    ref.step(kDt);
    EXPECT_NEAR(ref.value()[0], 0.03, 1e-12);
    EXPECT_NEAR(ref.value()[1], -0.02, 1e-12);
  }
}

TEST(Reference, TwoNotchesCoverTheWholeBoardBand)
{
  // 2026-12-16 robot A/B: one notch at 8 Hz cut 7.5-10 Hz, but the board moved 4-6x the joints in every
  // band from 6.5 to 12 Hz (an 8 Hz flap and a 10-12 Hz twist). Two notches, 7.5 and 11 Hz at Q 1.5:
  // at most 0.4 of the command passes anywhere in 6.5-12 Hz.
  for (double f : {6.5, 8.0, 10.0, 12.0}) {
    const auto [x, y] = sine_both_axes(f, 0.002, {7.5, 11.0}, 2.0, 2.0, 1.5);
    const double ratio = tone(x, f).first / tone(y, f).first;
    std::printf("%.1f Hz through 7.5 + 11 Hz notches: x/y %.3f\n", f, ratio);
    EXPECT_LT(ratio, 0.4);
  }
}

TEST(Reference, TwoNotchesAddLittleLagAtTwoHertz)
{
  const auto [x, y] = sine_both_axes(2.0, 0.02, {7.5, 11.0}, 2.0, 2.0, 1.5);
  const auto [ax, px] = tone(x, 2.0);
  const auto [ay, py] = tone(y, 2.0);
  const double lag = std::remainder(py - px, 2 * M_PI) / (2 * M_PI * 2.0);
  std::printf("2 Hz through 7.5 + 11 Hz notches: amplitude x/y %.3f, extra lag %.1f ms\n", ax / ay, lag * 1e3);
  EXPECT_NEAR(ax / ay, 1.0, 0.05);
  EXPECT_LT(lag, 0.030);
}
