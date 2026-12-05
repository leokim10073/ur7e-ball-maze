// Port of maze_perception/ball.py, function by function (see ball.hpp for the module docstring).
//
// numpy's semantics are kept where they change the result: float32 arithmetic where numpy works in
// float32, the median as numpy computes it (mean of the two middle values for an even count),
// argmax as the first maximum in row-major order, and filters on standalone arrays (never on an
// OpenCV ROI, which would read the parent image's pixels as the border).

#include "maze_perception_cpp/ball.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace maze_perception_cpp {

namespace {

constexpr float kInf = std::numeric_limits<float>::infinity();

cv::Mat disc(double r) {
  const int n = static_cast<int>(std::ceil(r));
  cv::Mat k(2 * n + 1, 2 * n + 1, CV_32F);
  for (int y = -n; y <= n; ++y) {
    for (int x = -n; x <= n; ++x) k.at<float>(y + n, x + n) = (x * x + y * y <= r * r) ? 1.0f : 0.0f;
  }
  return k;
}

cv::Mat sum_filter(const cv::Mat& img, const cv::Mat& kernel) {
  cv::Mat out;
  cv::filter2D(img, out, CV_32F, kernel, cv::Point(-1, -1), 0, cv::BORDER_CONSTANT);
  return out;
}

cv::Mat ring(double r_in, double r_out) {
  const cv::Mat outer = disc(r_out), inner = disc(r_in);
  const int pad = (outer.rows - inner.rows) / 2;
  cv::Mat out = outer.clone();
  out(cv::Rect(pad, pad, inner.cols, inner.rows)) -= inner;
  return out;
}

// Peak of a parabola through the response at the peak and its neighbors, per axis. Returns (col, row).
cv::Point2d subpixel(const cv::Mat& resp, int r, int c) {
  auto offset = [](double a, double b, double m) {
    const double d = a - 2 * m + b;
    return d >= 0 ? 0.0 : std::clamp(0.5 * (a - b) / d, -0.5, 0.5);
  };
  const int h = resp.rows, w = resp.cols;
  const double dr =
      (0 < r && r < h - 1) ? offset(resp.at<float>(r - 1, c), resp.at<float>(r + 1, c), resp.at<float>(r, c)) : 0.0;
  const double dc =
      (0 < c && c < w - 1) ? offset(resp.at<float>(r, c - 1), resp.at<float>(r, c + 1), resp.at<float>(r, c)) : 0.0;
  return {c + dc, r + dr};
}

struct Floor {
  cv::Vec3f rgb_lin;  // median floor color, linear RGB 0..1 (shadows scale it)
  double noise;       // median not-floor distance of the floor itself, CIELAB units
  double noise_l;     // the same in lightness alone
};

inline float to_lin(float srgb01) { return std::pow(std::clamp(srgb01, 0.0f, 1.0f), 2.2f); }

// Per pixel, CIELAB distance from the floor color, or from the floor in shadow (the floor color
// darkened, down to SHADOW_MIN_K of its light) when the pixel is darker: the ball's own shadow is
// floor, not ball. Its shadow lies at floor level, and in the image rectified at the ball's center
// height a floor-level point shows shifted toward the camera's nadir (by radius x offset / height,
// ~3 mm at the board's edge for the 25 mm ball): counted as ball, the crescent of it beside the
// ball pulled the ball's center that way. Black (walls) and dark balls stay unlike the floor.
// rgb: CV_8UC3; returns CV_32F.
cv::Mat floor_distance(const cv::Mat& rgb, const cv::Vec3f& f, bool lightness_only = false) {
  const float scale = static_cast<float>(1.0 / 255);
  const float ff = f[0] * f[0] + f[1] * f[1] + f[2] * f[2];
  const float inv_gamma = static_cast<float>(1 / 2.2);
  const float kmin = static_cast<float>(SHADOW_MIN_K);
  cv::Mat p(rgb.size(), CV_32FC3), shade(rgb.size(), CV_32FC3);
  for (int y = 0; y < rgb.rows; ++y) {
    const cv::Vec3b* s = rgb.ptr<cv::Vec3b>(y);
    cv::Vec3f* pp = p.ptr<cv::Vec3f>(y);
    cv::Vec3f* sh = shade.ptr<cv::Vec3f>(y);
    for (int x = 0; x < rgb.cols; ++x) {
      const cv::Vec3f v(static_cast<float>(s[x][0]) * scale, static_cast<float>(s[x][1]) * scale,
                        static_cast<float>(s[x][2]) * scale);
      pp[x] = v;
      const float dot = to_lin(v[0]) * f[0] + to_lin(v[1]) * f[1] + to_lin(v[2]) * f[2];
      const float k = std::clamp(dot / ff, kmin, 1.0f);
      for (int ch = 0; ch < 3; ++ch) sh[x][ch] = std::pow(k * f[ch], inv_gamma);  // the floor in that shadow, sRGB
    }
  }
  cv::Mat lab_p, lab_s;
  cv::cvtColor(p, lab_p, cv::COLOR_RGB2Lab);
  cv::cvtColor(shade, lab_s, cv::COLOR_RGB2Lab);
  cv::Mat out(rgb.size(), CV_32F);
  for (int y = 0; y < rgb.rows; ++y) {
    const cv::Vec3f* a = lab_p.ptr<cv::Vec3f>(y);
    const cv::Vec3f* b = lab_s.ptr<cv::Vec3f>(y);
    float* o = out.ptr<float>(y);
    for (int x = 0; x < rgb.cols; ++x) {
      const float d0 = a[x][0] - b[x][0], d1 = a[x][1] - b[x][1], d2 = a[x][2] - b[x][2];
      o[x] = lightness_only ? std::sqrt(d0 * d0) : std::sqrt(d0 * d0 + d1 * d1 + d2 * d2);
    }
  }
  return out;
}

// numpy's median of float32 values: the middle one, or the float32 mean of the two middle ones.
float median(std::vector<float> v) {
  const size_t n = v.size(), mid = n / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  const float hi = v[mid];
  if (n % 2 == 1) return hi;
  const float lo = *std::max_element(v.begin(), v.begin() + mid);
  return (lo + hi) / 2.0f;
}

// The floor's color (median over `area`; the ball covers far below half of it) and how much the
// floor itself spreads from it (camera noise, JPEG blocks, uneven light). From a sample.
Floor floor_model(const cv::Mat& rgb, const cv::Mat& area) {
  std::vector<int> idx;
  for (int y = 0; y < area.rows; ++y) {
    const uchar* a = area.ptr<uchar>(y);
    for (int x = 0; x < area.cols; ++x) {
      if (a[x]) idx.push_back(y * area.cols + x);
    }
  }
  const size_t step = std::max<size_t>(1, idx.size() / 5000);
  const size_t n = (idx.size() + step - 1) / step;
  cv::Mat px(1, static_cast<int>(n), CV_8UC3);
  std::array<std::vector<float>, 3> ch;
  for (size_t i = 0; i < n; ++i) {
    const int k = idx[i * step];
    const cv::Vec3b v = rgb.at<cv::Vec3b>(k / rgb.cols, k % rgb.cols);
    px.at<cv::Vec3b>(0, static_cast<int>(i)) = v;
    for (int c = 0; c < 3; ++c) ch[c].push_back(static_cast<float>(v[c]) / 255.0f);
  }
  const cv::Vec3f f(to_lin(median(ch[0])), to_lin(median(ch[1])), to_lin(median(ch[2])));
  const cv::Mat d = floor_distance(px, f), dl = floor_distance(px, f, true);
  return Floor{f, median(std::vector<float>(d.begin<float>(), d.end<float>())),
               median(std::vector<float>(dl.begin<float>(), dl.end<float>()))};
}

// Per pixel, how unlike the floor (lit or in shadow) it is, 0..1: floor_distance less NOISE_MARGIN
// times the floor's own spread (so noise alone scores about 0), over `cap`, at most 1 (a dark wall
// counts no more than the ball); 0 outside `area`.
cv::Mat not_floor(const cv::Mat& rgb, const cv::Mat& area, double cap, const Floor& floor, bool lightness_only = false) {
  cv::Mat dist = floor_distance(rgb, floor.rgb_lin, lightness_only);
  const float sub = static_cast<float>(NOISE_MARGIN * (lightness_only ? floor.noise_l : floor.noise));
  const float capf = static_cast<float>(cap);
  for (int y = 0; y < dist.rows; ++y) {
    float* d = dist.ptr<float>(y);
    const uchar* a = area.ptr<uchar>(y);
    for (int x = 0; x < dist.cols; ++x) d[x] = a[x] ? std::clamp((d[x] - sub) / capf, 0.0f, 1.0f) : 0.0f;
  }
  return dist;
}

// sums / counts where counts > 0.5, else 0 (float32, as numpy)
cv::Mat masked_means(const cv::Mat& sums, const cv::Mat& counts) {
  cv::Mat out(sums.size(), CV_32F);
  for (int y = 0; y < sums.rows; ++y) {
    const float* s = sums.ptr<float>(y);
    const float* c = counts.ptr<float>(y);
    float* o = out.ptr<float>(y);
    for (int x = 0; x < sums.cols; ++x) o[x] = c[x] > 0.5f ? s[x] / std::max(c[x], 1e-6f) : 0.0f;
  }
  return out;
}

cv::Mat as_float(const cv::Mat& mask01) {
  cv::Mat a;
  mask01.convertTo(a, CV_32F);
  return a;
}

// resp = -1 where count_in < min_in or count_out < min_out (float32 comparisons, as numpy)
void reject_unsupported(cv::Mat& resp, const cv::Mat& n_in, double min_in, const cv::Mat& n_out, double min_out) {
  const float lo_in = static_cast<float>(min_in), lo_out = static_cast<float>(min_out);
  for (int y = 0; y < resp.rows; ++y) {
    float* r = resp.ptr<float>(y);
    const float* a = n_in.ptr<float>(y);
    const float* b = n_out.ptr<float>(y);
    for (int x = 0; x < resp.cols; ++x) {
      if (a[x] < lo_in || b[x] < lo_out) r[x] = -1.0f;
    }
  }
}

// Mean over the ball's disc minus mean over the ring around it, at every pixel; both over the floor
// area only (beyond the walls is neither floor nor ball). -1 where too little of the disc or ring is
// floor.
//
// shadow: (col, row) pixels from the ball's center to where its floor-level shadow shows
// (shadow_offset()). The ring leaves that disc out: whatever shows there, the shadow pulls nothing
// toward it.
cv::Mat response(const cv::Mat& dist, const cv::Mat& area, double r_px, cv::Vec2d shadow = {0.0, 0.0}) {
  const cv::Mat a = as_float(area);
  const cv::Mat dk = disc(r_px);
  cv::Mat rk = ring(r_px, RING * r_px);
  if (shadow != cv::Vec2d(0.0, 0.0)) {
    const int n = rk.rows / 2;
    const double lim = (r_px + 0.5) * (r_px + 0.5);
    for (int y = -n; y <= n; ++y) {
      for (int x = -n; x <= n; ++x) {
        const double dx = x - shadow[0], dy = y - shadow[1];
        if (!(dx * dx + dy * dy > lim)) rk.at<float>(y + n, x + n) = 0.0f;
      }
    }
  }
  const cv::Mat n_in = sum_filter(a, dk), n_out = sum_filter(a, rk);
  cv::Mat resp = masked_means(sum_filter(dist, dk), n_in) - masked_means(sum_filter(dist, rk), n_out);
  reject_unsupported(resp, n_in, MIN_DISC_SUPPORT * cv::sum(dk)[0], n_out, MIN_RING_SUPPORT * cv::sum(rk)[0]);
  return resp;
}

// response() with squares of the same areas: much faster, for the coarse search only.
cv::Mat box_response(const cv::Mat& dist, const cv::Mat& area, double r_px) {
  const int a = std::max(1, static_cast<int>(std::nearbyint(r_px * std::sqrt(CV_PI))) | 1);  // odd sides, centered
  const int b = std::max(a + 2, static_cast<int>(std::nearbyint(RING * r_px * std::sqrt(CV_PI))) | 1);
  auto box = [](const cv::Mat& img, int k) {
    cv::Mat out;
    cv::boxFilter(img, out, CV_32F, cv::Size(k, k), cv::Point(-1, -1), false, cv::BORDER_CONSTANT);
    return out;
  };
  const cv::Mat m = as_float(area);
  const cv::Mat d_in = box(dist, a), d_out = box(dist, b), n_in = box(m, a), n_out = box(m, b);
  const cv::Mat n_ring = n_out - n_in;
  cv::Mat resp = masked_means(d_in, n_in) - masked_means(d_out - d_in, n_ring);
  reject_unsupported(resp, n_in, MIN_DISC_SUPPORT * a * a, n_ring, MIN_RING_SUPPORT * (b * b - a * a));
  return resp;
}

// Mean not-floor over the ball's core minus mean over the floor ring around it (both over `area`),
// centered at (col, row) of these arrays.
double score_at(const cv::Mat& dist, const cv::Mat& area, double col, double row, double r_px) {
  long core_all = 0, ring_all = 0, core_n = 0, ring_n = 0;
  double core_sum = 0, ring_sum = 0;
  for (int y = 0; y < dist.rows; ++y) {
    const float* d = dist.ptr<float>(y);
    const uchar* a = area.ptr<uchar>(y);
    for (int x = 0; x < dist.cols; ++x) {
      const double rr = std::hypot(x - col, y - row) / r_px;
      if (rr <= SCORE_CORE) {
        ++core_all;
        if (a[x]) ++core_n, core_sum += d[x];
      } else if (rr >= SCORE_RING[0] && rr <= SCORE_RING[1]) {
        ++ring_all;
        if (a[x]) ++ring_n, ring_sum += d[x];
      }
    }
  }
  if (core_n < MIN_DISC_SUPPORT * core_all || ring_n < MIN_RING_SUPPORT * ring_all) return -1.0;
  return core_sum / core_n - ring_sum / ring_n;
}

// Rectified-image pixels whose centers lie in the board rect (x_min, x_max, y_min, y_max). CV_8U 0/1.
cv::Mat box_mask(double x0, double x1, double y0, double y1, const RectifiedSettings& rectified, int h, int w) {
  const cv::Mat px = board_to_rectified((cv::Mat_<double>(2, 2) << x0, y1, x1, y0), rectified);
  const double c0 = px.at<double>(0, 0), r0 = px.at<double>(0, 1), c1 = px.at<double>(1, 0), r1 = px.at<double>(1, 1);
  cv::Mat out = cv::Mat::zeros(h, w, CV_8U);
  const int ra = std::max(0, static_cast<int>(std::ceil(r0))), rb = std::min(h, static_cast<int>(std::floor(r1)) + 1);
  const int ca = std::max(0, static_cast<int>(std::ceil(c0))), cb = std::min(w, static_cast<int>(std::floor(c1)) + 1);
  if (ra < rb && ca < cb) out(cv::Range(ra, rb), cv::Range(ca, cb)).setTo(1);
  return out;
}

// numpy's argmax of where(mask, values, -inf): the first maximum in row-major order
cv::Point argmax_masked(const cv::Mat& values, const cv::Mat& mask) {
  float best = 0;
  cv::Point at(-1, -1);
  for (int y = 0; y < values.rows; ++y) {
    const float* v = values.ptr<float>(y);
    const uchar* m = mask.ptr<uchar>(y);
    for (int x = 0; x < values.cols; ++x) {
      const float val = m[x] ? v[x] : -kInf;
      if (at.x < 0 || val > best) best = val, at = cv::Point(x, y);
    }
  }
  return at;
}

cv::Mat to01(const cv::Mat& m) {
  cv::Mat out = m != 0;
  return out / 255;
}

cv::Mat half(const cv::Mat& mask01, int w, int h) {
  cv::Mat out;
  cv::resize(mask01, out, cv::Size(w / 2, h / 2), 0, 0, cv::INTER_NEAREST);
  return out;
}

}  // namespace

// (4, 2) board (x, y): the outer walls' inner faces as the image rectified at height z shows them,
// from z up. Below z a face shows a little inside it (toward the camera's nadir), but a ball
// against the wall hides that part: leaving it out, as the walls' foot once was, cut the ball's
// outer edge off and pushed it 1-3 mm off the wall.
cv::Mat floor_outline(const BoardPose& pose, const Camera& camera, const BallSettings& settings, double z) {
  const double x0 = settings.floor[0], x1 = settings.floor[1], y0 = settings.floor[2], y1 = settings.floor[3];
  const cv::Mat face = (cv::Mat_<double>(4, 3) << x0, y1, z, x1, y1, z, x1, y0, z, x0, y0, z);
  return pose.pixel_to_board(pose.board_to_pixel(face, camera), camera, z).colRange(0, 2).clone();
}

// (height, width) over the image rectified at height z: where a wall shows, from height z (the
// ball's center) to its top (settings.wall_height), as the camera sees it. Neither floor nor ball
// there, so the ball finder leaves it out: a wall end or a blurred wall line is never taken for the
// ball. Below z, a ball against the wall hides it (see floor_outline).
cv::Mat wall_mask(const BoardPose& pose, const Camera& camera, const WallGrid& walls, const BallSettings& settings,
                  const RectifiedSettings& rectified, double z) {
  const cv::Size size = rectified.size();
  const double res = walls.resolution, ox = walls.origin[0], oy = walls.origin[1];
  const cv::Matx33d grid_to_board(res, 0, ox + res / 2, 0, res, oy + res / 2, 0, 0, 1);  // cell centers
  const cv::Matx33d board_to_rect = rectified_to_board_matrix(rectified).inv(cv::DECOMP_LU);
  const cv::Matx33d to_plane_z = pose.plane_homography(camera, z).inv(cv::DECOMP_LU);
  const cv::Mat src = to01(walls.cells) * 255;
  cv::Mat out = cv::Mat::zeros(size, CV_8U), warped;
  const double step = (settings.wall_height - z) / (WALL_LEVELS - 1);  // np.linspace
  for (int i = 0; i < WALL_LEVELS; ++i) {
    const double hz = i == WALL_LEVELS - 1 ? settings.wall_height : i * step + z;
    const cv::Matx33d M = board_to_rect * to_plane_z * pose.plane_homography(camera, hz) * grid_to_board;
    cv::warpPerspective(src, warped, cv::Mat(M), size, cv::INTER_NEAREST);
    out.setTo(1, warped > 0);
  }
  return out;
}

// (col, row) pixels from a ball centered at board (x, y) to its shadow's center as the image
// rectified at the ball's center height shows it. A point on the floor shows shifted toward the
// camera's nadir (nadir = (x, y, height) of the camera over the floor) by radius / height times its
// distance from it: 3-4 mm at the board's edge for the 25 mm ball, 1 m below the camera.
cv::Vec2d shadow_offset(double x, double y, cv::Vec3d nadir, double radius, const RectifiedSettings& rectified) {
  const double s = radius / nadir[2] * rectified.px_per_m;
  return {(nadir[0] - x) * s, -(nadir[1] - y) * s};  // image rows run along board -y
}

// The ball in an RGB image rectified at z = settings.radius (rectify(..., z=radius)).
//
// valid: rectified_coverage() at the same z; the ball is found only with its whole disc seen.
// floor: floor_outline() at the same z (default: settings.floor, the walls' inner faces; exact for a
// camera straight above them); only the floor inside it counts. walls: wall_mask() at the same z,
// left out too. nadir: the camera's (x, y, height) over the board, to leave the ball's shadow out
// of the ring (shadow_offset()); without it the ball is placed up to a third of radius x offset /
// height toward the nadir. None when nothing scores settings.min_score.
std::optional<BallDetection> find_ball(const cv::Mat& rgb_in, const BallSettings& settings,
                                       const RectifiedSettings& rectified, const cv::Mat& valid_in,
                                       const cv::Mat& floor, const cv::Mat& walls, std::optional<cv::Vec3d> nadir) {
  const int h = rgb_in.rows, w = rgb_in.cols;
  const cv::Mat valid = valid_in.empty() ? cv::Mat::ones(h, w, CV_8U) : to01(valid_in);
  const double r_px = settings.radius * rectified.px_per_m;
  const double x0 = settings.floor[0], x1 = settings.floor[1], y0 = settings.floor[2], y1 = settings.floor[3];
  cv::Mat area;
  if (floor.empty()) {
    area = box_mask(x0, x1, y0, y1, rectified, h, w);
  } else {
    const cv::Mat poly = board_to_rectified(floor, rectified);
    std::vector<cv::Point> pts;
    for (int i = 0; i < poly.rows; ++i) {
      pts.emplace_back(static_cast<int>(std::nearbyint(poly.at<double>(i, 0) * 16)),
                       static_cast<int>(std::nearbyint(poly.at<double>(i, 1) * 16)));
    }
    area = cv::Mat::zeros(h, w, CV_8U);
    cv::fillConvexPoly(area, pts, cv::Scalar(1), cv::LINE_8, 4);
  }
  area &= valid;
  if (!walls.empty()) area.setTo(0, walls != 0);
  if (cv::countNonZero(area) == 0) return std::nullopt;
  const double m = settings.radius;  // the center is a radius inside the walls, its disc fully seen
  const cv::Mat search = box_mask(x0 + m, x1 - m, y0 + m, y1 - m, rectified, h, w);

  cv::Mat rgb;
  cv::GaussianBlur(rgb_in, rgb, cv::Size(0, 0), SMOOTH * rectified.px_per_m / 1000);
  const Floor floor_m = floor_model(rgb, area);

  // coarse: half resolution
  cv::Mat small, eroded;
  cv::resize(rgb, small, cv::Size(w / 2, h / 2), 0, 0, cv::INTER_AREA);
  const cv::Mat small_area = half(area, w, h);
  cv::Mat dk_small;
  disc(r_px / 2 + 1).convertTo(dk_small, CV_8U);
  cv::erode(half(valid, w, h), eroded, dk_small);
  const cv::Mat small_search = half(search, w, h) & (eroded != 0) / 255;
  if (cv::countNonZero(small_search) == 0) return std::nullopt;
  const cv::Mat coarse = box_response(not_floor(small, small_area, settings.not_floor, floor_m), small_area, r_px / 2);
  const cv::Point best = argmax_masked(coarse, small_search);

  // fine: full resolution in a window around it
  const int r = 2 * best.y + 1, c = 2 * best.x + 1;
  const int pad = static_cast<int>(std::ceil(RING * r_px)) + 4 + NEAR_PX;
  const cv::Range rows(std::max(0, r - pad), std::min(h, r + pad + 1));
  const cv::Range cols(std::max(0, c - pad), std::min(w, c + pad + 1));
  const cv::Mat win_rgb = rgb(rows, cols).clone(), win_area = area(rows, cols).clone();
  const cv::Mat dist = not_floor(win_rgb, win_area, settings.not_floor, floor_m);
  cv::Vec2d shadow(0.0, 0.0);
  if (nadir) {
    const cv::Mat b = rectified_to_board((cv::Mat_<double>(1, 2) << c, r), rectified);
    shadow = shadow_offset(b.at<double>(0, 0), b.at<double>(0, 1), *nadir, settings.radius, rectified);
  }
  const cv::Mat resp = response(dist, win_area, r_px, shadow);
  cv::Mat near = cv::Mat::zeros(win_area.size(), CV_8U);
  const int k = NEAR_PX;
  const cv::Range nr(std::max(0, r - rows.start - k), std::min(near.rows, r - rows.start + k + 1));
  const cv::Range nc(std::max(0, c - cols.start - k), std::min(near.cols, c - cols.start + k + 1));
  if (nr.start < nr.end && nc.start < nc.end) near(nr, nc).setTo(1);
  cv::Mat dk, seen;
  disc(r_px).convertTo(dk, CV_8U);
  cv::erode(valid(rows, cols).clone(), seen, dk, cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
  const cv::Mat allowed = near & search(rows, cols) & seen;
  if (cv::countNonZero(allowed) == 0) return std::nullopt;
  const cv::Point fine = argmax_masked(resp, allowed);
  cv::Point2d px = subpixel(resp, fine.y, fine.x);
  const double score = score_at(dist, win_area, px.x, px.y, r_px);
  if (score < settings.min_score) return std::nullopt;
  // Placed by lightness when the ball differs from the floor in lightness too: JPEG (the C922's
  // MJPEG) keeps color at half resolution and a pixel or so off, which pulls a colored ball's
  // center by up to 2 mm; lightness keeps full resolution. A grey ball on a light floor (the sim's)
  // differs mostly in color and stays placed by color.
  const cv::Mat light = not_floor(win_rgb, win_area, settings.not_floor, floor_m, true);
  if (score_at(light, win_area, px.x, px.y, r_px) >= LIGHTNESS_MIN) {
    const cv::Mat resp_l = response(light, win_area, r_px, shadow);
    const cv::Point fl = argmax_masked(resp_l, allowed);
    px = subpixel(resp_l, fl.y, fl.x);
  }
  px += cv::Point2d(cols.start, rows.start);
  const cv::Mat b = rectified_to_board((cv::Mat_<double>(1, 2) << px.x, px.y), rectified);
  return BallDetection{b.at<double>(0, 0), b.at<double>(0, 1), score, px};
}

// The rectified area at a scale where the ball's radius is at most BALL_PX pixels: enough for a
// fraction of a millimeter, and the filters cost the same for any ball (the 25 mm marble at the
// full 2 px/mm would take 25-35 ms a frame instead of ~10).
RectifiedSettings ball_resolution(const BallSettings& settings, const RectifiedSettings& rectified) {
  RectifiedSettings out = rectified;
  out.px_per_m = std::min(rectified.px_per_m, BALL_PX / settings.radius);
  return out;
}

// The ball from a camera image (RGB) and the board pose found in it; walls: the maze map's
// (/maze/map), if known. Searched in an image rectified at ball_resolution(); the detection's pixel
// is in that image.
std::optional<BallDetection> locate_ball(const cv::Mat& image_rgb, const BoardPose& pose, const Camera& camera,
                                         const BallSettings& settings, const RectifiedSettings& rectified_in,
                                         const WallGrid* walls) {
  const double z = settings.radius;
  const RectifiedSettings rectified = ball_resolution(settings, rectified_in);
  const cv::Mat rgb = rectify(image_rgb, pose, camera, rectified, z);
  const cv::Mat mask = walls ? wall_mask(pose, camera, *walls, settings, rectified, z) : cv::Mat();
  const cv::Vec3d cam = -(pose.R.t() * pose.t);  // the camera in the board frame
  return find_ball(rgb, settings, rectified, rectified_coverage(pose, camera, rectified, z),
                   floor_outline(pose, camera, settings, z), mask, cam);
}

}  // namespace maze_perception_cpp
