#pragma once
// The ball's center in the board frame from one camera image (P3): a measurement, no filtering.
// Port of maze_perception/ball.py.
//
// The image is rectified onto the plane z = ball radius, where the ball's center lies (contract 2),
// so a rectified pixel is directly the board (x, y) of a ball centered there. It is smoothed a little
// (0.5 mm, against camera noise). Anything at floor level (the ball's shadow, a wall's foot) shows
// shifted toward the camera's nadir in this image, by radius / camera height times its distance
// from the nadir: 3-4 mm at the board's edge for the 25 mm ball.
//
// Only the floor counts: inside the outer walls, inside the camera image, and, with the maze map
// (/maze/map, contract 1), not where a wall shows (from the ball's center height to the wall's top,
// as the camera sees it; lower down, a ball against the wall hides it). The ball is never in a
// wall; wall ends and blurred wall lines would look like it.
//
// Each floor pixel is scored by how unlike the floor it is: its CIELAB distance from the floor
// color (the median over the floor; the ball covers a tiny part of it), or from the floor in
// shadow when it is darker (down to 40% of the floor's light), less twice the floor's own spread
// (camera noise, JPEG, uneven light), over `not_floor`, capped at 1. The cap makes it about shape,
// not darkness: a black wall counts no more than the grey ball.
//
// The ball is where a disc of its radius is most unlike the floor compared with the ring around it
// (found at half resolution with square filters, then at full resolution with the disc, to a
// fraction of a pixel). Whether it is the ball is decided at that spot on the ball's core (0.8
// radii) against the ring 1.2 to 1.7 radii out, leaving out the edge band that blur, JPEG's half-
// resolution color and motion smear: a ball scores about 0.8, at least `min_score` counts. Most of
// the disc and some of the ring must be floor (not wall, not off the image) for a spot to count.
// The ring leaves out where the ball's own shadow shows (shadow_offset()); counted, the part of
// it beside the ball pulled the ball 1-3 mm toward the nadir.
//
// Color distance, not a color threshold: the sim ball is grey on a tan floor, the real ball is a glass
// marble (color not picked yet) on whatever the C922 makes of the real board; neither color is assumed.

#include <array>
#include <optional>

#include <opencv2/core.hpp>

#include "maze_perception_cpp/board_pose.hpp"
#include "maze_perception_cpp/config.hpp"

namespace maze_perception_cpp {

constexpr double RING = 1.5;      // the ring around the disc reaches this many ball radii
constexpr double BALL_PX = 14.0;  // largest ball radius in pixels the finder works at (the 14 mm sim ball at 2 px/mm)
constexpr double SMOOTH = 0.5;    // mm, Gaussian sigma applied to the rectified image first: averages out camera noise
constexpr double NOISE_MARGIN = 2.0;  // floor spreads (median distance) taken off every pixel's distance
// The score that decides "ball or not" leaves out a band at the ball's edge, inside and out: blur,
// JPEG's half-resolution color and motion smear the edge, and should not cost the ball its score.
constexpr double SCORE_CORE = 0.8;                         // radii: the solid core of the ball
constexpr std::array<double, 2> SCORE_RING{1.2, 1.7};  // radii: the floor around it
// Least share of the disc (and of the ring) that must be floor (not a wall, not off the image) for a
// position to count: the ball is never inside a wall, and in a corner a quarter of its ring is left.
constexpr double MIN_DISC_SUPPORT = 0.8, MIN_RING_SUPPORT = 0.2;
constexpr double SHADOW_MIN_K = 0.4;  // floor darkened down to this share of its light still counts as floor (shadow)
constexpr int NEAR_PX = 4;  // fine search, pixels around the coarse best (the coarse one can sit a shadow's width off)
constexpr double LIGHTNESS_MIN = 0.6;  // the ball's score in lightness alone above which lightness places it
constexpr int WALL_LEVELS = 5;  // heights from the ball's center to the top of a wall at which it is projected

/// The walls of contract 1's map (/maze/map walls): nonzero = wall, outside the outer walls or
/// unknown. Row 0 = the -y edge; cell (row, col) spans origin + (col, row) * resolution.
struct WallGrid {
  cv::Mat cells;       // (rows, cols) CV_8U 0/1
  cv::Vec2d origin;    // board (x, y) of the grid's lower-left corner, m
  double resolution;   // m per cell
};

struct BallDetection {
  double x, y;          // ball center in the board frame, m
  double score;         // disc minus ring share of not-floor pixels, 0..1
  cv::Point2d pixel;    // (col, row) in the rectified image
};

/// The rectified area at a scale where the ball's radius is at most BALL_PX pixels: enough for a
/// fraction of a millimeter, and the filters cost the same for any ball.
RectifiedSettings ball_resolution(const BallSettings& settings, const RectifiedSettings& rectified);

/// (4, 2) CV_64F board (x, y): the outer walls' inner faces as the image rectified at height z shows
/// them, from z up. Below z a face shows a little inside it (toward the camera's nadir), but a
/// ball against the wall hides that part.
cv::Mat floor_outline(const BoardPose& pose, const Camera& camera, const BallSettings& settings, double z);

/// (height, width) CV_8U 0/1 over the image rectified at height z: where a wall shows, from height z
/// (the ball's center) to its top (settings.wall_height), as the camera sees it. Neither floor nor
/// ball there, so the ball finder leaves it out. Below z, a ball against the wall hides it.
cv::Mat wall_mask(const BoardPose& pose, const Camera& camera, const WallGrid& walls, const BallSettings& settings,
                  const RectifiedSettings& rectified, double z);

/// (col, row) pixels from a ball centered at board (x, y) to its shadow's center as the image
/// rectified at the ball's center height shows it. A point on the floor shows shifted toward the
/// camera's nadir (nadir = (x, y, height) of the camera over the floor) by radius / height times
/// its distance from it.
cv::Vec2d shadow_offset(double x, double y, cv::Vec3d nadir, double radius, const RectifiedSettings& rectified);

/// The ball in an RGB (CV_8UC3) image rectified at z = settings.radius (rectify(..., z=radius)).
///
/// valid: rectified_coverage() at the same z (nonzero = seen); the ball is found only with its whole
/// disc seen. floor: floor_outline() at the same z (empty: settings.floor, the walls' inner faces);
/// only the floor inside it counts. walls: wall_mask() at the same z (nonzero = wall), left out too.
/// nadir: the camera's (x, y, height) over the board, to leave the ball's shadow out of the ring
/// (shadow_offset()). Empty cv::Mat stands for Python's None. nullopt when nothing scores
/// settings.min_score.
std::optional<BallDetection> find_ball(const cv::Mat& rgb, const BallSettings& settings,
                                       const RectifiedSettings& rectified, const cv::Mat& valid,
                                       const cv::Mat& floor, const cv::Mat& walls,
                                       std::optional<cv::Vec3d> nadir);

/// The ball from a camera image (RGB) and the board pose found in it; walls: the maze map's
/// (/maze/map), if known (nullptr: none). Searched in an image rectified at ball_resolution(); the
/// detection's pixel is in that image.
std::optional<BallDetection> locate_ball(const cv::Mat& image_rgb, const BoardPose& pose, const Camera& camera,
                                         const BallSettings& settings, const RectifiedSettings& rectified,
                                         const WallGrid* walls);

}  // namespace maze_perception_cpp
