// Small 2D geometry helpers used by the striker behaviours.
// Everything is in the robot frame (x forward, y left) unless a name says "field".
#pragma once

#include <algorithm>
#include <cmath>

namespace striker
{

struct Vec2
{
  double x{0.0};
  double y{0.0};
};

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, double k) { return {a.x * k, a.y * k}; }
inline double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double norm(Vec2 a) { return std::hypot(a.x, a.y); }
inline double bearing(Vec2 a) { return std::atan2(a.y, a.x); }

inline Vec2 normalized(Vec2 a)
{
  const double n = norm(a);
  return n > 1e-9 ? Vec2{a.x / n, a.y / n} : Vec2{1.0, 0.0};
}

inline double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// A point on the field -> the robot frame, given the robot pose on the field.
inline Vec2 fieldToRobot(Vec2 p, double rx, double ry, double rtheta)
{
  const double dx = p.x - rx, dy = p.y - ry;
  const double c = std::cos(rtheta), s = std::sin(rtheta);
  return {c * dx + s * dy, -s * dx + c * dy};
}

struct ApproachPlan
{
  Vec2 target;       // where to walk to (robot frame)
  bool lined_up{};   // robot is already behind the ball on the ball-goal line
  bool going_round{};  // robot is beside/in front of the ball and has to circle it
};

// Where to stand so that walking forward pushes/kicks the ball at the goal.
// The robot sits at the origin of its own frame.
inline ApproachPlan planApproach(
  Vec2 ball, Vec2 goal, double standoff, double final_standoff, double lateral_tol)
{
  const Vec2 dir = normalized(goal - ball);   // ball -> goal
  const Vec2 perp{-dir.y, dir.x};
  const Vec2 robot_rel = Vec2{} - ball;       // robot relative to the ball
  const double along = dot(robot_rel, dir);   // < 0 means the robot is behind the ball
  const double side = dot(robot_rel, perp);

  ApproachPlan plan;
  if (along < -0.15 && std::abs(side) < lateral_tol) {
    plan.lined_up = true;
    plan.target = ball - dir * final_standoff;
  } else if (along > -0.15) {
    // Walking straight to the spot behind the ball would push it the wrong
    // way, so aim for a waypoint off to the side we are already on.
    plan.going_round = true;
    const double sgn = side >= 0.0 ? 1.0 : -1.0;
    plan.target = ball - dir * standoff + perp * (sgn * standoff);
  } else {
    plan.target = ball - dir * standoff;
  }
  return plan;
}

struct Velocity
{
  double vx{}, vy{}, w{};
};

// Omnidirectional step towards `target` while turning to face `look_at`.
inline Velocity driveTo(Vec2 target, Vec2 look_at, double gain, double max_speed, double turn_gain,
  double max_turn)
{
  Vec2 v = target * gain;
  const double n = norm(v);
  if (n > max_speed) {v = v * (max_speed / n);}
  const double w = std::clamp(turn_gain * bearing(look_at), -max_turn, max_turn);
  return {v.x, v.y, w};
}

}  // namespace striker
