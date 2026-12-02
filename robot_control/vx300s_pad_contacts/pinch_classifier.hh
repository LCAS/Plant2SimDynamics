#pragma once

#include <ignition/math/Vector3.hh>

#include <algorithm>
#include <cmath>
#include <string>

namespace plant2sim
{
struct PinchSample
{
  std::string stem;
  double time = -1;
  ignition::math::Vector3d point;
  ignition::math::Vector3d fingerForce;
};

struct PinchLimits
{
  double maxContactAge = 0.03;
  double maxPairSkew = 0.02;
  double maxLongitudinalSeparation = 0.01;
  double maxVerticalSeparation = 0.008;
  double minPadGap = 0.001;
  double minStemSideMargin = 0.0003;
  double maxCenterlineDistance = 0.004;
  // These thresholds classify contact forces for diagnostics only. Force is
  // intentionally not a pinch acceptance requirement.
  double minInwardForce = 0.05;
  double minForceAxisFraction = 0.5;
  double maxOpeningSpeed = 0.002;
  double dwellSeconds = 0.08;
};

struct PinchDecision
{
  bool instant = false;
  std::string reason;
  double pairSkew = 0;
  double longitudinalSeparation = 0;
  double verticalSeparation = 0;
  double padGap = 0;
  double leftStemMargin = 0;
  double rightStemMargin = 0;
  double centerlineDistance = 0;
  double leftInwardForce = 0;
  double rightInwardForce = 0;
  double leftAxisFraction = 0;
  double rightAxisFraction = 0;
  int loadedForceFingers = 0;
};

// All points and forces are in the rigid gripper frame. The left finger is on
// its positive-Y side, so its force on the stem points toward negative Y.
inline PinchDecision EvaluatePinch(
    const PinchSample &left, const PinchSample &right,
    const ignition::math::Vector3d &nearestStemCenterline,
    double leftFingerVelocity, double rightFingerVelocity,
    double now, const PinchLimits &limits)
{
  PinchDecision result;
  result.pairSkew = std::abs(left.time - right.time);
  result.longitudinalSeparation = std::abs(left.point.X() - right.point.X());
  result.verticalSeparation = std::abs(left.point.Z() - right.point.Z());
  result.padGap = left.point.Y() - right.point.Y();
  result.leftStemMargin = left.point.Y() - nearestStemCenterline.Y();
  result.rightStemMargin = nearestStemCenterline.Y() - right.point.Y();
  const auto midpoint = (left.point + right.point) * 0.5;
  result.centerlineDistance = std::hypot(
      midpoint.X() - nearestStemCenterline.X(),
      midpoint.Z() - nearestStemCenterline.Z());
  result.leftInwardForce = -left.fingerForce.Y();
  result.rightInwardForce = right.fingerForce.Y();
  result.leftAxisFraction = std::abs(left.fingerForce.Y()) /
      std::max(left.fingerForce.Length(), 1e-12);
  result.rightAxisFraction = std::abs(right.fingerForce.Y()) /
      std::max(right.fingerForce.Length(), 1e-12);
  const bool leftForceQualifies =
      result.leftInwardForce >= limits.minInwardForce &&
      result.leftAxisFraction >= limits.minForceAxisFraction;
  const bool rightForceQualifies =
      result.rightInwardForce >= limits.minInwardForce &&
      result.rightAxisFraction >= limits.minForceAxisFraction;
  result.loadedForceFingers = static_cast<int>(leftForceQualifies) +
      static_cast<int>(rightForceQualifies);

  if (left.stem != right.stem)
    result.reason = "different_stems";
  else if (left.time < 0 || right.time < 0 ||
           now - left.time > limits.maxContactAge ||
           now - right.time > limits.maxContactAge ||
           result.pairSkew > limits.maxPairSkew)
    result.reason = "stale_or_unpaired_contacts";
  else if (result.longitudinalSeparation > limits.maxLongitudinalSeparation ||
           result.verticalSeparation > limits.maxVerticalSeparation)
    result.reason = "separated_contact_points";
  else if (result.padGap < limits.minPadGap ||
           result.leftStemMargin < limits.minStemSideMargin ||
           result.rightStemMargin < limits.minStemSideMargin)
    result.reason = "stem_not_between_pads";
  else if (result.centerlineDistance > limits.maxCenterlineDistance)
    result.reason = "contacts_off_stem_centerline";
  // Force magnitude and direction remain visible in diagnostics, but do not
  // reject a geometrically valid pinch.
  else if (leftFingerVelocity > limits.maxOpeningSpeed ||
           rightFingerVelocity < -limits.maxOpeningSpeed)
    result.reason = "gripper_opening";
  else
  {
    result.instant = true;
    result.reason = "pinch_geometry_valid";
  }
  return result;
}
}
