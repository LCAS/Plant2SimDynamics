#include "pinch_classifier.hh"

#include <cassert>
#include <iostream>
#include <stdexcept>

static void Require(bool condition, const char *caseName)
{
  if (!condition)
    throw std::runtime_error(caseName);
}

int main()
{
  using ignition::math::Vector3d;
  plant2sim::PinchLimits limits;
  plant2sim::PinchSample left{"stem_1", 1.0,
      Vector3d(0.045, 0.003, 0), Vector3d(0, -1, 0)};
  plant2sim::PinchSample right{"stem_1", 1.0,
      Vector3d(0.046, -0.003, 0), Vector3d(0, 1, 0)};
  const Vector3d centerline(0.0455, 0, 0);
  auto evaluate = [&]() {
    return plant2sim::EvaluatePinch(left, right, centerline, 0, 0, 1.001, limits);
  };
  Require(evaluate().instant, "true pinch");

  right.stem = "stem_2";
  Require(evaluate().reason == "different_stems", "different stems");
  right.stem = "stem_1";
  right.point.X(0.060);
  Require(evaluate().reason == "separated_contact_points", "separated points");
  right.point.X(0.046);
  right.point.Y(0.005);
  Require(evaluate().reason == "stem_not_between_pads", "one-sided contact");
  right.point.Y(-0.003);
  Require(plant2sim::EvaluatePinch(left, right, Vector3d(0.0455, 0.006, 0),
      0, 0, 1.001, limits).reason == "stem_not_between_pads", "stem outside jaws");
  right.fingerForce.Set(0, -1, 0);
  Require(evaluate().instant && evaluate().loadedForceFingers == 1,
      "one loaded finger is sufficient");
  left.fingerForce.Set(0, 0, 0);
  right.fingerForce.Set(1, 0.1, 0);
  Require(evaluate().instant, "force direction is diagnostic only");
  left.fingerForce.Set(0, -1, 0);
  right.fingerForce.Set(0, 1, 0);
  Require(plant2sim::EvaluatePinch(left, right, centerline, 0.01, 0, 1.001,
      limits).reason == "gripper_opening", "left opening");
  Require(plant2sim::EvaluatePinch(left, right, centerline, 0, -0.01, 1.001,
      limits).reason == "gripper_opening", "right opening");
  right.time = 0.9;
  Require(evaluate().reason == "stale_or_unpaired_contacts", "stale contacts");

  std::cout << "PINCH_CLASSIFIER_TEST_PASS" << std::endl;
}
