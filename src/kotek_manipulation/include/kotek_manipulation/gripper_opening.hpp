#ifndef KOTEK_MANIPULATION__GRIPPER_OPENING_HPP_
#define KOTEK_MANIPULATION__GRIPPER_OPENING_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace kotek_manipulation
{

// Cap the total opening, retaining the named target's midpoint. Zero disables
// the opt-in cap. See docs/pick_place_05_validation.md: the SRDF named "open"
// target bypassed gripper_open and requested 80 mm from a 68.67 mm real jaw.
inline std::pair<double, double> capNamedGripperOpening(
  double left, double right, double maximum_width)
{
  if (!std::isfinite(left) || !std::isfinite(right) ||
    !std::isfinite(maximum_width) || maximum_width < 0.0 || left < right)
  {
    throw std::invalid_argument("invalid named gripper opening or width cap");
  }
  if (maximum_width == 0.0 || left - right <= maximum_width) {
    return {left, right};
  }
  const double midpoint = (left + right) / 2.0;
  return {midpoint + maximum_width / 2.0, midpoint - maximum_width / 2.0};
}

}  // namespace kotek_manipulation

#endif  // KOTEK_MANIPULATION__GRIPPER_OPENING_HPP_
