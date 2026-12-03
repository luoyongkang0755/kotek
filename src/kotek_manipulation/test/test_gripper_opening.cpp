#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "kotek_manipulation/gripper_opening.hpp"

using kotek_manipulation::capNamedGripperOpening;

TEST(GripperOpening, CapsEightyMillimetreNamedOpenToSixtyFive)
{
  const auto target = capNamedGripperOpening(0.04, -0.04, 0.065);
  EXPECT_DOUBLE_EQ(target.first, 0.0325);
  EXPECT_DOUBLE_EQ(target.second, -0.0325);
}

TEST(GripperOpening, DefaultPreservesExistingDemo)
{
  const auto target = capNamedGripperOpening(0.04, -0.04, 0.0);
  EXPECT_DOUBLE_EQ(target.first, 0.04);
  EXPECT_DOUBLE_EQ(target.second, -0.04);
}

TEST(GripperOpening, NeverWidensNarrowerTarget)
{
  const auto target = capNamedGripperOpening(0.02, -0.02, 0.065);
  EXPECT_DOUBLE_EQ(target.first, 0.02);
  EXPECT_DOUBLE_EQ(target.second, -0.02);
}

TEST(GripperOpening, PreservesNamedMidpoint)
{
  const auto target = capNamedGripperOpening(0.045, -0.035, 0.065);
  EXPECT_NEAR(target.first + target.second, 0.01, 1e-12);
  EXPECT_NEAR(target.first - target.second, 0.065, 1e-12);
}

TEST(GripperOpening, RejectsInvalidValues)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(capNamedGripperOpening(0.04, -0.04, -1.0), std::invalid_argument);
  EXPECT_THROW(capNamedGripperOpening(0.04, -0.04, nan), std::invalid_argument);
  EXPECT_THROW(capNamedGripperOpening(nan, -0.04, 0.065), std::invalid_argument);
  EXPECT_THROW(capNamedGripperOpening(-0.04, 0.04, 0.065), std::invalid_argument);
}
