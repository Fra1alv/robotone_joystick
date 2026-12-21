/**
 * Copyright (C) 2026 A. Freire
 *
 * This file is part of RobotOne
 *
 * RobotOne is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * RobotOne is distributed in the hope that it will be useful
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with RobotOne.  If not, see <http://www.gnu.org/licenses/>.
 *
 * @file test_scale_axis.cpp
 * @brief Tests of the deadzone and scaling of one axis value
 *
 */
#include <gtest/gtest.h>

#include <cmath>

#include "robotone_joystick/robotone_joystick.hpp"

using robotone::teleop::ScaleAxis;

TEST(ScaleAxis, CentreAndDeadzoneGiveZero)
{
  EXPECT_DOUBLE_EQ(ScaleAxis(0, 0.05), 0.0);
  // 5 % of 32767 is 1638.35: everything up to 1638 is inside
  EXPECT_DOUBLE_EQ(ScaleAxis(1638, 0.05), 0.0);
  EXPECT_DOUBLE_EQ(ScaleAxis(-1638, 0.05), 0.0);
  EXPECT_NE(ScaleAxis(1639, 0.05), 0.0);
}

TEST(ScaleAxis, FullTravelReachesOneWithTheSignTurned)
{
  // The device gives negative values for forward and left: they come out positive
  EXPECT_DOUBLE_EQ(ScaleAxis(-32767, 0.05), 1.0);
  EXPECT_DOUBLE_EQ(ScaleAxis(32767, 0.05), -1.0);
}

TEST(ScaleAxis, NeverLeavesTheRange)
{
  // -32768 is one step more than the full travel
  EXPECT_DOUBLE_EQ(ScaleAxis(-32768, 0.05), 1.0);
  EXPECT_DOUBLE_EQ(ScaleAxis(-32768, 0.0), 1.0);
}

TEST(ScaleAxis, HalfWayIsStretchedOverTheRest)
{
  // Half way between the edge of the deadzone and the end gives a half
  const double dead = 0.05 * 32767.0;
  const int half = static_cast<int>(std::lround(dead + (32767.0 - dead) / 2.0));
  EXPECT_NEAR(ScaleAxis(half, 0.05), -0.5, 1e-4);
  EXPECT_NEAR(ScaleAxis(-half, 0.05), 0.5, 1e-4);
}

TEST(ScaleAxis, WithoutDeadzoneItIsAPlainScale)
{
  EXPECT_NEAR(ScaleAxis(16384, 0.0), -0.5, 1e-4);
  EXPECT_DOUBLE_EQ(ScaleAxis(1, 0.0), -1.0 / 32767.0);
}

TEST(ScaleAxis, LargeDeadzoneStaysFinite)
{
  EXPECT_DOUBLE_EQ(ScaleAxis(100, 0.99), 0.0);
  EXPECT_TRUE(std::isfinite(ScaleAxis(32767, 0.99)));
  EXPECT_DOUBLE_EQ(ScaleAxis(32767, 0.99), -1.0);
}
