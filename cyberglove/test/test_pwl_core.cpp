/* Copyright 2026 Robomantic / Gereon Buescher. SPDX-License-Identifier: GPL-2.0-only */
#include <gtest/gtest.h>
#include "cyberglove/calibration_pwl.h"
#include <limits>
#include <vector>
using cyberglove_calibration::Point;
using cyberglove_calibration::evaluate;
using cyberglove_calibration::validate;
TEST(PwlCore, TwoNodeLegacyExtrapolation) {
 const std::vector<Point> p{{0.25f, 10.f},{0.50f,60.f}};
 EXPECT_FLOAT_EQ(10.f,evaluate(p,0.25f)); EXPECT_FLOAT_EQ(35.f,evaluate(p,0.375f));
 EXPECT_FLOAT_EQ(-40.f,evaluate(p,0.f)); EXPECT_FLOAT_EQ(160.f,evaluate(p,1.f));
 EXPECT_FLOAT_EQ(160.f,evaluate(p,2.f));
}
TEST(PwlCore, ArbitraryNAndSoftTerminalClamp) {
 const std::vector<Point> p{{0.1f,0.f},{0.2f,40.f},{0.3f,44.f},{0.4f,45.f}};
 EXPECT_FLOAT_EQ(0.f,evaluate(p,0.f)); EXPECT_FLOAT_EQ(20.f,evaluate(p,0.15f));
 EXPECT_NEAR(42.f,evaluate(p,0.25f),1e-5); EXPECT_NEAR(44.5f,evaluate(p,0.35f),1e-5);
 EXPECT_FLOAT_EQ(45.f,evaluate(p,1.f));
}
TEST(PwlCore, ReversedPolarity) {
 const std::vector<Point> p{{0.4f,45.f},{0.3f,44.f},{0.2f,40.f},{0.1f,0.f}};
 EXPECT_FLOAT_EQ(0.f,evaluate(p,0.f)); EXPECT_NEAR(20.f,evaluate(p,0.15f),1e-5);
 EXPECT_FLOAT_EQ(45.f,evaluate(p,1.f));
}
TEST(PwlCore, InvalidNodes) {
 EXPECT_THROW(validate({{0.1f,0.f}}),std::invalid_argument);
 EXPECT_THROW(validate({{0.1f,0.f},{0.1f,1.f}}),std::invalid_argument);
 EXPECT_THROW(validate({{0.1f,0.f},{0.3f,1.f},{0.2f,2.f}}),std::invalid_argument);
 EXPECT_THROW(validate({{-0.1f,0.f},{0.5f,1.f}}),std::invalid_argument);
 EXPECT_THROW(validate({{0.f,0.f},{1.01f,1.f}}),std::invalid_argument);
 EXPECT_THROW(validate({{0.f,0.f},{0.5f,std::numeric_limits<float>::quiet_NaN()}}),std::invalid_argument);
 EXPECT_THROW(evaluate({{0.f,0.f},{1.f,1.f}},std::numeric_limits<float>::infinity()),std::invalid_argument);
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
