/*
 * @file   test_calibration.cpp
 * @author Ugo Cupcic <ugo@shadowrobot.com>
 * @date   Tue Mar 29 15:03:12 2011
 *
 *
 * Copyright 2011 Shadow Robot Company Ltd.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation version 2 of the License.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 *
 * @brief  Testing the calibration mapping for the glove.
 *
 *
 */

#include <ros/ros.h>
#include <ros/package.h>
#include <math.h>
#include <cyberglove/xml_calibration_parser.h>
#include <gtest/gtest.h>
#include <string>
#include <vector>

#define TEST_EXPRESSION(a) EXPECT_EQ((a), meval::EvaluateMathExpression(#a))

float epsilon = 0.01f;

xml_calibration_parser::XmlCalibrationParser calib_parser;

TEST(LookupTable, testSimple)
{
  float valtmp;
  valtmp = calib_parser.get_calibration_value(50.0f, "test1");
  EXPECT_TRUE(fabs(valtmp - 50.0f) < epsilon) << "Expected value : 50 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(200.0f, "test1");
  EXPECT_TRUE(fabs(valtmp - 200.0f) < epsilon) << "Expected value : 100 "
                                               << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(0.0f, "test1");
  EXPECT_TRUE(fabs(valtmp - 0.0f) < epsilon) << "Expected value : 0 "
                                             << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(4096.0f, "test1");
  EXPECT_TRUE(fabs(valtmp - 4095.0f) < epsilon) << "Expected value : 999 "
                                                << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(4095.0f, "test1");
  EXPECT_TRUE(fabs(valtmp - 4095.0f) < epsilon) << "Expected value : 999 "
                                                << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(4097.0f, "test1");
  EXPECT_TRUE(fabs(valtmp - 4095.0f) < epsilon) << "Expected value : 999 "
                                                << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(200.0f, "test1");
  EXPECT_TRUE(fabs(valtmp - 200.0f) < epsilon) << "Expected value : 200 "
                                               << "Received value : " << valtmp;
}

TEST(LookupTable, integrity)
{
  std::vector<xml_calibration_parser::XmlCalibrationParser::JointCalibration> myCalib =
      calib_parser.getJointsCalibrations();

  ASSERT_EQ(6, myCalib.size());
  for (unsigned int i = 0; i < 4; ++i)
    EXPECT_EQ(2, myCalib[i].calibrations.size());
  EXPECT_EQ(3, myCalib[4].calibrations.size());
  EXPECT_EQ(4, myCalib[5].calibrations.size());
}

TEST(LookupTable, testCalibNotStartingAtZero)
{
  float valtmp;
  valtmp = calib_parser.get_calibration_value(50.0f, "test2");
  EXPECT_TRUE(fabs(valtmp - 35.0f) < epsilon) << "Expected value : 35 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(100.0f, "test2");
  EXPECT_TRUE(fabs(valtmp - 60.0f) < epsilon) << "Expected value : 60 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(0.0f, "test2");
  EXPECT_TRUE(fabs(valtmp - 10.0f) < epsilon) << "Expected value : 10 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(200.0f, "test2");
  EXPECT_TRUE(fabs(valtmp - 110.0f) < epsilon) << "Expected value : 110 "
                                               << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(4096.0f, "test2");
  EXPECT_TRUE(fabs(valtmp - 2057.5f) < epsilon) << "Expected value : 2057.5 "
                                                << "Received value : " << valtmp;
}

TEST(LookupTable, testRawNotStartingAtZero)
{
  float valtmp;
  valtmp = calib_parser.get_calibration_value(150.0f, "test3");
  EXPECT_TRUE(fabs(valtmp - 35.0f) < epsilon) << "Expected value : 35 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(200.0f, "test3");
  EXPECT_TRUE(fabs(valtmp - 60.0f) < epsilon) << "Expected value : 60 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(100.0f, "test3");
  EXPECT_TRUE(fabs(valtmp - 10.0f) < epsilon) << "Expected value : 10 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(300.0f, "test3");
  EXPECT_TRUE(fabs(valtmp - 110.0f) < epsilon) << "Expected value : 110 "
                                               << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(4096.0f, "test3");
  EXPECT_TRUE(fabs(valtmp - 2007.5f) < epsilon) << "Expected value : 2007.5 "
                                                << "Received value : " << valtmp;
}

TEST(LookupTable, tableNotOrdered)
{
  float valtmp;
  valtmp = calib_parser.get_calibration_value(50.0f, "test4");
  EXPECT_TRUE(fabs(valtmp - 35.0f) < epsilon) << "Expected value : 35 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(100.0f, "test4");
  EXPECT_TRUE(fabs(valtmp - 10.0f) < epsilon) << "Expected value : 10 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(0.0f, "test4");
  EXPECT_TRUE(fabs(valtmp - 60.0f) < epsilon) << "Expected value : 60 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(200.0f, "test4");
  EXPECT_TRUE(fabs(valtmp + 40.0f) < epsilon) << "Expected value : -40 "
                                              << "Received value : " << valtmp;

  valtmp = calib_parser.get_calibration_value(4096.0f, "test4");
  EXPECT_TRUE(fabs(valtmp + 1987.5f) < epsilon) << "Expected value : -1987.5 "
                                                << "Received value : " << valtmp;
}

TEST(LookupTable, ThreeNodePiecewiseAndClamp)
{
  EXPECT_NEAR(0.0f, calib_parser.get_calibration_value(0.0f, "three_ascending"), epsilon);
  EXPECT_NEAR(0.0f, calib_parser.get_calibration_value(100.0f, "three_ascending"), epsilon);
  EXPECT_NEAR(20.0f, calib_parser.get_calibration_value(150.0f, "three_ascending"), epsilon);
  EXPECT_NEAR(45.0f, calib_parser.get_calibration_value(300.0f, "three_ascending"), epsilon);
  EXPECT_NEAR(50.0f, calib_parser.get_calibration_value(4095.0f, "three_ascending"), epsilon);
}

TEST(LookupTable, DescendingFourNodeAndTerminalCompression)
{
  EXPECT_NEAR(45.0f, calib_parser.get_calibration_value(4095.0f, "four_descending"), epsilon);
  EXPECT_NEAR(44.5f, calib_parser.get_calibration_value(350.0f, "four_descending"), epsilon);
  EXPECT_NEAR(42.0f, calib_parser.get_calibration_value(250.0f, "four_descending"), epsilon);
  EXPECT_NEAR(20.0f, calib_parser.get_calibration_value(150.0f, "four_descending"), epsilon);
  EXPECT_NEAR(0.0f, calib_parser.get_calibration_value(0.0f, "four_descending"), epsilon);
}

TEST(LookupTable, LegacyNormalisedSerialAdapter)
{
  const std::string path = ros::package::getPath("cyberglove") +
                           "/test/cyberglove_normalised_test.cal";
  xml_calibration_parser::XmlCalibrationParser legacy(path, 1.0f);
  EXPECT_NEAR(10.0f, legacy.get_calibration_value(0.25f, "legacy_serial"), epsilon);
  EXPECT_NEAR(30.0f, legacy.get_calibration_value(0.50f, "legacy_serial"), epsilon);
  EXPECT_NEAR(50.0f, legacy.get_calibration_value(0.75f, "legacy_serial"), epsilon);
}

// Run all the tests that were declared with TEST()
int main(int argc, char** argv)
{
  // The parser publishes calibration parameters during construction.
  // Initialise ROS first so ros::param uses the rostest master URI.
  ros::init(argc, argv, "test_cyberglove_calibration");
  testing::InitGoogleTest(&argc, argv);

  std::string path_to_calibration = ros::package::getPath("cyberglove") + "/test/cyberglove_test.cal";
  calib_parser = xml_calibration_parser::XmlCalibrationParser(path_to_calibration);
  return RUN_ALL_TESTS();
}
