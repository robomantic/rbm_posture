/*
 * @file   xml_calibration_parser.h
 * @author Ugo Cupcic <ugo@shadowrobot.com>
 * @date   Tue Apr 27 11:30:41 2010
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
 * @brief  This is a simple xml parser, used to parse the calibration
 * file for the cyberglove.
 * A Calibration file must have this format:
 * <Cyberglove_calibration>
 *   <Joint name="G_ThumbRotate">
 *     <calib raw_value="0.0" calibrated_value="-60"/>
 *     <calib raw_value="0.42" calibrated_value="100"/>
 *   </Joint>
 * </Cyberglove_calibration>
 *
 * The calibration will be used by the glove node to stream coherent
 * angles (and not an uncalibrated sensor value between 0 and 1).
 *
 *
 */

#ifndef CYBERGLOVE_XML_CALIBRATION_PARSER_H_
#define CYBERGLOVE_XML_CALIBRATION_PARSER_H_

// xml parser library
#include <tinyxml.h>
#include <XmlRpcValue.h>
#include <string>
#include <vector>
#include <map>
#include "cyberglove/calibration_pwl.h"

namespace xml_calibration_parser
{
class XmlCalibrationParser
{
public:
  XmlCalibrationParser()
  {
  }
  explicit XmlCalibrationParser(std::string path_to_calibration, float input_normalisation_factor = (1.0f / 4095.0f));
  ~XmlCalibrationParser()
  {
  }

  float get_calibration_value(float position, std::string joint_name);
  bool reload_calibration_from_param();

  typedef cyberglove_calibration::Point Calibration;

  struct JointCalibration
  {
    std::string name;
    std::vector<Calibration> calibrations;
  };

  const std::vector<JointCalibration>& getJointsCalibrations()
  {
    return jointsCalibrations;
  }

protected:
  void parse_calibration_file(TiXmlNode* pParent);
  std::vector<Calibration> parse_joint_attributes(TiXmlNode* pParent);

  /// The vector containing the calibration
  std::vector<JointCalibration> jointsCalibrations;
  // Calibration-file and incoming-topic native values use the same domain.
  // Default is RBM 12-bit counts -> [0,1]; serial CyberGlove explicitly uses 1.0.
  float input_normalisation_factor_ = 1.0f;
  // use a map to easily access the value
  typedef std::map<std::string, std::vector<Calibration> > mapType;
  mapType joints_calibrations_map;

  int build_calibration_table();
  bool from_rosparam(bool check_match_file = false);
  void to_rosparam();


};  // end class XmlCalibrationParser

XmlRpc::XmlRpcValue to_xmlrpc(const xml_calibration_parser::XmlCalibrationParser::Calibration& cal);
XmlRpc::XmlRpcValue
to_xmlrpc(const std::vector<xml_calibration_parser::XmlCalibrationParser::Calibration>& calibrations);
std::vector<xml_calibration_parser::XmlCalibrationParser::Calibration>
from_xmlrpc(const XmlRpc::XmlRpcValue& calib_points);

}  // namespace xml_calibration_parser
#endif  // CYBERGLOVE_XML_CALIBRATION_PARSER_H_
