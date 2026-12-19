/*
 * @file   xml_calibration_parser.cpp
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

#include <ros/ros.h>
#include "cyberglove/xml_calibration_parser.h"
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>
#include <exception>

namespace xml_calibration_parser
{
/*
 * The constructor: parses the given file and stores the calibration
 * in the vector std::vector<JointCalibration> jointsCalibrations.
 *
 * @param path_to_calibration the path to the xml calibration
 * file. Please note that it is best to use ros parameters to set
 * the path in your code calling this constructor.
 */
XmlCalibrationParser::XmlCalibrationParser(std::string path_to_calibration, float input_normalisation_factor)
  : input_normalisation_factor_(input_normalisation_factor)
{
  if (!std::isfinite(input_normalisation_factor_) || input_normalisation_factor_ <= 0.0f)
    throw std::invalid_argument("Invalid calibration input scaling");
  TiXmlDocument doc(path_to_calibration.c_str());
  bool loadOkay = doc.LoadFile();
  if (loadOkay)
  {
    ROS_DEBUG("loading calibration %s", path_to_calibration.c_str());
    parse_calibration_file(doc.RootElement());
    if (build_calibration_table() == 0)
      to_rosparam();
  }
  else
  {
    ROS_ERROR("Failed to load file \"%s\"", path_to_calibration.c_str());
  }
}

bool XmlCalibrationParser::reload_calibration_from_param()
{
  const std::vector<JointCalibration> previous = jointsCalibrations;
  if (!from_rosparam(false))
    return false;
  if (build_calibration_table() == 0)
    return true;
  jointsCalibrations = previous;
  return false;
}

/*
 * Parses the calibration file and retreive the full calibration for
 * the cyberglove.
 *
 * @param pParent The parent node (Cyberglove_calibration)
 * containing all the xml tree.
 */
void XmlCalibrationParser::parse_calibration_file(TiXmlNode* pParent)
{
  if (!pParent)
    return;

  TiXmlElement* child = pParent->FirstChildElement("Joint");

  // no Joint elements => error
  if (!child)
  {
    ROS_ERROR("The calibration file seems to be broken: there's no Joint elements.");
    return;
  }

  bool has_sibling = true;
  while (has_sibling)
  {
    // a Joint element was found
    XmlCalibrationParser::JointCalibration joint_calib;
    joint_calib.name = child->Attribute("name");

    joint_calib.calibrations = parse_joint_attributes(child);

    jointsCalibrations.push_back(joint_calib);

    // get the next Joint element
    child = child->NextSiblingElement("Joint");
    // no more Joint elements => stop
    if (!child)
    {
      has_sibling = false;
    }
  }
}

/*
 * Parses the Joint element of the calibration file.
 *
 * @param pParent a Joint element
 *
 * @return the calibration values for this Joint.
 */
std::vector<XmlCalibrationParser::Calibration> XmlCalibrationParser::parse_joint_attributes(TiXmlNode* pParent)
{
  std::vector<XmlCalibrationParser::Calibration> calibrations;

  TiXmlElement* child = pParent->FirstChildElement("calib");

  // no Joint elements => error
  if (!child)
  {
    ROS_ERROR("The calibration file seems to be broken: there's no calibration elements.");
    return calibrations;
  }
  bool has_sibling = true;

  while (has_sibling)
  {
    // a Joint element was found
    XmlCalibrationParser::Calibration calib;
    float fval;
    bool valid = true;

    // get the raw-value
    if (child->QueryFloatAttribute("raw_value", &fval) == TIXML_SUCCESS)
      calib.raw_value = fval;
    else
    {
      ROS_ERROR("The calibration file has an invalid raw_value attribute.");
      valid = false;
    }

    // get the calibrated-value
    if (child->QueryFloatAttribute("calibrated_value", &fval) == TIXML_SUCCESS)
      calib.calibrated_value = fval;
    else
    {
      ROS_ERROR("The calibration file has an invalid calibrated_value attribute.");
      valid = false;
    }

    // add the calibration to the vector
    if (valid)
      calibrations.push_back(calib);

    // get the next Joint element
    child = child->NextSiblingElement("calib");
    // no more Joint elements => stop
    if (!child)
      has_sibling = false;
  }

  return calibrations;
}

/* Normalise the calibrated input coordinates at the parser boundary.
 * Direct evaluation avoids lookup-table discretisation,
 * and upper-index rounding errors. Commit the whole map atomically.
 */
int XmlCalibrationParser::build_calibration_table()
{
  mapType proposed;
  try
  {
    for (size_t i = 0; i < jointsCalibrations.size(); ++i)
    {
      const JointCalibration& joint = jointsCalibrations[i];
      std::vector<Calibration> normalised_nodes = joint.calibrations;
      for (size_t k = 0; k < normalised_nodes.size(); ++k)
        normalised_nodes[k].raw_value *= input_normalisation_factor_;
      cyberglove_calibration::validate(normalised_nodes);
      if (!proposed.insert(std::make_pair(joint.name, normalised_nodes)).second)
        throw std::invalid_argument("Duplicate calibration sensor name");
    }
  }
  catch (const std::exception& error)
  {
    ROS_ERROR("Invalid calibration: %s", error.what());
    return -1;
  }
  joints_calibrations_map.swap(proposed);
  return 0;
}

void XmlCalibrationParser::to_rosparam()
{
  // TinyXml cannot produce a string from the xml, so we create from the struct
  // calibration_param.fromXml(doc.RootElement());
  XmlRpc::XmlRpcValue calibration_param;
  for (size_t index_calib = 0; index_calib < jointsCalibrations.size(); ++index_calib)
  {
    if (jointsCalibrations[index_calib].calibrations.size() >= 2)  // ignore invalid calibs
    {
      calibration_param[jointsCalibrations[index_calib].name] =
          xml_calibration_parser::to_xmlrpc(jointsCalibrations[index_calib].calibrations);
    }
  }
  ros::param::set("cyberglove/calibration", calibration_param);
}

/*
 * read calibration values from ros param
 *
 * @param check_match_file if true, checks if existing calib (loaded from file
 * matches in size with the one loaded from param, overwrite only if matches)
 *
 * @return true if successful
 */
bool XmlCalibrationParser::from_rosparam(bool check_match_file)
{
  if (ros::param::has("cyberglove/calibration"))
  {
    XmlRpc::XmlRpcValue calib_param;
    ros::param::get("cyberglove/calibration", calib_param);

    if (calib_param.getType() == XmlRpc::XmlRpcValue::TypeStruct)
    {
      std::vector<JointCalibration> tmp_jointsCalibrations;
      for (auto it = calib_param.begin(); it != calib_param.end(); ++it)
      {
        // a Joint element was found
        XmlCalibrationParser::JointCalibration joint_calib;
        joint_calib.name = static_cast<std::string>(it->first);
        // clear from past loops
        joint_calib.calibrations.clear();
        joint_calib.calibrations = from_xmlrpc(calib_param[joint_calib.name]);
        // only consider calib with more than 1 calib point
        if (joint_calib.calibrations.size() > 1)
          tmp_jointsCalibrations.push_back(joint_calib);
      }

      if (check_match_file)
      {
        if (tmp_jointsCalibrations.size() == jointsCalibrations.size())
        {
          jointsCalibrations.clear();
          jointsCalibrations = tmp_jointsCalibrations;
          return true;
        }
        else
        {
          ROS_WARN_STREAM(
              "calibration found on rosparam server but sizes do not match with calib file : "
              " param joints="
              << tmp_jointsCalibrations.size() << " file joints=" << jointsCalibrations.size());
        }
      }
      else
      {
        jointsCalibrations.clear();
        jointsCalibrations = tmp_jointsCalibrations;
        return true;
      }
    }
    else
      ROS_WARN("param cyberglove/calibration not a struct");
  }
  else
  {
    ROS_WARN("param cyberglove/calibration not found");
  }
  return false;
}

float XmlCalibrationParser::get_calibration_value(float position, std::string joint_name)
{
  mapType::const_iterator iter = joints_calibrations_map.find(joint_name);
  if (iter == joints_calibrations_map.end())
  {
    ROS_ERROR_ONCE("%s was not found in the calibration file", joint_name.c_str());
    return 1.0f;
  }
  try
  {
    return cyberglove_calibration::evaluate(iter->second, position * input_normalisation_factor_);
  }
  catch (const std::exception& error)
  {
    ROS_ERROR_THROTTLE(5.0, "Invalid calibration input: %s", error.what());
    return 1.0f;
  }
}

XmlRpc::XmlRpcValue to_xmlrpc(const xml_calibration_parser::XmlCalibrationParser::Calibration& cal)
{
  XmlRpc::XmlRpcValue xmlrpc_cal;
  xmlrpc_cal.setSize(2);
  xmlrpc_cal[0] = cal.raw_value;
  xmlrpc_cal[1] = cal.calibrated_value;
  return xmlrpc_cal;
}

XmlRpc::XmlRpcValue
to_xmlrpc(const std::vector<xml_calibration_parser::XmlCalibrationParser::Calibration>& calibrations)
{
  XmlRpc::XmlRpcValue xmlrpc_cal_vec;
  xmlrpc_cal_vec.setSize(calibrations.size());
  for (unsigned int i = 0; i < calibrations.size(); ++i)
  {
    xmlrpc_cal_vec[i] = xml_calibration_parser::to_xmlrpc(calibrations[i]);
  }
  return xmlrpc_cal_vec;
}

std::vector<xml_calibration_parser::XmlCalibrationParser::Calibration>
from_xmlrpc(const XmlRpc::XmlRpcValue& calib_points)
{
  std::vector<xml_calibration_parser::XmlCalibrationParser::Calibration> calibrations;
  if (calib_points.getType() == XmlRpc::XmlRpcValue::TypeArray)
  {
    // for each calib point
    for (size_t i = 0; i < calib_points.size(); ++i)
    {
      xml_calibration_parser::XmlCalibrationParser::Calibration calibration;
      const XmlRpc::XmlRpcValue& calib_values = calib_points[i];
      if (calib_values.getType() == XmlRpc::XmlRpcValue::TypeArray)
      {
        if (calib_values.size() == 2)
        {
          calibration.raw_value = (double)calib_values[0];
          calibration.calibrated_value = (double)calib_values[1];
          calibrations.push_back(calibration);
        }
      }
    }
  }
  else
    ROS_WARN("calibration point not an Array");
  return calibrations;
}
}  // namespace xml_calibration_parser
