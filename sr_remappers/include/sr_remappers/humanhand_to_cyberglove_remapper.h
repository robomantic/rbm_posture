/**
 * @file   shadowhand_to_cyberglove_remapper.h
 * @author Ugo Cupcic <ugo@shadowrobot.com>, Contact <contact@shadowrobot.com>
 * @date   Thu May 13 09:44:52 2010
 *
 * @author Guillaume Walck <gwalck@techfak.uni-bielefeld.de>
 * @date   Fri Apr 28 10:20 2010
*
* Copyright 2011 Shadow Robot Company Ltd.
*
* This program is free software: you can redistribute it and/or modify it
* under the terms of the GNU General Public License as published by the Free
* Software Foundation, either version 2 of the License, or (at your option)
* any later version.
*
* This program is distributed in the hope that it will be useful, but WITHOUT
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
* FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
* more details.
*
* You should have received a copy of the GNU General Public License along
* with this program.  If not, see <http://www.gnu.org/licenses/>.
*
 * @brief This program remaps the cyberglove joint information to 
 * joint_states in of a human hand display
 *
 *
 */

#ifndef   	HUMANHAND_TO_CYBERGLOVE_REMAPPER_H_
# define   	HUMANHAND_TO_CYBERGLOVE_REMAPPER_H_

//messages
#include <sensor_msgs/JointState.h>
#include <string>
#include "sr_remappers/calibration_parser.h"
#include "sr_remappers/posture_mapping_runtime.h"

using namespace ros;

namespace humanhand_to_cyberglove_remapper{

/**
 * This program remaps the cyberglove joint information to 
 * joint_states in of a human hand display
 */
class HumanhandToCybergloveRemapper
{
 public:
  /**
   * Init the publisher / subscriber, the joint names, read the calibratin matrix
   */
  HumanhandToCybergloveRemapper();
  ~HumanhandToCybergloveRemapper(){};
 private:
  /**
   * Number of joints in the hand
   */
  static const unsigned int number_hand_joints;

  sensor_msgs::JointState js_msg;
  sensor_msgs::JointState derived_msg;
  sensor_msgs::JointState mapping_graph_shadow_msg;

  /**
   * Init the vector containing the joints names
   *
   */
  void init_names();
  /// ROS node handles
  NodeHandle node, n_tilde;
  /// select the historical compatibility mode inside relative_abduction_v1
  bool legacy_abduction;
  /// named abduction fusion model
  std::string abduction_fusion_model;
  /// named thumb CMC/TM fusion model
  std::string thumb_fusion_model;
  /// thumb opposition coupling parameters (semantic rotation prior)
  double thumb_rotation_flex_gain;
  double thumb_rotation_abd_gain;
  double thumb_rotation_limit_deg;
  /// limit or not the abduction
  double abduction_max;
  /// D132/D133 compiled YAML MappingGraph runtime. Shadow comparison and
  /// publication authority are independent opt-in behaviours using the same
  /// validated/bound evaluator.
  bool mapping_graph_shadow_enabled;
  bool mapping_graph_authority_enabled;
  bool mapping_graph_runtime_configured;
  bool mapping_graph_runtime_bound;
  double mapping_graph_shadow_tolerance_deg;
  unsigned long long mapping_graph_shadow_samples;
  unsigned long long mapping_graph_shadow_mismatches;
  double mapping_graph_shadow_max_error_deg;
  ros::WallTime mapping_graph_shadow_last_diagnostics;
  unsigned long long mapping_graph_authority_graph_samples;
  unsigned long long mapping_graph_authority_fallback_samples;
  ros::WallTime mapping_graph_authority_last_diagnostics;
  // D143B2 operator-preview control.  The preview authority is deliberately
  // lease based: if the GUI disappears, the lease expires and D133 shadow
  // equivalence/fallback behaviour resumes automatically.
  bool mapping_graph_operator_authorized_requested;
  bool mapping_graph_operator_authorized_effective;
  double mapping_graph_operator_lease_until_wall;
  int mapping_graph_reload_generation_requested;
  int mapping_graph_reload_generation_loaded;
  ros::WallTime mapping_graph_control_last_poll;
  sr_remappers::mapping::PostureMappingRuntime mapping_graph_runtime;
  sr_remappers::mapping::PostureMappingRuntime mapping_graph_pre_preview_runtime;
  bool mapping_graph_pre_preview_available;
  bool mapping_graph_pre_preview_configured;
  bool mapping_graph_pre_preview_bound;
  int mapping_graph_pre_preview_generation;
  /// bool storing if finger abduction jointnames were found
  bool finger_abduction_jointnames_found;
  /// bool storing if thumb fusion input names were found
  bool thumb_jointnames_found;
  /// Vector containing all the joints names for the shadowhand.
  std::vector<std::string> joints_names;
  /// subscriber to the jointstates topic from the cyberglove
  Subscriber cyberglove_jointstates_sub;
  ///publish to the shadowhand joint_states topic
  Publisher js_pub;
  /// semantic derived/fusion outputs for diagnostics and future mapping GUI
  Publisher derived_pub;
  /// read-only graph-shadow output; never drives RViz in D132
  Publisher mapping_graph_shadow_pub;
  ///the calibration parser containing the mapping matrix
  CalibrationParser* calibration_parser;
  /// map storing indices of abduction
  std::map<std::string, unsigned int> abduction_indices;
  /// map storing indices of thumb-base fusion inputs
  std::map<std::string, unsigned int> thumb_indices;

  /////////////////
  //  CALLBACKS  //
  /////////////////

  /**
   * process the joint_states callback: receives the message from the cyberglove node, remap it to the Dextrous hand and
   * publish this message on a given topic
   *
   * @param msg the joint_states message
   */
  void jointstatesCallback(const sensor_msgs::JointStateConstPtr& msg);

  /**
   * process the joint_states callback for the finger abductions: processes the message from the cyberglove node, remap it to the Dextrous hand J4s
   * It overwrites whatever was written for the J4s by the calibration parser get_remapped_vector
   *
   * @param msg the joint_states message
   * @param vect the vector where the result is written (only J4s are written)
   */
  void getAbductionJoints( const sensor_msgs::JointStateConstPtr& msg, std::vector<double>& vect);

  /** Apply the explicit two-sensor to three-semantic-DoF thumb-base fusion. */
  void getThumbJoints(const sensor_msgs::JointStateConstPtr& msg, std::vector<double>& vect);

  /** Load and validate the imported YAML graph from the private ROS parameter tree. */
  void configureMappingGraphRuntime();

  /**
   * D143B2: poll the private operator-preview control parameters at low rate.
   * A generation change atomically validates/configures a candidate runtime;
   * failure leaves the previously loaded runtime untouched.
   */
  void pollMappingGraphControl();

  /** Configure one candidate from ~mapping_graph without mutating live state. */
  bool buildMappingGraphRuntimeCandidate(
      sr_remappers::mapping::PostureMappingRuntime* candidate,
      sr_remappers::mapping::RuntimeGraphDefinition* definition,
      std::string* error);

  /**
   * Evaluate the graph once on the calibrated sample.  When D132 shadow mode is
   * enabled this also compares/publishes the shadow result.  Returns true only
   * when a complete graph output suitable for D133 authority is available.
   */
  bool evaluateMappingGraph(const sensor_msgs::JointStateConstPtr& msg,
                            const std::vector<double>& legacy_output,
                            std::vector<double>* graph_output,
                            std::string* failure_reason,
                            bool* shadow_match);

  /** Publish low-rate D132 comparison counters to the private parameter namespace. */
  void updateMappingGraphShadowDiagnostics(const std::string& status);

  /** Publish low-rate D133 authority/fallback diagnostics. */
  void updateMappingGraphAuthorityDiagnostics(const std::string& status,
                                              const std::string& published_source,
                                              const std::string& fallback_reason);

}; // end class

} //end namespace

#endif 	    /* !HUMANHAND_TO_CYBERGLOVE_REMAPPER_H_ */
