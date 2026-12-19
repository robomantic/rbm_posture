# rbm_posture

ROS Noetic packages for acquiring, calibrating and mapping posture measurements from instrumented gloves and related hand-posture devices.

The repository combines the original Cyberglove-compatible processing path with the RBM posture calibration and mapping workflow. Legacy calibration and mapping formats remain supported while newer device configurations can use semantic sensor identities, multi-point calibration and graph-based kinematic mapping.

## Packages

### `cyberglove`

ROS interface and calibration support for Cyberglove-compatible posture data.

The calibration path supports:

- legacy two-point linear calibration;
- ordered N-point piecewise-linear calibration;
- raw 12-bit ADC values;
- normal and inverted sensor polarity;
- backward-compatible loading of existing calibration files.

Two-point calibration retains the legacy linear behaviour. N-point calibration adds interior calibration nodes while preserving the outer calibration limits.

### `sr_gui_cyberglove_calibrator`

Interactive RBM Posture Calibration GUI.

The interface provides three related tasks:

- **Calibration**: raw posture-sensor values to calibrated joint quantities;
- **Kinematic Mapping**: calibrated sensor quantities to semantic hand degrees of freedom;
- **HW Ch. Mapping**: physical acquisition channels to semantic sensor identities.

Advanced mapping and editing functions are available in Expert mode. The enlarged hand view provides graphical inspection and editing of sensor placement, kinematic connections and fusion elements.

Calibration files are written transactionally and local recovery/history data are kept outside the committed device configuration.

The original Cyberglove calibration implementation has not been removed and remains in the repository for compatibility with deployments that explicitly use the legacy workflow. The registered current GUI entry opens the RBM Posture Calibration interface.

### `sr_remappers`

Maps calibrated posture measurements to human-hand or Shadow Hand joint representations.

The package supports:

- the established linear mapping-matrix path;
- static abduction and thumb fusion models;
- semantic posture MappingGraph definitions;
- optional MappingGraph shadow comparison;
- optional MappingGraph runtime authority with legacy fallback.

The legacy matrix path remains available and is the compatibility baseline for existing device configurations.

## Device configuration

Device-specific calibration and mapping data are not owned by this repository. They are normally stored by `rbm_launchfiles`, for example:

```text
rbm_launchfiles/config/<serial-number>/
```

Typical posture configuration files include:

```text
posture/bend_calib_cyberglove_names.cal
posture/channel_to_sensor.yaml
posture/glove_to_human.map
posture/hand_properties.yaml
```

Interactive MappingGraph and scene-layout state may additionally be stored in:

```text
~/.ros/rbm_posture/
```

These runtime files should not be confused with serial-number-specific device calibration.

## Build

From the containing catkin workspace:

```bash
catkin build cyberglove sr_gui_cyberglove_calibrator sr_remappers
```

## Tests

Run the package tests with:

```bash
catkin run_tests cyberglove sr_gui_cyberglove_calibrator sr_remappers
catkin_test_results
```

A release or deployment state should not be committed as validated unless the relevant tests pass without failures.

## Integration

For normal RBM device operation, posture acquisition and processing are normally started through the top-level launch files in the `rbm_launchfiles` repository rather than by starting the individual processing nodes manually.

## Compatibility

The project intentionally preserves existing two-point calibration and linear posture-mapping workflows. Newer calibration, channel-mapping and MappingGraph functions extend these paths rather than requiring existing device configurations to be discarded.

## Licence

See `LICENSE`.