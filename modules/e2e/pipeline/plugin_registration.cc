#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/e2e/pipeline/multi_camera_input.h"
#include "modules/e2e/pipeline/ego_trajectory_output.h"

// Keep registration out of reusable headers and stage implementations. A
// legacy alias may reuse a stage without registering it from a second library.
CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(
    apollo::perception::camera::MultiCameraInput,
    apollo::perception::camera::BaseE2EInput)
CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(
    apollo::perception::camera::EgoTrajectoryOutput,
    apollo::perception::camera::BaseE2EOutput)
