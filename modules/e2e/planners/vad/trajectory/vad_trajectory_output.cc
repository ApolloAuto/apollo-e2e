#include "modules/e2e/planners/vad/trajectory/vad_trajectory_output.h"

#include "cyber/plugin_manager/plugin_manager.h"

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(
    apollo::perception::camera::VadTrajectoryOutput,
    apollo::perception::camera::BaseE2EOutput)
