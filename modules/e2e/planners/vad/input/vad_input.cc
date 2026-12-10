#include "modules/e2e/planners/vad/input/vad_input.h"

#include "cyber/plugin_manager/plugin_manager.h"

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::perception::camera::VadInput,
                                     apollo::perception::camera::BaseE2EInput)
