#pragma once

#include "simulation/EMSimulation.h"
#include "viz/VizTypes.h"
#include <vector>

namespace sceneio {

void saveScene(const char* path, const coord::EMSimulation& sim,
               const std::vector<coord::EMWave>& waves);

void loadScene(const char* path, coord::EMSimulation& sim,
               std::vector<coord::EMWave>& waves);

} // namespace sceneio
