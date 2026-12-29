// Per-process registry that shares the layer's GPU costmap with the controller, keyed by LayeredCostmap.
#pragma once

#include <memory>

#include "gpu_costmap/gpu_costmap.hpp"

namespace gpu_costmap
{

void publishSource(const void * key, std::shared_ptr<GpuCostmap> source);
void removeSource(const void * key);
std::shared_ptr<GpuCostmap> findSource(const void * key);

}  // namespace gpu_costmap
