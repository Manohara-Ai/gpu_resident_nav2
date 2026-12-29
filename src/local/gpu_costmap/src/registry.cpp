#include "gpu_costmap/registry.hpp"

#include <mutex>
#include <unordered_map>

namespace gpu_costmap
{

namespace
{
std::mutex & mtx()
{
  static std::mutex m;
  return m;
}
std::unordered_map<const void *, std::shared_ptr<GpuCostmap>> & table()
{
  static std::unordered_map<const void *, std::shared_ptr<GpuCostmap>> t;
  return t;
}
}  // namespace

void publishSource(const void * key, std::shared_ptr<GpuCostmap> source)
{
  std::lock_guard<std::mutex> lk(mtx());
  table()[key] = std::move(source);
}

void removeSource(const void * key)
{
  std::lock_guard<std::mutex> lk(mtx());
  table().erase(key);
}

std::shared_ptr<GpuCostmap> findSource(const void * key)
{
  std::lock_guard<std::mutex> lk(mtx());
  auto it = table().find(key);
  return it == table().end() ? nullptr : it->second;
}

}  // namespace gpu_costmap
