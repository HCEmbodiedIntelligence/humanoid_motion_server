#pragma once

#include <cstddef>
#include <memory>
#include <vector>

namespace hc::collision {

// hpp-fcl uses an array. Coal 3 owns the same vertices in a shared vector.
template <typename T>
const T& mesh_vertex(const T* vertices, std::size_t index) {
  return vertices[index];
}

template <typename T, typename Allocator>
const T& mesh_vertex(const std::shared_ptr<std::vector<T, Allocator>>& vertices,
                     std::size_t index) {
  return vertices->at(index);
}

}  // namespace hc::collision
