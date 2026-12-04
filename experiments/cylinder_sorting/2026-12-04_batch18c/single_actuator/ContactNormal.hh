#pragma once

#include <cmath>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/ContactSensorData.hh>

namespace bench {
inline double ContactNormal(const gz::sim::EntityComponentManager &ecm,
                            gz::sim::Entity pad) {
  const auto *component = ecm.Component<gz::sim::components::ContactSensorData>(pad);
  double projectedForce = 0.0;
  if (!component) return projectedForce;
  for (const auto &contact : component->Data().contact()) {
    const bool first = contact.collision1().id() == pad;
    if (!first && contact.collision2().id() != pad) continue;
    for (int k = 0; k < contact.wrench_size() && k < contact.normal_size(); ++k) {
      const auto &wrench = contact.wrench(k);
      const auto &force = (first ? wrench.body_1_wrench() : wrench.body_2_wrench()).force();
      const auto &normal = contact.normal(k);
      projectedForce += std::abs(force.x()*normal.x() + force.y()*normal.y() +
                                 force.z()*normal.z());
    }
  }
  return projectedForce;
}
}  // namespace bench
