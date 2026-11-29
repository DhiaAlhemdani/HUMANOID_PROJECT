#include "legged_robot_mpc_controller/mpc/wb_id/cost/WbIdDoubleSupportVerticalVelocityCost.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ocs2::humanoid {

WbIdDoubleSupportVerticalVelocityCost::WbIdDoubleSupportVerticalVelocityCost(ContactFlagsFn contactFlags, EventTimesFn eventTimes,
                                                                             size_t stateDim, size_t vzIndex, scalar_t weight,
                                                                             scalar_t window)
    : contactFlags_(std::move(contactFlags)),
      eventTimes_(std::move(eventTimes)),
      stateDim_(stateDim),
      vzIndex_(vzIndex),
      weight_(weight),
      window_(window) {
  if (!contactFlags_) {
    throw std::invalid_argument("[WbIdDoubleSupportVerticalVelocityCost] the contact-flags callable is empty");
  }
  if (!std::isfinite(weight) || weight <= 0.0) {
    throw std::invalid_argument(
        "[WbIdDoubleSupportVerticalVelocityCost] weight must be finite and > 0 (the interface skips registration at 0)");
  }
  if (!std::isfinite(window) || window < 0.0) {
    throw std::invalid_argument("[WbIdDoubleSupportVerticalVelocityCost] window must be finite and >= 0 (0 = whole DS)");
  }
  if (window > 0.0 && !eventTimes_) {
    throw std::invalid_argument("[WbIdDoubleSupportVerticalVelocityCost] a touchdown window needs the event-times callable");
  }
  if (vzIndex >= stateDim) {
    throw std::invalid_argument("[WbIdDoubleSupportVerticalVelocityCost] the vz state index is outside the state");
  }
}

bool WbIdDoubleSupportVerticalVelocityCost::isActive(scalar_t time) const {
  const contact_flag_t flags = contactFlags_(time);
  return flags[0] && flags[1];
}

scalar_t WbIdDoubleSupportVerticalVelocityCost::effectiveWeight(scalar_t time) const {
  if (!isActive(time)) {
    return 0.0;
  }
  if (!(window_ > 0.0)) {
    return weight_;
  }
  scalar_t entryTime = 0.0;
  if (!touchdownEntry(time, eventTimes_(), contactFlags_, entryTime)) {
    return 0.0;  // no single -> double entry behind this node (e.g. standing): nothing to window.
  }
  return weight_ * windowScale(time - entryTime, window_);
}

bool WbIdDoubleSupportVerticalVelocityCost::touchdownEntry(scalar_t time, const std::vector<scalar_t>& eventTimes,
                                                           const ContactFlagsFn& contactFlags, scalar_t& entryTime) {
  if (eventTimes.empty()) {
    return false;
  }
  const auto next = std::upper_bound(eventTimes.begin(), eventTimes.end(), time);
  if (next == eventTimes.begin()) {
    return false;  // before the first event: the mode has no recorded entry.
  }
  entryTime = *(next - 1);
  const contact_flag_t now = contactFlags(time);
  const contact_flag_t before = contactFlags(entryTime - 1e-9);
  const int beforeCount = (before[0] ? 1 : 0) + (before[1] ? 1 : 0);
  return now[0] && now[1] && beforeCount == 1;
}

scalar_t WbIdDoubleSupportVerticalVelocityCost::windowScale(scalar_t sinceEntry, scalar_t window) {
  if (!(window > 0.0)) {
    return 1.0;
  }
  if (sinceEntry >= window) {
    return 0.0;
  }
  const scalar_t x = 1.0 - std::max(sinceEntry, 0.0) / window;
  return x * x;
}

scalar_t WbIdDoubleSupportVerticalVelocityCost::referenceVelocity(scalar_t time, const TargetTrajectories& targetTrajectories) const {
  if (targetTrajectories.empty() || targetTrajectories.stateTrajectory.front().size() != static_cast<Eigen::Index>(stateDim_)) {
    return 0.0;
  }
  return targetTrajectories.getDesiredState(time)(static_cast<Eigen::Index>(vzIndex_));
}

scalar_t WbIdDoubleSupportVerticalVelocityCost::getValue(scalar_t time, const vector_t& state, const TargetTrajectories& targetTrajectories,
                                                         const PreComputation& /*preComp*/) const {
  const scalar_t w = effectiveWeight(time);
  if (!(w > 0.0)) {
    return 0.0;
  }
  const scalar_t e = state(static_cast<Eigen::Index>(vzIndex_)) - referenceVelocity(time, targetTrajectories);
  return 0.5 * w * e * e;
}

ScalarFunctionQuadraticApproximation WbIdDoubleSupportVerticalVelocityCost::getQuadraticApproximation(
    scalar_t time, const vector_t& state, const TargetTrajectories& targetTrajectories, const PreComputation& /*preComp*/) const {
  const auto n = static_cast<Eigen::Index>(stateDim_);
  const auto k = static_cast<Eigen::Index>(vzIndex_);
  ScalarFunctionQuadraticApproximation approx;
  approx.dfdx = vector_t::Zero(n);
  approx.dfdxx = matrix_t::Zero(n, n);
  const scalar_t w = effectiveWeight(time);
  if (!(w > 0.0)) {
    approx.f = 0.0;
    return approx;
  }
  const scalar_t e = state(k) - referenceVelocity(time, targetTrajectories);
  approx.f = 0.5 * w * e * e;
  approx.dfdx(k) = w * e;
  approx.dfdxx(k, k) = w;
  return approx;
}

}  // namespace ocs2::humanoid
