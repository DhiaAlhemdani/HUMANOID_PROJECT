#include "legged_robot_mpc_controller/mpc/wb_id/constraint/WbIdTotalVerticalForceConstraint.h"

#include <cmath>
#include <stdexcept>

namespace ocs2::humanoid {

WbIdTotalVerticalForceConstraint::WbIdTotalVerticalForceConstraint(ContactFlagsFn contactFlags,
                                                                   std::array<size_t, N_CONTACTS> forceStartIndices, size_t inputDim,
                                                                   scalar_t minTotalForce, bool doubleSupportOnly)
    : StateInputConstraint(ConstraintOrder::Linear),
      contactFlags_(std::move(contactFlags)),
      forceStartIndices_(forceStartIndices),
      inputDim_(inputDim),
      minTotalForce_(minTotalForce),
      doubleSupportOnly_(doubleSupportOnly) {
  if (!contactFlags_) {
    throw std::invalid_argument("[WbIdTotalVerticalForceConstraint] contact flag callable is empty");
  }
  if (!std::isfinite(minTotalForce_) || minTotalForce_ <= 0.0) {
    throw std::invalid_argument("[WbIdTotalVerticalForceConstraint] the total vertical force floor must be positive and finite");
  }
  for (const size_t start : forceStartIndices_) {
    if (start + 3 > inputDim_) {
      throw std::invalid_argument("[WbIdTotalVerticalForceConstraint] contact force index outside the input");
    }
  }
}

bool WbIdTotalVerticalForceConstraint::appliesTo(const contact_flag_t& flags, bool doubleSupportOnly) {
  size_t inContact = 0;
  for (const bool flag : flags) {
    inContact += flag ? 1 : 0;
  }
  return doubleSupportOnly ? inContact == N_CONTACTS : inContact > 0;
}

bool WbIdTotalVerticalForceConstraint::isActive(scalar_t time) const {
  return appliesTo(contactFlags_(time), doubleSupportOnly_);
}

vector_t WbIdTotalVerticalForceConstraint::getValue(scalar_t time, const vector_t& /*state*/, const vector_t& input,
                                                    const PreComputation& /*preComp*/) const {
  const contact_flag_t flags = contactFlags_(time);
  scalar_t total = 0.0;
  for (size_t c = 0; c < N_CONTACTS; ++c) {
    if (flags[c]) {
      total += input(static_cast<Eigen::Index>(forceStartIndices_[c] + 2));
    }
  }
  vector_t h(1);
  h(0) = total - minTotalForce_;
  return h;
}

VectorFunctionLinearApproximation WbIdTotalVerticalForceConstraint::getLinearApproximation(scalar_t time, const vector_t& state,
                                                                                           const vector_t& input,
                                                                                           const PreComputation& preComp) const {
  VectorFunctionLinearApproximation approx;
  approx.f = getValue(time, state, input, preComp);
  approx.dfdx = matrix_t::Zero(1, state.size());
  approx.dfdu = matrix_t::Zero(1, static_cast<Eigen::Index>(inputDim_));
  const contact_flag_t flags = contactFlags_(time);
  for (size_t c = 0; c < N_CONTACTS; ++c) {
    if (flags[c]) {
      approx.dfdu(0, static_cast<Eigen::Index>(forceStartIndices_[c] + 2)) = 1.0;
    }
  }
  return approx;
}

}  // namespace ocs2::humanoid
