// Double-support vertical-velocity damping (WbIdDoubleSupportVerticalVelocityCost): activation by
// contact mode, the touchdown window, the reference, the value and its derivatives. No solver, no
// pinocchio.
#include <cassert>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <legged_robot_mpc_controller/mpc/wb_id/cost/WbIdDoubleSupportVerticalVelocityCost.h>

namespace {

using ocs2::contact_flag_t;
using ocs2::scalar_t;
using ocs2::vector_t;
using ocs2::humanoid::WbIdDoubleSupportVerticalVelocityCost;

constexpr size_t kStateDim = 10;
constexpr size_t kVz = 7;

// Planned modes: left single support until 1.0, double support until 1.2, right single support
// until 2.0, double support (standing) afterwards with no further event.
contact_flag_t schedule(scalar_t time) {
  if (time < 1.0) return {true, false};
  if (time < 1.2) return {true, true};
  if (time < 2.0) return {false, true};
  return {true, true};
}

std::vector<scalar_t> events() { return {1.0, 1.2, 2.0}; }

bool nearTo(scalar_t a, scalar_t b, scalar_t tol = 1e-12) { return std::abs(a - b) <= tol; }

vector_t stateWith(scalar_t vz) {
  vector_t x = vector_t::Zero(kStateDim);
  x(kVz) = vz;
  x(3) = 4.0;  // unrelated state entries must not matter
  return x;
}

ocs2::TargetTrajectories targetWith(scalar_t vzRef) {
  vector_t x = vector_t::Zero(kStateDim);
  x(kVz) = vzRef;
  return ocs2::TargetTrajectories({0.0, 10.0}, {x, x}, {vector_t::Zero(3), vector_t::Zero(3)});
}

}  // namespace

int main() {
  const ocs2::PreComputation preComp;
  const ocs2::TargetTrajectories noTarget;

  // Whole-DS damping.
  WbIdDoubleSupportVerticalVelocityCost whole(schedule, events, kStateDim, kVz, 30.0, 0.0);
  assert(!whole.isActive(0.5));
  assert(whole.isActive(1.1));
  assert(!whole.isActive(1.5));
  assert(whole.isActive(2.5));  // standing counts: both feet on the ground
  assert(nearTo(whole.effectiveWeight(0.5), 0.0));
  assert(nearTo(whole.effectiveWeight(1.1), 30.0));
  assert(nearTo(whole.effectiveWeight(2.5), 30.0));

  // Value and derivatives: 0.5 w e^2, w e, w with e = vz - vz_ref.
  {
    const vector_t x = stateWith(-0.3);
    assert(nearTo(whole.getValue(1.1, x, noTarget, preComp), 0.5 * 30.0 * 0.09));
    const auto q = whole.getQuadraticApproximation(1.1, x, noTarget, preComp);
    assert(nearTo(q.f, 0.5 * 30.0 * 0.09));
    assert(q.dfdx.size() == static_cast<Eigen::Index>(kStateDim));
    assert(nearTo(q.dfdx(kVz), 30.0 * -0.3));
    assert(nearTo(q.dfdx(3), 0.0));
    assert(q.dfdxx.rows() == static_cast<Eigen::Index>(kStateDim) && q.dfdxx.cols() == static_cast<Eigen::Index>(kStateDim));
    assert(nearTo(q.dfdxx(kVz, kVz), 30.0));
    assert(nearTo(q.dfdxx.sum(), 30.0));
    // Inactive node: zero everywhere, correctly sized.
    const auto q0 = whole.getQuadraticApproximation(0.5, x, noTarget, preComp);
    assert(nearTo(q0.f, 0.0) && nearTo(q0.dfdx.norm(), 0.0) && nearTo(q0.dfdxx.norm(), 0.0));
    assert(q0.dfdx.size() == static_cast<Eigen::Index>(kStateDim));
  }

  // The reference comes from the target state's vz; a mismatched target falls back to 0.
  {
    const vector_t x = stateWith(-0.3);
    assert(nearTo(whole.referenceVelocity(1.1, targetWith(-0.1)), -0.1));
    assert(nearTo(whole.getValue(1.1, x, targetWith(-0.1), preComp), 0.5 * 30.0 * 0.04));
    assert(nearTo(whole.getValue(1.1, x, targetWith(-0.3), preComp), 0.0));
    vector_t small = vector_t::Zero(3);
    const ocs2::TargetTrajectories wrongSize({0.0}, {small}, {small});
    assert(nearTo(whole.referenceVelocity(1.1, wrongSize), 0.0));
  }

  // Touchdown window: (1 - tau/window)^2 after the planned touchdown, nothing without a bracket.
  WbIdDoubleSupportVerticalVelocityCost windowed(schedule, events, kStateDim, kVz, 40.0, 0.1);
  assert(nearTo(windowed.effectiveWeight(1.0 + 1e-9), 40.0, 1e-6));
  assert(nearTo(windowed.effectiveWeight(1.05), 40.0 * 0.25));
  assert(nearTo(windowed.effectiveWeight(1.15), 0.0));  // past the window, still in DS
  assert(nearTo(windowed.effectiveWeight(0.5), 0.0));
  assert(nearTo(windowed.effectiveWeight(2.5), 0.0));  // standing after the last event: no bracket
  assert(nearTo(windowed.getValue(1.05, stateWith(-0.2), noTarget, preComp), 0.5 * 10.0 * 0.04));

  // Constructor contract.
  bool threw = false;
  try {
    WbIdDoubleSupportVerticalVelocityCost(schedule, events, kStateDim, kVz, 0.0, 0.0);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  assert(threw);
  threw = false;
  try {
    WbIdDoubleSupportVerticalVelocityCost(schedule, events, kStateDim, kVz, 30.0, -0.1);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  assert(threw);
  threw = false;
  try {
    WbIdDoubleSupportVerticalVelocityCost(schedule, nullptr, kStateDim, kVz, 30.0, 0.1);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  assert(threw);
  threw = false;
  try {
    WbIdDoubleSupportVerticalVelocityCost(schedule, events, kStateDim, kStateDim, 30.0, 0.0);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  assert(threw);
  // No window: the event-times callable may be empty.
  WbIdDoubleSupportVerticalVelocityCost noEvents(schedule, nullptr, kStateDim, kVz, 30.0, 0.0);
  assert(nearTo(noEvents.effectiveWeight(1.1), 30.0));

  return 0;
}
