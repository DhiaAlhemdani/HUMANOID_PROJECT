// Total vertical force floor (WbIdTotalVerticalForceConstraint): activation by contact mode, the
// residual and its input gradient. No solver, no pinocchio.
#include <cassert>
#include <cmath>
#include <stdexcept>

#include <legged_robot_mpc_controller/mpc/wb_id/constraint/WbIdTotalVerticalForceConstraint.h>

namespace {

using ocs2::scalar_t;
using ocs2::vector_t;
using ocs2::contact_flag_t;
using ocs2::N_CONTACTS;
using ocs2::humanoid::WbIdTotalVerticalForceConstraint;

constexpr size_t kInputDim = 12 + 29;  // two 6-d wrenches then the joints (G1 layout)
constexpr std::array<size_t, N_CONTACTS> kForceStart{0, 6};
constexpr scalar_t kFloor = 245.0;

// Planned modes: double support until 1.0, left single support until 2.0, flight until 3.0, then DS.
contact_flag_t schedule(scalar_t time) {
  if (time < 1.0) return {true, true};
  if (time < 2.0) return {true, false};
  if (time < 3.0) return {false, false};
  return {true, true};
}

bool nearTo(scalar_t a, scalar_t b, scalar_t tol = 1e-12) { return std::abs(a - b) <= tol; }

vector_t inputWith(scalar_t fzLeft, scalar_t fzRight) {
  vector_t u = vector_t::Zero(kInputDim);
  u(2) = fzLeft;
  u(8) = fzRight;
  u(13) = 7.0;  // unrelated input columns must not matter
  return u;
}

}  // namespace

int main() {
  const ocs2::PreComputation preComp;
  const vector_t x = vector_t::Zero(10);

  // appliesTo: DS-only versus any stance.
  assert(WbIdTotalVerticalForceConstraint::appliesTo({true, true}, true));
  assert(!WbIdTotalVerticalForceConstraint::appliesTo({true, false}, true));
  assert(!WbIdTotalVerticalForceConstraint::appliesTo({false, true}, true));
  assert(!WbIdTotalVerticalForceConstraint::appliesTo({false, false}, true));
  assert(WbIdTotalVerticalForceConstraint::appliesTo({true, true}, false));
  assert(WbIdTotalVerticalForceConstraint::appliesTo({true, false}, false));
  assert(WbIdTotalVerticalForceConstraint::appliesTo({false, true}, false));
  assert(!WbIdTotalVerticalForceConstraint::appliesTo({false, false}, false));

  // Double-support-only floor.
  WbIdTotalVerticalForceConstraint ds(schedule, kForceStart, kInputDim, kFloor, true);
  assert(ds.getNumConstraints(0.0) == 1);
  assert(ds.isActive(0.5));
  assert(!ds.isActive(1.5));
  assert(!ds.isActive(2.5));
  assert(ds.isActive(3.5));
  assert(nearTo(ds.minTotalForce(), kFloor));

  // Residual: the sum of the stance feet's fz minus the floor (the fall anatomy: 61 + 112 N).
  {
    const vector_t h = ds.getValue(0.5, x, inputWith(61.0, 112.0), preComp);
    assert(h.size() == 1);
    assert(nearTo(h(0), 173.0 - kFloor));
    const vector_t quiet = ds.getValue(0.5, x, inputWith(145.0, 221.0), preComp);
    assert(quiet(0) > 0.0 && nearTo(quiet(0), 366.0 - kFloor));
  }

  // Gradient: ones on the two fz columns, zeros elsewhere and in the state.
  {
    const auto approx = ds.getLinearApproximation(0.5, x, inputWith(100.0, 150.0), preComp);
    assert(approx.f.size() == 1 && nearTo(approx.f(0), 250.0 - kFloor));
    assert(approx.dfdx.rows() == 1 && approx.dfdx.cols() == x.size() && approx.dfdx.isZero());
    assert(approx.dfdu.rows() == 1 && approx.dfdu.cols() == static_cast<Eigen::Index>(kInputDim));
    assert(nearTo(approx.dfdu(0, 2), 1.0) && nearTo(approx.dfdu(0, 8), 1.0));
    assert(nearTo(approx.dfdu.sum(), 2.0));
    // Finite-difference consistency on the fz columns.
    const vector_t u = inputWith(100.0, 150.0);
    for (const Eigen::Index col : {2, 8, 0, 13}) {
      vector_t up = u;
      up(col) += 1.0;
      const scalar_t fd = ds.getValue(0.5, x, up, preComp)(0) - ds.getValue(0.5, x, u, preComp)(0);
      assert(nearTo(fd, approx.dfdu(0, col)));
    }
  }

  // Any-stance floor: single support counts the stance foot only.
  WbIdTotalVerticalForceConstraint any(schedule, kForceStart, kInputDim, kFloor, false);
  assert(any.isActive(0.5) && any.isActive(1.5) && !any.isActive(2.5) && any.isActive(3.5));
  {
    const vector_t h = any.getValue(1.5, x, inputWith(300.0, 999.0), preComp);  // the right foot swings
    assert(nearTo(h(0), 300.0 - kFloor));
    const auto approx = any.getLinearApproximation(1.5, x, inputWith(300.0, 999.0), preComp);
    assert(nearTo(approx.dfdu(0, 2), 1.0) && nearTo(approx.dfdu(0, 8), 0.0) && nearTo(approx.dfdu.sum(), 1.0));
  }

  // Clone keeps the schedule and the floor.
  {
    std::unique_ptr<WbIdTotalVerticalForceConstraint> copy(ds.clone());
    assert(copy->isActive(0.5) && !copy->isActive(1.5));
    assert(nearTo(copy->getValue(0.5, x, inputWith(61.0, 112.0), preComp)(0), 173.0 - kFloor));
  }

  // Guards.
  {
    bool threw = false;
    try {
      WbIdTotalVerticalForceConstraint bad(nullptr, kForceStart, kInputDim, kFloor, true);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    assert(threw);
    threw = false;
    try {
      WbIdTotalVerticalForceConstraint bad(schedule, kForceStart, kInputDim, 0.0, true);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    assert(threw);
    threw = false;
    try {
      WbIdTotalVerticalForceConstraint bad(schedule, {0, kInputDim - 2}, kInputDim, kFloor, true);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    assert(threw);
  }
  return 0;
}
