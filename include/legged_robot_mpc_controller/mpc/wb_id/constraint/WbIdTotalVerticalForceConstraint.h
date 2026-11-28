#pragma once

#include <array>
#include <cstddef>
#include <functional>

#include <ocs2_core/constraint/StateInputConstraint.h>

#include "legged_robot_mpc_controller/mpc/common/model/Types.h"

namespace ocs2::humanoid {

/**
 * Floor on the planned total vertical contact force: h = sum_c fz_c(u) - fMin >= 0 on every node
 * whose contact mode has both feet (doubleSupportOnly) or at least one foot on the ground.
 *
 * Why (docs/results/human_gait_template.md, "Base height at the six switches"): at the flat
 * 0.8 -> 0.5 touchdowns that fell or nearly fell, the body arrived 1.5-2.4 cm above the template's
 * heel-strike height and not descending, and the plan bought that height with the support it was
 * handing over - 170-230 N total (0.5-0.7 of the weight) for ~45 ms, i.e. a -3.3 m/s^2 drop
 * manufactured from rest, while the pitch rate the controller then saw (5.6-6.1 rad/s at +60 ms)
 * never appeared in the plan. Lowering the height weight (run 30 A) only moved the falls to the
 * accelerations. This constraint bounds the dip itself: with fMin = ratio * m g the plan can lower
 * the body no faster than (1 - ratio) g, whatever the height reference asks. The quiet touchdowns
 * carried 300-420 N through the same window, so a 0.75 floor is inactive there. Flight nodes
 * (no foot in contact) are never constrained.
 *
 * Linear in the input; the contact flags come from a callable so the constraint has no reference
 * manager dependency (the interface binds SwitchedModelReferenceManager::getContactFlags).
 * Registered as a soft constraint with a RelaxedBarrierPenalty (Config::mu, Config::delta in N).
 */
class WbIdTotalVerticalForceConstraint final : public StateInputConstraint {
 public:
  struct Config {
    bool activate = false;
    scalar_t minTotalLoadRatio = 0.75;  //!< floor as a fraction of the robot's weight m g
    bool doubleSupportOnly = true;      //!< only nodes with both feet in contact; false: any stance node
    scalar_t mu = 0.1;                  //!< relaxed barrier strength
    scalar_t delta = 20.0;              //!< relaxed barrier relaxation [N]
  };

  using ContactFlagsFn = std::function<contact_flag_t(scalar_t)>;

  /**
   * @param contactFlags       planned contact flags at a horizon time
   * @param forceStartIndices  input index of each contact's force (fz is +2)
   * @param inputDim           MPC input dimension
   * @param minTotalForce      fMin [N]
   * @param doubleSupportOnly  see Config
   */
  WbIdTotalVerticalForceConstraint(ContactFlagsFn contactFlags, std::array<size_t, N_CONTACTS> forceStartIndices, size_t inputDim,
                                   scalar_t minTotalForce, bool doubleSupportOnly);
  ~WbIdTotalVerticalForceConstraint() override = default;
  WbIdTotalVerticalForceConstraint* clone() const override { return new WbIdTotalVerticalForceConstraint(*this); }

  /// Whether the floor applies to a contact mode.
  static bool appliesTo(const contact_flag_t& flags, bool doubleSupportOnly);

  bool isActive(scalar_t time) const override;
  size_t getNumConstraints(scalar_t /*time*/) const override { return 1; }
  vector_t getValue(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp) const override;
  VectorFunctionLinearApproximation getLinearApproximation(scalar_t time, const vector_t& state, const vector_t& input,
                                                           const PreComputation& preComp) const override;

  scalar_t minTotalForce() const { return minTotalForce_; }

 private:
  WbIdTotalVerticalForceConstraint(const WbIdTotalVerticalForceConstraint& rhs) = default;

  ContactFlagsFn contactFlags_;
  std::array<size_t, N_CONTACTS> forceStartIndices_;
  size_t inputDim_;
  scalar_t minTotalForce_;
  bool doubleSupportOnly_;
};

}  // namespace ocs2::humanoid
