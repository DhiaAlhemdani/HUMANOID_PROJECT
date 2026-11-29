#pragma once

#include <cstddef>
#include <functional>
#include <vector>

#include <ocs2_core/cost/StateCost.h>

#include "legged_robot_mpc_controller/mpc/common/model/Types.h"

namespace ocs2::humanoid {

/**
 * Double-support damping of the base vertical velocity: 0.5 * w * s(t) * (vz - vz_ref)^2 on the
 * nodes whose planned contact mode has both feet on the ground (run 31, docs/results/
 * human_gait_template.md "Run 31 - the handover").
 *
 * Why: the flat falls and > 12 deg stumbles share one planned event - in the first 60 ms of double
 * support the plan's total vertical force drops to 170-225 N (0.5-0.7 of the weight), i.e. the plan
 * lets the body drop while the weight changes feet, buying 1-2 cm of height error with the support
 * it is handing over. Raising the base vz weight everywhere (humanT31a/b, 5 -> 30 / 100) removed
 * the event and put the touchdowns back on schedule (contact_sync advanced 56 -> 30 per run), but
 * it also removed the single-support vault (knee at mid stance 35 -> 44-46 deg: a crouch gait),
 * because a global vz weight damps the whole stride. This cost prices the vertical velocity only
 * where the dive does the damage: the double support, where the base should neither drop nor rise
 * while the landing foot takes the load. Single support keeps the shipped weight (the vault is
 * free), so the plan arrives at the switch with its descent already braked by the rear foot.
 *
 * `window` > 0 restricts the damping to the first `window` seconds after each planned touchdown,
 * weight scale (1 - tau / window)^2 (the load-share cost's end-window shape), which needs a
 * single -> double event in the mode schedule behind the node; nodes without one are unweighted.
 * 0 = the whole double support at full weight, including standing.
 *
 * vz_ref is read from the target trajectories' base vertical velocity (0 for the walking command:
 * WbIdMpcTargetTrajectoriesCalculator sets the vertical reference velocity to zero, the height
 * reference moves with the legs). On a ramp the body descends at vx * tan(slope) while vz_ref
 * stays 0, so the damping biases the slope descent by w * (vx tan)^2 per DS node (0.23 at w 30 on
 * 10 deg at 0.5 m/s): the slope suites are the guard.
 *
 * No reference-manager dependency: the contact flags and the mode-schedule event times come from
 * callables (the interface binds SwitchedModelReferenceManager). Registered only when w > 0.
 */
class WbIdDoubleSupportVerticalVelocityCost final : public StateCost {
 public:
  using ContactFlagsFn = std::function<contact_flag_t(scalar_t)>;
  using EventTimesFn = std::function<std::vector<scalar_t>()>;

  /**
   * @param contactFlags  planned contact flags at a horizon time
   * @param eventTimes    planned mode-schedule event times (used only when window > 0)
   * @param stateDim      MPC state dimension
   * @param vzIndex       state index of the base world vertical velocity
   * @param weight        w > 0 (the interface skips registration at 0)
   * @param window        touchdown-side window [s]; 0 = the whole double support
   */
  WbIdDoubleSupportVerticalVelocityCost(ContactFlagsFn contactFlags, EventTimesFn eventTimes, size_t stateDim, size_t vzIndex,
                                        scalar_t weight, scalar_t window);
  ~WbIdDoubleSupportVerticalVelocityCost() override = default;
  WbIdDoubleSupportVerticalVelocityCost* clone() const override { return new WbIdDoubleSupportVerticalVelocityCost(*this); }

  bool isActive(scalar_t time) const override;
  scalar_t getValue(scalar_t time, const vector_t& state, const TargetTrajectories& targetTrajectories,
                    const PreComputation& preComp) const override;
  ScalarFunctionQuadraticApproximation getQuadraticApproximation(scalar_t time, const vector_t& state,
                                                                 const TargetTrajectories& targetTrajectories,
                                                                 const PreComputation& preComp) const override;

  //! Effective weight w * s(t) at a horizon time (0 outside double support or outside the window).
  scalar_t effectiveWeight(scalar_t time) const;

  //! Reference vertical velocity at `time`: the target state's vz, 0 when the target has no state of this size.
  scalar_t referenceVelocity(scalar_t time, const TargetTrajectories& targetTrajectories) const;

  //! Planned touchdown (single -> double event) at or before `time` while `time` is in double
  //! support; false when there is none (standing from the start, or before the first event).
  static bool touchdownEntry(scalar_t time, const std::vector<scalar_t>& eventTimes, const ContactFlagsFn& contactFlags,
                             scalar_t& entryTime);

  //! Weight scale (1 - sinceEntry / window)^2 inside the window, 0 past it, 1 when window is 0.
  static scalar_t windowScale(scalar_t sinceEntry, scalar_t window);

  scalar_t weight() const { return weight_; }
  scalar_t window() const { return window_; }

 private:
  WbIdDoubleSupportVerticalVelocityCost(const WbIdDoubleSupportVerticalVelocityCost& rhs) = default;

  ContactFlagsFn contactFlags_;
  EventTimesFn eventTimes_;
  size_t stateDim_;
  size_t vzIndex_;
  scalar_t weight_;
  scalar_t window_;
};

}  // namespace ocs2::humanoid
