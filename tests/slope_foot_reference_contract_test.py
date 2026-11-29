#!/usr/bin/env python3
"""Static wiring checks for the incline foot references (reference.groundHeight.followSlope).

The planning rule itself is covered by tests/slope_foot_reference_test.cpp (asserts, built with the package
tests). These pin the plumbing: the schema key (off), the G1 block (off), the builder copying it and refusing
it without the height estimate and the cap, the interface handing it to the reference manager, the reference
manager publishing the plane's gradient for getContactNormal and taking the per-foot swing update on the
flat-ground path only when a slope is read, the telemetry column, and the tracked candidate config. Run from
the tests/ directory.
"""

import unittest

import yaml

from wb_id_parameter_contract_test import NAME, ROOT, UniqueLoader

SCHEMA = yaml.load((ROOT / "src/controller/parameters.yaml").read_text(), Loader=UniqueLoader)[NAME]
PARAMS = yaml.load((ROOT / "config/g1/ros2_controllers.yaml").read_text(), Loader=UniqueLoader)[NAME]["ros__parameters"]
CANDIDATE = yaml.load((ROOT / "config/tuning/humanT25c.yaml").read_text(), Loader=UniqueLoader)[NAME]["ros__parameters"]
BUILDER = (ROOT / "src/controller/config_builder.cpp").read_text()
INTERFACE_H = (ROOT / "include/legged_robot_mpc_controller/mpc/wb_id/WbIdMpcInterface.h").read_text()
INTERFACE_CPP = (ROOT / "src/mpc/wb_id/WbIdMpcInterface.cpp").read_text()
REFMGR_H = (ROOT / "include/legged_robot_mpc_controller/mpc/common/reference_manager/SwitchedModelReferenceManager.h").read_text()
REFMGR_CPP = (ROOT / "src/mpc/common/reference_manager/SwitchedModelReferenceManager.cpp").read_text()
FOOT_COST_CPP = (ROOT / "src/mpc/common/cost/EndEffectorFootCost.cpp").read_text()
STANCE_CPP = (ROOT / "src/mpc/wb_id/constraint/WbIdFootAccelerationConstraintCppAd.cpp").read_text()
CONE_CPP = (ROOT / "src/mpc/common/constraint/FrictionForceConeConstraint.cpp").read_text()
CONTROLLER_CPP = (ROOT / "src/controller/controller.cpp").read_text()
CMAKE = (ROOT / "CMakeLists.txt").read_text()


class SlopeFootReferenceContractTest(unittest.TestCase):
    def test_schema_key_defaults_off(self):
        block = SCHEMA["ocs2"]["reference"]["groundHeight"]
        self.assertEqual(tuple(block), ("useEstimate", "maxStepPerSolve", "followSlope", "stanceNormalMeasured"))
        self.assertEqual(block["followSlope"]["type"], "bool")
        self.assertFalse(block["followSlope"]["default_value"])

    def test_g1_and_candidate_on_with_the_prerequisites(self):
        # Shipped after run 27; the G1 file is the candidate but for the suite's tracking-topic rate.
        shipped = PARAMS["ocs2"]["reference"]["groundHeight"]
        self.assertTrue(shipped["followSlope"])
        self.assertTrue(shipped["useEstimate"])
        self.assertTrue(PARAMS["ocs2"]["reference"]["terrainSpeedCap"]["enabled"])
        self.assertEqual(PARAMS["ocs2"], CANDIDATE["ocs2"])
        ground = CANDIDATE["ocs2"]["reference"]["groundHeight"]
        self.assertTrue(ground["followSlope"])
        self.assertTrue(ground["useEstimate"])
        self.assertTrue(CANDIDATE["ocs2"]["reference"]["terrainSpeedCap"]["enabled"])
        # humanT25c = the humanT24e / T25a recipe plus the flag.
        base = yaml.load((ROOT / "config/tuning/humanT24e.yaml").read_text(), Loader=UniqueLoader)[NAME]["ros__parameters"]
        for section in ("gait", "reference", "constraints", "costs", "model"):
            candidate = dict(CANDIDATE["ocs2"][section])
            expected = dict(base["ocs2"][section])
            if section == "gait":
                # The probe keys (run 28) were added to the block after T24e was written; both are off here.
                candidate["contactSync"] = dict(candidate["contactSync"])
                for key in ("probeWindow", "probeDescent"):
                    self.assertEqual(candidate["contactSync"].pop(key), 0.0)
            if section == "reference":
                candidate["groundHeight"] = dict(candidate["groundHeight"])
                candidate["groundHeight"].pop("followSlope")
                # Run 32 A key, added after T24e; off in the shipped recipe.
                self.assertIs(candidate["groundHeight"].pop("stanceNormalMeasured"), False)
            if section == "constraints":
                # The total vertical force floor (run 30 B) was added after T24e; off in the shipped recipe.
                self.assertIs(candidate.pop("totalVerticalForce")["activate"], False)
            self.assertEqual(candidate, expected, section)

    def test_builder_copies_the_flag_and_refuses_it_without_its_inputs(self):
        self.assertIn("config.followSlope = p.reference.groundHeight.followSlope;", BUILDER)
        self.assertIn("if (config.followSlope && !(config.useTerrainHeightEstimate && config.terrainSpeedCap.enabled))", BUILDER)
        # The cap settings are copied before the check reads them.
        self.assertLess(BUILDER.index("config.terrainSpeedCap.enabled = p.reference.terrainSpeedCap.enabled;"),
                        BUILDER.index("config.followSlope = "))

    def test_interface_hands_it_to_the_reference_manager(self):
        self.assertIn("bool followSlope = false;", INTERFACE_H)
        self.assertIn("referenceManagerPtr_->setSlopeFootReference(config_.followSlope);", INTERFACE_CPP)

    def test_reference_manager_publishes_the_plane_for_the_orientation_terms(self):
        # The gradient is written where the slope is read, zero when the feature is off ...
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::updateTerrainSpeedCap")
        body = REFMGR_CPP[start:REFMGR_CPP.index("void SwitchedModelReferenceManager::updateSwingOnSlope")]
        self.assertIn("const vector2_t followed = slopeFootReference_ && gradient.norm() >= kFlatGradient ? gradient : vector2_t::Zero();", body)
        self.assertIn("slopeGradientX_.store(followed(0));", body)
        self.assertIn("slopeGradientY_.store(followed(1));", body)
        # ... and getContactNormal turns it into the normal every orientation / cone term already reads.
        start = REFMGR_H.index("vector3_t getContactNormal(size_t foot, scalar_t time) const {")
        normal = REFMGR_H[start:start + 1400]
        self.assertIn("return vector3_t(-gx, -gy, 1.0).normalized();", normal)
        self.assertIn("return vector3_t(0.0, 0.0, 1.0);", normal)
        for consumer, text in (("foot cost", FOOT_COST_CPP), ("stance constraint", STANCE_CPP), ("friction cone", CONE_CPP)):
            self.assertIn("referenceManagerPtr_->getContactNormal(", text, consumer)

    def test_flat_ground_path_takes_the_per_foot_update_only_on_a_read_slope(self):
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::modifyReferences")
        body = REFMGR_CPP[start:start + 9000]
        self.assertIn("if (slopeFootReference_ && useTerrainHeightEstimate_ && slopePlaneRead() && wellFormed) {", body)
        self.assertIn("updateSwingOnSlope(initTime, initState, modeSchedule, swingHeights);", body)
        self.assertIn("swingTrajectoryPtr_->update(modeSchedule, terrainHeight, swingHeights);", body)
        # The base height reference is still adapted first (the per-foot plan replaces only the swing update).
        self.assertLess(body.index("adaptToCurrentGroundHeight(targetTrajectories, initState, initMode)"),
                        body.index("updateSwingOnSlope("))
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::updateSwingOnSlope")
        update = REFMGR_CPP[start:start + 3000]
        self.assertIn("planSlopeFootReference(input, modeSchedule.eventTimes, contactSequence)", update)
        self.assertIn("swingTrajectoryPtr_->update(modeSchedule, plan.liftOffHeights, plan.touchDownHeights, swingHeights);", update)
        self.assertIn("input.touchDownHeightOffset = swingTrajectoryPtr_->getConfig().touchDownHeightOffset;", update)

    def test_plane_is_a_world_frame_gradient(self):
        # Run 26: the plane in the heading frame turned with the robot - slope_about_face stood its stop on
        # 10 deg (run 25 G) and fell in the turn in place, the feet planned at one height while they straddled
        # the slope sideways. The cap reads world sole positions, the references take the gradient, the base
        # velocity and the yaw rate (a foot lands where the turn takes it), and the flat / slope branch is
        # gated on the gradient, not on its component along the heading (zero across a slope).
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::updateTerrainSpeedCap")
        body = REFMGR_CPP[start:REFMGR_CPP.index("void SwitchedModelReferenceManager::updateSwingOnSlope")]
        self.assertIn("solePositions[foot] = feet[foot].head<2>();", body)
        self.assertIn("terrainSpeedCap_.update(initTime, contacts, soleHeights, solePositions, heading)", body)
        self.assertIn("terrainSpeedCap_.slopeConsistent() ? terrainSpeedCap_.gradient() : vector2_t::Zero()", body)
        self.assertIn("terrainSlope_.store(gradient.dot(heading));", body)
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::updateSwingOnSlope")
        update = REFMGR_CPP[start:start + 3000]
        self.assertIn("input.gradient = vector2_t(slopeGradientX_.load(), slopeGradientY_.load());", update)
        self.assertIn("input.velocity = baseVelocity.head<2>();", update)
        self.assertIn("input.yawRate = baseVelocity(3);", update)
        self.assertIn("input.basePosition = mpcRobotModelPtr_->getBasePosition(initState).head<2>();", update)
        self.assertIn("bool slopePlaneRead() const { return slopeGradientX_.load() != 0.0 || slopeGradientY_.load() != 0.0; }", REFMGR_H)
        header = (ROOT / "include/legged_robot_mpc_controller/mpc/common/gait/SlopeFootReference.h").read_text()
        self.assertIn("vector2_t gradient = vector2_t::Zero();", header)
        self.assertIn("scalar_t yawRate = 0.0;", header)
        self.assertIn("vector3_t slopePlaneNormal(const vector2_t& gradient);", header)
        test = (ROOT / "tests/slope_foot_reference_test.cpp").read_text()
        self.assertIn("Across the slope (run 26)", test)
        self.assertIn("Turn in place on a cross-slope (run 26)", test)

    def test_telemetry_and_unit_test(self):
        self.assertIn('"terrain/next_touchdown"', CONTROLLER_CPP)
        self.assertIn("put(reference_manager->slopeNextTouchDownHeight());", CONTROLLER_CPP)
        self.assertIn("slope_foot_reference_test", CMAKE)
        self.assertTrue((ROOT / "tests/slope_foot_reference_test.cpp").exists())


class StanceNormalMeasuredContractTest(unittest.TestCase):
    """Run 32 A: a loaded sole keeps its measured normal for its contact phase; the plane only lands the next foot."""

    def test_schema_key_defaults_off_and_the_shipped_files_are_off(self):
        key = SCHEMA["ocs2"]["reference"]["groundHeight"]["stanceNormalMeasured"]
        self.assertEqual(key["type"], "bool")
        self.assertFalse(key["default_value"])
        self.assertFalse(PARAMS["ocs2"]["reference"]["groundHeight"]["stanceNormalMeasured"])
        self.assertFalse(CANDIDATE["ocs2"]["reference"]["groundHeight"]["stanceNormalMeasured"])

    def test_candidate_is_the_shipped_recipe_plus_the_flag(self):
        shipped = yaml.load((ROOT / "config/tuning/humanT29.yaml").read_text(), Loader=UniqueLoader)[NAME]["ros__parameters"]
        candidate = yaml.load((ROOT / "config/tuning/humanT32a.yaml").read_text(), Loader=UniqueLoader)[NAME]["ros__parameters"]
        self.assertEqual(shipped["ocs2"], PARAMS["ocs2"])  # humanT29 is the shipped recipe
        self.assertTrue(candidate["ocs2"]["reference"]["groundHeight"]["stanceNormalMeasured"])
        trimmed = dict(candidate["ocs2"])
        trimmed["reference"] = dict(trimmed["reference"])
        trimmed["reference"]["groundHeight"] = dict(trimmed["reference"]["groundHeight"])
        trimmed["reference"]["groundHeight"]["stanceNormalMeasured"] = False
        self.assertEqual(trimmed, shipped["ocs2"])

    def test_builder_and_interface_hand_it_to_the_reference_manager(self):
        self.assertIn("config.stanceNormalMeasured = p.reference.groundHeight.stanceNormalMeasured;", BUILDER)
        self.assertIn("bool stanceNormalMeasured = false;", INTERFACE_H)
        self.assertIn("referenceManagerPtr_->setStanceNormalMeasured(config_.stanceNormalMeasured);", INTERFACE_CPP)

    def test_contact_normal_prefers_the_measured_stance_normal_over_the_plane(self):
        start = REFMGR_H.index("vector3_t getContactNormal(size_t foot, scalar_t time) const {")
        body = REFMGR_H[start:start + 1400]
        stance = body.index("if (stanceNormalMeasured_ && foot < N_CONTACTS && time < stanceNormalUntil_[foot].load()) {")
        self.assertIn("return vector3_t(stanceNormalX_[foot].load(), stanceNormalY_[foot].load(), stanceNormalZ_[foot].load());", body)
        # The terrain planner first (its own normals), then the stance normal, then the plane, then the vertical.
        self.assertLess(body.index("terrainFootholdPlannerPtr_->getContactNormal(foot, time)"), stance)
        self.assertLess(stance, body.index("return vector3_t(-gx, -gy, 1.0).normalized();"))

    def test_stance_normals_are_measured_each_solve_for_the_current_contact_phase_only(self):
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::modifyReferences")
        body = REFMGR_CPP[start:start + 9000]
        call = body.index("updateStanceNormals(initTime, initState, modeSchedule);")
        # After contactSync and the cap (an advanced touchdown counts), before the swing / height updates.
        self.assertLess(body.index("applyContactSync(initTime, initState, modeSchedule);"), call)
        self.assertLess(body.index("updateTerrainSpeedCap(initTime, initState, modeSchedule);"), call)
        self.assertLess(call, body.index("adaptToCurrentGroundHeight(targetTrajectories, initState, initMode)"))
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::updateStanceNormals")
        update = REFMGR_CPP[start:REFMGR_CPP.index("void SwitchedModelReferenceManager::updateSwingOnSlope")]
        # Off: every foot reads -inf, the plane path is untouched.
        self.assertIn("if (!stanceNormalMeasured_) {", update)
        self.assertIn("stanceNormalUntil_[foot].store(kNone);", update)
        # The contact frame's z axis (what rotationMatrixDistanceToPlane compares), for the feet in contact now.
        self.assertIn("const contact_flag_t contacts = modeNumber2StanceLeg(modeSchedule.modeAtTime(initTime));", update)
        self.assertIn("vector3_t normal = pinocchio::updateFramePlacement(model, data, frameId).rotation().col(2);", update)
        # Held until the end of the contact phase that contains the solve start, not into the next landing.
        self.assertIn("if (!modeNumber2StanceLeg(modes[e + 1])[foot]) {", update)
        self.assertIn("until = eventTimes[e];", update)
        # A sole far from level is not held.
        self.assertIn("normal(2) < 0.5", update)


if __name__ == "__main__":
    unittest.main()
