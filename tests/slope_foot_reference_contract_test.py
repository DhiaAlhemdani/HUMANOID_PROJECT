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
        self.assertEqual(tuple(block), ("useEstimate", "maxStepPerSolve", "followSlope", "stanceNormalMode"))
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
                # Run 32 key, added after T24e; "plane" (the run 25 C behaviour) in the shipped recipe.
                self.assertEqual(candidate["groundHeight"].pop("stanceNormalMode"), "plane")
                # Run 32 C'' key, added after T24e; 0 (no held plane) in the shipped recipe.
                candidate["terrainSpeedCap"] = dict(candidate["terrainSpeedCap"])
                self.assertEqual(candidate["terrainSpeedCap"].pop("slopeHoldSeconds"), 0.0)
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
        self.assertIn("const vector2_t gradient = terrainSpeedCap_.followedGradient();", body)  # the standing plane, else the held one (run 32 C''), else flat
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


class StanceNormalModeContractTest(unittest.TestCase):
    """Run 32: what normal a foot already on the ground is held to - plane (default) / latched (32 B) / measured (32 A) / tier (32 C)."""

    MODES = ("plane", "latched", "measured", "tier")

    def test_schema_key_defaults_to_plane_and_the_shipped_files_are_plane(self):
        key = SCHEMA["ocs2"]["reference"]["groundHeight"]["stanceNormalMode"]
        self.assertEqual(key["type"], "string")
        self.assertEqual(key["default_value"], "plane")
        self.assertEqual(key["validation"]["one_of<>"], [list(self.MODES)])
        self.assertEqual(PARAMS["ocs2"]["reference"]["groundHeight"]["stanceNormalMode"], "plane")
        self.assertEqual(CANDIDATE["ocs2"]["reference"]["groundHeight"]["stanceNormalMode"], "plane")

    def test_candidates_are_the_shipped_recipe_plus_the_mode(self):
        shipped = yaml.load((ROOT / "config/tuning/humanT29.yaml").read_text(), Loader=UniqueLoader)[NAME]["ros__parameters"]
        self.assertEqual(shipped["ocs2"], PARAMS["ocs2"])  # humanT29 is the shipped recipe
        for name, mode in (("humanT32a", "measured"), ("humanT32b", "latched"), ("humanT32c", "tier")):
            candidate = yaml.load((ROOT / f"config/tuning/{name}.yaml").read_text(), Loader=UniqueLoader)[NAME]["ros__parameters"]
            self.assertEqual(candidate["ocs2"]["reference"]["groundHeight"]["stanceNormalMode"], mode, name)
            trimmed = dict(candidate["ocs2"])
            trimmed["reference"] = dict(trimmed["reference"])
            trimmed["reference"]["groundHeight"] = dict(trimmed["reference"]["groundHeight"])
            trimmed["reference"]["groundHeight"]["stanceNormalMode"] = "plane"
            self.assertEqual(trimmed, shipped["ocs2"], name)

    def test_builder_validates_and_the_interface_hands_it_to_the_reference_manager(self):
        self.assertIn("config.stanceNormalMode = p.reference.groundHeight.stanceNormalMode;", BUILDER)
        self.assertIn('config.stanceNormalMode != "plane" && config.stanceNormalMode != "latched" && config.stanceNormalMode != "measured" &&\n'
                      '      config.stanceNormalMode != "tier"', BUILDER)
        self.assertIn('std::string stanceNormalMode = "plane";', INTERFACE_H)
        self.assertIn("referenceManagerPtr_->setStanceNormalMode(", INTERFACE_CPP)
        for mode in ("Latched", "Measured", "Tier", "Plane"):
            self.assertIn(f"SwitchedModelReferenceManager::StanceNormalMode::{mode}", INTERFACE_CPP)
        self.assertIn("enum class StanceNormalMode { Plane, Latched, Measured, Tier };", REFMGR_H)

    def test_contact_normal_prefers_the_held_stance_normal_over_the_plane(self):
        start = REFMGR_H.index("vector3_t getContactNormal(size_t foot, scalar_t time) const {")
        body = REFMGR_H[start:start + 1400]
        stance = body.index("if (stanceNormalMode_ != StanceNormalMode::Plane && foot < N_CONTACTS && time < stanceNormalUntil_[foot].load()) {")
        self.assertIn("return vector3_t(stanceNormalX_[foot].load(), stanceNormalY_[foot].load(), stanceNormalZ_[foot].load());", body)
        # The terrain planner first (its own normals), then the held normal, then the plane, then the vertical.
        self.assertLess(body.index("terrainFootholdPlannerPtr_->getContactNormal(foot, time)"), stance)
        self.assertLess(stance, body.index("return vector3_t(-gx, -gy, 1.0).normalized();"))

    def test_stance_normals_are_updated_each_solve_for_the_current_contact_phase_only(self):
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::modifyReferences")
        body = REFMGR_CPP[start:start + 9000]
        call = body.index("updateStanceNormals(initTime, initState, modeSchedule);")
        # After contactSync and the cap (an advanced touchdown counts; the plane of this solve is what a latch reads),
        # before the swing / height updates.
        self.assertLess(body.index("applyContactSync(initTime, initState, modeSchedule);"), call)
        self.assertLess(body.index("updateTerrainSpeedCap(initTime, initState, modeSchedule);"), call)
        self.assertLess(call, body.index("adaptToCurrentGroundHeight(targetTrajectories, initState, initMode)"))
        start = REFMGR_CPP.index("void SwitchedModelReferenceManager::updateStanceNormals")
        update = REFMGR_CPP[start:REFMGR_CPP.index("void SwitchedModelReferenceManager::updateSwingOnSlope")]
        # Plane: every foot reads -inf, the plane path is untouched.
        self.assertIn("if (stanceNormalMode_ == StanceNormalMode::Plane) {", update)
        self.assertIn("stanceNormalUntil_[foot].store(kNone);", update)
        self.assertIn("const contact_flag_t contacts = modeNumber2StanceLeg(modeSchedule.modeAtTime(initTime));", update)
        # Latched: the plane of this solve on the first solve of a contact, then held; a foot out of contact forgets it.
        self.assertIn("const vector3_t planeNormal = (gx != 0.0 || gy != 0.0) ? vector3_t(-gx, -gy, 1.0).normalized() : vector3_t(0.0, 0.0, 1.0);", update)
        self.assertIn("} else if (stanceNormalHeld_[foot]) {", update)
        self.assertIn("normal = planeNormal;", update)
        out_of_contact = update.index("if (!contacts[foot]) {")
        self.assertIn("stanceNormalHeld_[foot] = false;", update[out_of_contact:out_of_contact + 200])
        # Measured: the contact frame's z axis (what rotationMatrixDistanceToPlane compares); a sole far from level is not held.
        self.assertIn("vector3_t n = pinocchio::updateFramePlacement(model, data, frameId).rotation().col(2);", update)
        self.assertIn("normal = soleNormal(foot);", update)
        self.assertIn("normal(2) < 0.5", update)
        # Tier: the latched normal unless the plane moved > 1 deg AND the sole is within 2 deg of the new plane; the
        # sole only arbitrates (the adopted normal is the plane's), FK runs only when the plane moved.
        self.assertIn("constexpr scalar_t kTierPlaneChangeCos = 0.99985;", update)
        self.assertIn("constexpr scalar_t kTierAgreeCos = 0.99939;", update)
        self.assertIn("if (tier && normal.dot(planeNormal) < kTierPlaneChangeCos) {", update)
        self.assertIn("if (sole.allFinite() && sole(2) > 0.5 && sole.normalized().dot(planeNormal) >= kTierAgreeCos) {", update)
        tier = update.index("if (tier && normal.dot(planeNormal) < kTierPlaneChangeCos) {")
        self.assertIn("normal = planeNormal;", update[tier:tier + 700])
        self.assertNotIn("normal = sole", update[tier:tier + 700])
        # Held until the end of the contact phase that contains the solve start, not into the next landing.
        self.assertIn("if (!modeNumber2StanceLeg(modes[e + 1])[foot]) {", update)
        self.assertIn("until = eventTimes[e];", update)

if __name__ == "__main__":
    unittest.main()
