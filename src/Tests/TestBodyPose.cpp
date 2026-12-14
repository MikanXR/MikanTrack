#include "TestCommon.h"

#include "ForearmReachWatch.h"
#include "WholeBodyFaceRatios.h"

// Synthetic tests for BodyPoseSolver. Everything it produces comes from 2D
// rays plus known body lengths - no pose model 3D - so every case here can be
// constructed exactly and checked to sub-millimetre.

namespace
{
BodyDimensions makeDimensions()
{
	BodyDimensions dimensions;
	dimensions.forearmLengthMeters= 0.25f;
	dimensions.upperArmLengthMeters= 0.30f;
	dimensions.shoulderWidthMeters= 0.40f;
	dimensions.headWidthMeters= 0.15f;
	dimensions.noseForwardMeters= 0.09f;
	return dimensions;
}

// Camera at the world origin, identity rotation, simple pinhole
constexpr float kFx= 600.f;
constexpr float kFy= 600.f;
constexpr float kCx= 320.f;
constexpr float kCy= 240.f;

glm::vec2 project(const glm::vec3& p)
{
	return glm::vec2(kFx * p.x / p.z + kCx, kFy * p.y / p.z + kCy);
}

// Two points separated by `separation`, both at `range` from the camera,
// symmetric about the +Z axis and offset vertically by `height`
void placeSymmetricPair(float separation, float range, float height,
						glm::vec3& outLeft, glm::vec3& outRight)
{
	const float half= separation * 0.5f;
	const float depth= std::sqrt(std::max(range * range - half * half - height * height, 0.01f));
	outLeft= glm::vec3(half, height, depth);
	outRight= glm::vec3(-half, height, depth);
}

struct TestRig
{
	CameraFrameResult camera;
	std::vector<const CameraFrameResult*> candidates;

	TestRig()
	{
		camera.cameraIndex= 0;
		camera.valid= true;
		camera.timestampMs= 1000.0;
		camera.hasExtrinsics= true;
		camera.markerFromCamera= glm::dmat4(1.0);
		camera.hasIntrinsics= true;
		camera.fx= kFx;
		camera.fy= kFy;
		camera.cx= kCx;
		camera.cy= kCy;
		camera.result.body.valid= true;
		camera.result.body.modelFrameIndex= 0;
		camera.result.body.confidence= 0.9f;
		camera.result.body.visibility.fill(1.f);
		candidates.push_back(&camera);
	}

	BodyPoseObservation& body() { return camera.result.body; }

	void setLandmark(ePoseLandmark landmark, const glm::vec3& worldPoint)
	{
		camera.result.body.imagePoints[(int)landmark]= glm::vec3(project(worldPoint), 0.f);
	}
	// Places both shoulders at a known separation so the solver can recover
	// their depth, which the elbow's root choice then leans on
	void setShoulders(float separation, float range)
	{
		glm::vec3 left, right;
		placeSymmetricPair(separation, range, -0.2f, left, right);
		setLandmark(ePoseLandmark::LEFT_SHOULDER, left);
		setLandmark(ePoseLandmark::RIGHT_SHOULDER, right);
	}
};

void setPoseWithWrist(HandPose& pose, int sideIndex, const glm::vec3& wristWorld, float confidence)
{
	pose= HandPose();
	pose.tracked= true;
	pose.side= (eHandSide)sideIndex;
	pose.confidence= confidence;
	pose.hasWorldPose= true;
	pose.palmOrientationWorld= glm::quat(1.f, 0.f, 0.f, 0.f);
	pose.skeleton.baseInPalm[(int)eFinger::Middle]= glm::vec3(0.04f, 0.f, 0.f);
	pose.palmPositionWorld= wristWorld + glm::vec3(0.04f, 0.f, 0.f);
}

// The same pose with the palm's forward axis turned to a given direction, the
// wrist kept where it was
void setPalmForward(HandPose& pose, const glm::vec3& wristWorld, const glm::vec3& palmForward)
{
	const glm::vec3 xAxis= glm::normalize(palmForward);
	const glm::vec3 reference= fabsf(xAxis.z) < 0.9f ? glm::vec3(0.f, 0.f, 1.f) : glm::vec3(0.f, 1.f, 0.f);
	const glm::vec3 yAxis= glm::normalize(glm::cross(reference, xAxis));
	const glm::vec3 zAxis= glm::cross(xAxis, yAxis);
	pose.palmOrientationWorld= glm::quat_cast(glm::mat3(xAxis, yAxis, zAxis));
	pose.palmPositionWorld= wristWorld + xAxis * pose.skeleton.baseInPalm[(int)eFinger::Middle].x;
}

bool nearlyEqual(const glm::vec3& a, const glm::vec3& b, float tolerance)
{
	return glm::length(a - b) <= tolerance;
}
} // namespace

static int runBodyPoseTest(const TestArgs&)
{
	int failures= 0;
	auto check= [&](bool bCondition, const char* name) {
		if (bCondition)
		{
			MIKAN_LOG_INFO("test-bodypose") << "PASS " << name;
		}
		else
		{
			MIKAN_LOG_ERROR("test-bodypose") << "FAIL " << name;
			failures++;
		}
	};

	const BodyDimensions dims= makeDimensions();
	const int leftElbow= (int)ePoseLandmark::LEFT_ELBOW;

	// (a) Known-separation depth: the core primitive behind the shoulders and
	// the head. Two rays plus a real-world separation fix the range.
	{
		glm::vec3 left, right;
		placeSymmetricPair(0.40f, 1.20f, 0.f, left, right);
		const glm::vec3 rayL= glm::normalize(left);
		const glm::vec3 rayR= glm::normalize(right);
		const float depth= BodyPoseSolver::depthFromKnownSeparation(rayL, rayR, 0.40f);
		check(fabsf(depth - 1.20f) < 1e-4f, "known-separation depth recovers range");

		// Parallel rays carry no separation information
		check(BodyPoseSolver::depthFromKnownSeparation(rayL, rayL, 0.40f) == 0.f,
			  "parallel rays report no depth");
	}

	// (b) Shoulders come from their own two rays plus the CALIBRATED
	// separation, independent of the arms and of any tracked hand. They have
	// to be independent: chained off the elbow they agreed with whichever
	// elbow candidate was chosen and could never contradict a wrong one.
	//
	// This construction is only sound because the separation is MEASURED. The
	// same code with an anatomical guess put shoulders 0.8 m too far away,
	// which is what the body measurement wizard exists to prevent.
	{
		TestRig rig;
		TrackingFrameResult fused;
		fused.timestampMs= 1000.0;
		glm::vec3 leftShoulder, rightShoulder;
		placeSymmetricPair(dims.shoulderWidthMeters, 1.10f, -0.2f, leftShoulder, rightShoulder);
		rig.setLandmark(ePoseLandmark::LEFT_SHOULDER, leftShoulder);
		rig.setLandmark(ePoseLandmark::RIGHT_SHOULDER, rightShoulder);

		BodyPoseSolver solver;
		solver.solve(rig.candidates, dims, fused);

		check(fused.poses[0].hasShoulder && fused.poses[1].hasShoulder,
			  "shoulders solved with no tracked hand");
		check(nearlyEqual(fused.poses[0].shoulderPositionWorld, leftShoulder, 1e-3f), "left shoulder exact");
		check(nearlyEqual(fused.poses[1].shoulderPositionWorld, rightShoulder, 1e-3f), "right shoulder exact");
	}

	// (c) Elbow: ray through the 2D landmark intersected with the
	// forearm-length sphere around the fused wrist, near root
	{
		TestRig rig;
		TrackingFrameResult fused;
		fused.timestampMs= 1000.0;
		const glm::vec3 wristWorld(0.10f, 0.05f, 1.00f);
		const glm::vec3 elbowTrue=
			wristWorld + glm::normalize(glm::vec3(0.3f, 0.2f, -0.8f)) * dims.forearmLengthMeters;
		setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
		rig.setLandmark(ePoseLandmark::LEFT_ELBOW, elbowTrue);
		// A shoulder one upper-arm length from the true elbow makes the cold
		// start unambiguous
		rig.body().visibility[(int)ePoseLandmark::RIGHT_SHOULDER]= 0.f;
		rig.body().visibility[(int)ePoseLandmark::LEFT_SHOULDER]= 0.f;

		BodyPoseSolver solver;
		solver.solve(rig.candidates, dims, fused);

		const glm::vec3 elbowSolved= fused.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);
		check(fused.poses[0].hasForearmPose, "elbow solved");
		check(fabsf(glm::length(elbowSolved - wristWorld) - dims.forearmLengthMeters) < 1e-4f,
			  "elbow sits one forearm length from the wrist");
	}

	// (c2) With a shoulder, the elbow comes off the circle where the two bone
	// spheres meet, so BOTH lengths hold and the landmark only picks a point
	// on it. The bone lengths must survive a badly wrong landmark.
	{
		const glm::vec3 shoulder(-0.25f, 0.10f, 1.05f);
		const glm::vec3 wrist(0.10f, 0.05f, 1.00f);
		BodyPoseSolver::BoneCircleHit circle;
		const glm::vec3 cameraPos(0.f);

		// A ray through a plausible elbow first: the solve has to recover it
		const glm::vec3 elbowTrue= shoulder +
			glm::normalize(glm::vec3(0.55f, -0.5f, 0.2f)) * dims.upperArmLengthMeters;
		const bool bSolved= BodyPoseSolver::solveElbowOnBoneCircle(
			shoulder, wrist, glm::length(elbowTrue - shoulder), glm::length(elbowTrue - wrist),
			cameraPos, glm::normalize(elbowTrue - cameraPos), circle);
		check(bSolved && circle.count >= 1, "bone circle solved");
		check(bSolved && glm::length(circle.candidates[0] - elbowTrue) < 1e-3f,
			  "the circle point nearest the ray IS the true elbow");

		// Now a ray pointing somewhere else entirely. The answer will be the
		// wrong point on the circle, but it must still be a REAL arm.
		BodyPoseSolver::BoneCircleHit wrongRay;
		const bool bWrongSolved= BodyPoseSolver::solveElbowOnBoneCircle(
			shoulder, wrist, dims.upperArmLengthMeters, dims.forearmLengthMeters,
			cameraPos, glm::normalize(glm::vec3(-0.9f, 0.4f, 0.2f)), wrongRay);
		const bool bBonesHold= bWrongSolved && wrongRay.count >= 1 &&
			fabsf(glm::length(wrongRay.candidates[0] - shoulder) - dims.upperArmLengthMeters) < 1e-4f &&
			fabsf(glm::length(wrongRay.candidates[0] - wrist) - dims.forearmLengthMeters) < 1e-4f;
		check(bBonesHold, "both bone lengths hold even for a badly wrong landmark");

		// A little past reach is a straight arm plus calibration error
		const float reach= dims.upperArmLengthMeters + dims.forearmLengthMeters;
		BodyPoseSolver::BoneCircleHit stretched;
		const glm::vec3 farWrist= shoulder + glm::vec3(0.f, 0.f, 1.f) * (reach + 0.03f);
		const bool bStretched= BodyPoseSolver::solveElbowOnBoneCircle(
			shoulder, farWrist, dims.upperArmLengthMeters, dims.forearmLengthMeters,
			cameraPos, glm::vec3(0.f, 0.f, 1.f), stretched);
		check(bStretched && stretched.bClamped && stretched.count == 1 &&
				  fabsf(glm::length(stretched.candidates[0] - shoulder) - dims.upperArmLengthMeters) < 1e-4f,
			  "an arm a little past full reach straightens instead of failing");

		// Far past reach is a broken shoulder, not a straight arm: declining
		// sends the caller back to the wrist alone rather than flinging the
		// elbow toward wherever the shoulder landed
		BodyPoseSolver::BoneCircleHit impossible;
		check(!BodyPoseSolver::solveElbowOnBoneCircle(
				  shoulder, shoulder + glm::vec3(0.f, 0.f, 1.f) * (reach * 2.f),
				  dims.upperArmLengthMeters, dims.forearmLengthMeters,
				  cameraPos, glm::vec3(0.f, 0.f, 1.f), impossible),
			  "an unreachable wrist declines the shoulder rather than trusting it");
	}

	// (c4) Occluded elbow: the arm is carried on the same bone circle, picked
	// by continuity instead of by the (missing) landmark ray. One hand
	// crossing the other elbow is routine on this rig, and the alternative -
	// holding the last elbow POSITION - stretches the forearm as soon as the
	// wrist moves, which is the whole reason to re-solve.
	{
		const glm::vec3 shoulder(-0.25f, 0.10f, 1.05f);
		const glm::vec3 wrist(0.10f, 0.05f, 1.00f);
		const glm::vec3 elbowTrue= shoulder +
			glm::normalize(glm::vec3(0.55f, -0.5f, 0.2f)) * dims.upperArmLengthMeters;
		const float upperArm= glm::length(elbowTrue - shoulder);
		const float forearm= glm::length(elbowTrue - wrist);

		// Continuity target = where the elbow was: it must come back exactly
		glm::vec3 held(0.f);
		const bool bHeld= BodyPoseSolver::solveElbowNearestTo(
			shoulder, wrist, upperArm, forearm, elbowTrue, held);
		check(bHeld && glm::length(held - elbowTrue) < 1e-4f,
			  "with the elbow unseen, continuity recovers the same point on the circle");

		// Now the WRIST MOVES while the elbow is still unseen. Both bones must
		// still hold exactly - a held position could not do this - and the
		// elbow must slide, not jump.
		// Moved ALONG the forearm, the direction a held elbow cannot absorb
		const glm::vec3 movedWrist=
			wrist + glm::normalize(wrist - elbowTrue) * 0.05f + glm::vec3(0.f, -0.02f, 0.f);
		glm::vec3 slid(0.f);
		const bool bSlid= BodyPoseSolver::solveElbowNearestTo(
			shoulder, movedWrist, upperArm, forearm, held, slid);
		const bool bBonesHold= bSlid &&
			fabsf(glm::length(slid - shoulder) - upperArm) < 1e-4f &&
			fabsf(glm::length(slid - movedWrist) - forearm) < 1e-4f;
		check(bBonesHold, "both bone lengths hold exactly while the wrist moves unseen");
		check(bSlid && glm::length(slid - held) < 0.05f,
			  "the dead-reckoned elbow slides along the circle rather than jumping");

		// The held-position alternative, measured rather than asserted: it
		// leaves the forearm the wrong length, which is what breaks a rig
		const float heldPositionForearm= glm::length(held - movedWrist);
		MIKAN_LOG_INFO("test-bodypose")
			<< "(c4) holding the elbow POSITION would make the forearm "
			<< heldPositionForearm * 1000.f << " mm against a true " << forearm * 1000.f << " mm";
		check(fabsf(heldPositionForearm - forearm) > 0.03f,
			  "negative control: holding the position really does break the bone length");
	}

	// (c3) The regression this replaced: a shoulder at the WRIST'S RANGE.
	// Solving the elbow from the ray and checking the upper arm afterwards is
	// blind there - the two ray solutions straddle the wrist depth almost
	// symmetrically, so both look like plausible upper arms and the nearer,
	// wrong one can score better. Over recording 2026-08-14_20-46-03 that put
	// the left elbow 23 cm TOWARD the camera from the wrist, at shoulder
	// height, for every frame. Reaching forward, the elbow trails.
	{
		TestRig rig;
		TrackingFrameResult fused;
		fused.timestampMs= 1000.0;

		// Shoulder and wrist at the same range, wrist reaching toward the
		// camera and inboard; the true elbow hangs below and behind
		const glm::vec3 shoulderTrue(-0.28f, 0.16f, 0.95f);
		const glm::vec3 wristWorld(-0.02f, 0.26f, 0.92f);
		const glm::vec3 elbowTrue= shoulderTrue + glm::normalize(glm::vec3(0.25f, 0.30f, 0.55f)) *
			dims.upperArmLengthMeters;

		setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
		rig.setShoulders(dims.shoulderWidthMeters, glm::length(shoulderTrue));
		rig.setLandmark(ePoseLandmark::LEFT_SHOULDER, shoulderTrue);
		rig.setLandmark(ePoseLandmark::LEFT_ELBOW, elbowTrue);

		BodyPoseSolver solver;
		solver.solve(rig.candidates, dims, fused);

		const glm::vec3 elbow= fused.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);
		check(fused.poses[0].hasForearmPose, "reaching-forward elbow solved");
		check(glm::length(elbow) > glm::length(wristWorld) - 0.05f,
			  "a reaching arm keeps the elbow behind the wrist, not toward the camera");
		check(fabsf(glm::length(elbow - fused.poses[0].shoulderPositionWorld) -
					dims.upperArmLengthMeters) < 1e-3f,
			  "the solved elbow is exactly one upper arm from the solved shoulder");
	}

	// (c5) An arm that swings fast and comes back has to come back with it.
	// The root choice predicts from the previous elbow, so a predictor that
	// LAGS the arm keeps endorsing the pose the arm has already left, and the
	// wrong point of the circle can be taken mid-swing and then held forever -
	// the smoothed direction converges onto it and endorses it harder. Measured
	// on recording 2026-08-16_15-03-53: the left elbow spent the last 2.5 s at
	// shoulder height, 25 cm from where the images put it, while the correct
	// circle point stayed nearer the elbow ray on every one of those frames.
	//
	// The arm swivels about its own shoulder-to-wrist axis here, so the bone
	// circle is fixed and only the point on it moves: exactly the degree of
	// freedom the root choice owns.
	{
		TestRig rig;
		glm::vec3 leftShoulder, rightShoulder;
		placeSymmetricPair(dims.shoulderWidthMeters, 1.10f, -0.2f, leftShoulder, rightShoulder);
		rig.setLandmark(ePoseLandmark::LEFT_SHOULDER, leftShoulder);
		rig.setLandmark(ePoseLandmark::RIGHT_SHOULDER, rightShoulder);

		const glm::vec3 wristWorld= leftShoulder + glm::vec3(0.05f, 0.35f, -0.10f);
		const glm::vec3 axis= glm::normalize(wristWorld - leftShoulder);
		const glm::vec3 planeX= glm::normalize(glm::cross(glm::vec3(0.f, 0.f, 1.f), axis));
		const glm::vec3 planeY= glm::cross(axis, planeX);

		// Any target off the circle's axis picks the circle point at that
		// angle, so this generates exact swivel poses without duplicating the
		// circle math
		auto trueElbowAt= [&](float angle) {
			glm::vec3 elbow(0.f);
			BodyPoseSolver::solveElbowNearestTo(
				leftShoulder, wristWorld, dims.upperArmLengthMeters, dims.forearmLengthMeters,
				leftShoulder + planeX * cosf(angle) + planeY * sinf(angle), elbow);
			return elbow;
		};

		BodyPoseSolver solver;
		int modelFrame= 0;
		double timestampMs= 1000.0;
		auto step= [&](float angle) {
			const glm::vec3 elbowTrue= trueElbowAt(angle);
			rig.body().modelFrameIndex= ++modelFrame;
			rig.setLandmark(ePoseLandmark::LEFT_ELBOW, elbowTrue);

			TrackingFrameResult fused;
			// The model cadence measured on this rig, not the camera rate
			timestampMs+= 64.0;
			fused.timestampMs= timestampMs;
			setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
			solver.solve(rig.candidates, dims, fused);
			return glm::length(
				fused.poses[0].getElbowPositionWorld(dims.forearmLengthMeters) - elbowTrue);
		};

		// Out and back through a pose where the two circle points MERGE, which
		// is where a wrong root gets seeded: while they are one point the
		// choice carries no information, and whichever branch the predictor is
		// nearest as they separate again is the one that gets held.
		constexpr float kRestAngle= 5.0f;
		constexpr float kSwingRadians= -1.0f;
		constexpr int kSwingFrames= 3;
		for (int i= 0; i < 4; ++i)
			step(kRestAngle); // settle
		for (int i= 1; i <= kSwingFrames; ++i)
			step(kRestAngle + kSwingRadians * (float)i / (float)kSwingFrames);
		for (int i= kSwingFrames - 1; i >= 0; --i)
			step(kRestAngle + kSwingRadians * (float)i / (float)kSwingFrames);

		// Long enough for the direction smoothing to give back what it borrowed
		// through the swing: what is under test is WHICH point of the circle,
		// not the filter's settling time
		float error= 0.f;
		for (int i= 0; i < 8; ++i)
			error= step(kRestAngle);

		MIKAN_LOG_INFO("test-bodypose")
			<< "(c5) elbow error after the swing returns: " << error * 1000.f << " mm";
		check(error < 0.02f, "the elbow returns with the arm after a fast swing");

		// Named explicitly, because 'near the truth' and 'on the right root'
		// only look alike while the solve is working: the failure this covers
		// parks the elbow on the OTHER point of the same circle.
		BodyPoseSolver::BoneCircleHit pair;
		const glm::vec3 elbowTrue= trueElbowAt(kRestAngle);
		if (BodyPoseSolver::solveElbowOnBoneCircle(
				leftShoulder, wristWorld, dims.upperArmLengthMeters, dims.forearmLengthMeters,
				glm::vec3(0.f), glm::normalize(elbowTrue), pair) &&
			pair.count == 2)
		{
			MIKAN_LOG_INFO("test-bodypose")
				<< "(c5) the root not taken sits " << glm::length(pair.candidates[1] - elbowTrue) * 1000.f
				<< " mm away";
			check(glm::length(pair.candidates[1] - elbowTrue) > 0.10f,
				  "(c5) fixture: the wrong root is a wide miss, not a near-tie");
		}
	}

	// (c6) The elbow ray does NOT get to overrule continuity, however long and
	// however decisively it disagrees. This is deliberate and it was measured:
	// letting it overrule looks obviously right - the ray is the only new
	// evidence each frame - but over recording 2026-08-16_02-32-33, with both
	// elbows plainly down in the recorded frames, the ray preferred the
	// shoulder-height root for 7 consecutive model frames by 15-36 mm. An
	// override tuned to fire where the ray IS right (2026-08-16_15-03-53, a
	// steady 10-15 mm) also fires there: the two cases' margins and absolute
	// fits overlap. Across six recordings it bought nothing and cost that one
	// arm 32 jumps over 100 mm.
	//
	// So the arm holds its root here. What actually stopped the field failure
	// is (c5) - predicting from the unsmoothed direction, so the wrong root is
	// not taken in the first place. If a wrong root ever needs taking back, the
	// evidence has to come from somewhere other than this ray.
	{
		TestRig rig;
		glm::vec3 leftShoulder, rightShoulder;
		placeSymmetricPair(dims.shoulderWidthMeters, 1.10f, -0.2f, leftShoulder, rightShoulder);
		rig.setLandmark(ePoseLandmark::LEFT_SHOULDER, leftShoulder);
		rig.setLandmark(ePoseLandmark::RIGHT_SHOULDER, rightShoulder);

		const glm::vec3 wristWorld= leftShoulder + glm::vec3(0.05f, 0.35f, -0.10f);
		const glm::vec3 axis= glm::normalize(wristWorld - leftShoulder);
		const glm::vec3 planeX= glm::normalize(glm::cross(glm::vec3(0.f, 0.f, 1.f), axis));
		const glm::vec3 planeY= glm::cross(axis, planeX);

		auto trueElbowAt= [&](float angle) {
			glm::vec3 elbow(0.f);
			BodyPoseSolver::solveElbowNearestTo(
				leftShoulder, wristWorld, dims.upperArmLengthMeters, dims.forearmLengthMeters,
				leftShoulder + planeX * cosf(angle) + planeY * sinf(angle), elbow);
			return elbow;
		};

		BodyPoseSolver solver;
		int modelFrame= 0;
		double timestampMs= 1000.0;
		// The palm lies along the held forearm once that is known, so the wrist
		// has no objection to the held root and the ray is the only thing
		// arguing for the other one
		bool bPalmAlongHeld= false;
		glm::vec3 palmForward(1.f, 0.f, 0.f);
		auto step= [&](const glm::vec3& landmarkFrom) {
			rig.body().modelFrameIndex= ++modelFrame;
			rig.setLandmark(ePoseLandmark::LEFT_ELBOW, landmarkFrom);

			TrackingFrameResult fused;
			timestampMs+= 64.0;
			fused.timestampMs= timestampMs;
			setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
			if (bPalmAlongHeld)
				setPalmForward(fused.poses[0], wristWorld, palmForward);
			solver.solve(rig.candidates, dims, fused);
			return fused.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);
		};

		// Let the arm settle wherever it settles, then take the OTHER point of
		// its own circle as the truth it now has to reach. Reading the held
		// root out of the solver rather than prescribing one keeps the fixture
		// honest about which candidate the cold start actually took.
		glm::vec3 held(0.f);
		for (int i= 0; i < 5; ++i)
			held= step(trueElbowAt(1.1f));
		palmForward= glm::normalize(wristWorld - held);
		bPalmAlongHeld= true;

		BodyPoseSolver::BoneCircleHit pair;
		const bool bPair= BodyPoseSolver::solveElbowOnBoneCircle(
			leftShoulder, wristWorld, dims.upperArmLengthMeters, dims.forearmLengthMeters,
			glm::vec3(0.f), glm::normalize(held), pair);
		check(bPair && pair.count == 2, "(c6) fixture: the elbow ray admits two circle points");
		if (bPair && pair.count == 2)
		{
			const glm::vec3 moved= pair.candidates[1];
			check(glm::length(moved - held) > 0.10f, "(c6) fixture: the two roots are far apart");

			// The ray now points squarely at the other root, and keeps doing so
			float drift= 0.f;
			for (int i= 0; i < 10; ++i)
				drift= glm::length(step(moved) - held);
			MIKAN_LOG_INFO("test-bodypose")
				<< "(c6) after 10 contradicting frames the elbow has moved " << drift * 1000.f
				<< " mm, against " << glm::length(moved - held) * 1000.f << " mm to the ray's root";
			check(drift < 0.10f, "a contradicting ray does not take the root from continuity");

			// The ray is not being ignored, only demoted: the held root still
			// tracks it around its own side of the circle
			check(drift > 0.001f, "the held root still follows the ray on its own side");
		}
	}

	// (c7) The wrist takes a wrong root back. The elbow ray cannot (c6), but the
	// palm is measured by the hand pipeline, apart from the body model: a held
	// root whose forearm asks the wrist for a bend no wrist makes, while the
	// other root asks for an ordinary one, gives way after a run of model frames.
	{
		TestRig rig;
		glm::vec3 leftShoulder, rightShoulder;
		placeSymmetricPair(dims.shoulderWidthMeters, 1.10f, -0.2f, leftShoulder, rightShoulder);
		rig.setLandmark(ePoseLandmark::LEFT_SHOULDER, leftShoulder);
		rig.setLandmark(ePoseLandmark::RIGHT_SHOULDER, rightShoulder);

		const glm::vec3 wristWorld= leftShoulder + glm::vec3(0.05f, 0.35f, -0.10f);
		const glm::vec3 axis= glm::normalize(wristWorld - leftShoulder);
		const glm::vec3 planeX= glm::normalize(glm::cross(glm::vec3(0.f, 0.f, 1.f), axis));
		const glm::vec3 planeY= glm::cross(axis, planeX);
		glm::vec3 seedElbow(0.f);
		BodyPoseSolver::solveElbowNearestTo(
			leftShoulder, wristWorld, dims.upperArmLengthMeters, dims.forearmLengthMeters,
			leftShoulder + planeX * cosf(1.1f) + planeY * sinf(1.1f), seedElbow);

		// One arm under one solver. The elbow landmark stays on the held root
		// throughout, so the ray never argues for the switch.
		struct Arm
		{
			BodyPoseSolver solver;
			int modelFrame= 0;
			double timestampMs= 1000.0;
			TrackingFrameResult fused;
		};
		auto step= [&](Arm& arm, const glm::vec3& landmark, const glm::vec3& palmForward, float handConfidence,
					   bool bNewModelFrame) {
			if (bNewModelFrame)
				arm.modelFrame++;
			rig.body().modelFrameIndex= arm.modelFrame;
			rig.setLandmark(ePoseLandmark::LEFT_ELBOW, landmark);

			arm.fused= TrackingFrameResult();
			arm.timestampMs+= bNewModelFrame ? 64.0 : 16.0;
			arm.fused.timestampMs= arm.timestampMs;
			setPoseWithWrist(arm.fused.poses[0], 0, wristWorld, handConfidence);
			setPalmForward(arm.fused.poses[0], wristWorld, palmForward);
			arm.solver.solve(rig.candidates, dims, arm.fused);
			return arm.fused.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);
		};

		// Where the arm settles, and the other point of its circle. The settle
		// runs under a neutral palm for fewer frames than the check needs, so it
		// cannot switch.
		glm::vec3 held(0.f);
		{
			Arm probe;
			for (int i= 0; i < 5; ++i)
				held= step(probe, seedElbow, glm::vec3(1.f, 0.f, 0.f), 0.8f, true);
		}
		BodyPoseSolver::BoneCircleHit pair;
		const bool bPair= BodyPoseSolver::solveElbowOnBoneCircle(
			leftShoulder, wristWorld, dims.upperArmLengthMeters, dims.forearmLengthMeters,
			glm::vec3(0.f), glm::normalize(held), pair);
		check(bPair && pair.count == 2, "(c7) fixture: the elbow ray admits two circle points");
		if (bPair && pair.count == 2)
		{
			const glm::vec3 other= pair.candidates[1];
			const glm::vec3 heldForward= glm::normalize(wristWorld - held);
			const glm::vec3 otherForward= glm::normalize(wristWorld - other);
			const float rootAngle=
				glm::degrees(acosf(std::clamp(glm::dot(heldForward, otherForward), -1.f, 1.f)));
			MIKAN_LOG_INFO("test-bodypose") << "(c7) the two roots' forearms are " << rootAngle << " degrees apart";
			check(rootAngle > 80.f, "(c7) fixture: the two roots ask for very different wrists");

			// A palm at a given angle from the held forearm, turned toward the
			// other root's
			const glm::vec3 towardOther=
				glm::normalize(otherForward - heldForward * glm::dot(otherForward, heldForward));
			auto palmAt= [&](float degreesFromHeld) {
				const float radians= glm::radians(degreesFromHeld);
				return heldForward * cosf(radians) + towardOther * sinf(radians);
			};
			// The palm lies along the other root's forearm: the held root's
			// wrist is bent by the whole angle between them
			const glm::vec3 impossiblePalm= otherForward;

			auto settle= [&](Arm& arm) {
				for (int i= 0; i < 5; ++i)
					step(arm, held, heldForward, 0.8f, true);
			};

			// Exactly the run it takes, with repeated observations between the
			// model frames adding nothing to it
			{
				Arm arm;
				settle(arm);
				bool bSwitchedEarly= false;
				for (int i= 0; i < 5; ++i)
				{
					step(arm, held, impossiblePalm, 0.8f, true);
					bSwitchedEarly|= arm.fused.armSolve[0].bRootSwitched;
				}
				check(arm.fused.armSolve[0].wristBendDegrees > 75.f,
					  "(c7) the held root reports the wrist bend it asks for");
				glm::vec3 elbow(0.f);
				for (int i= 0; i < 10; ++i)
				{
					elbow= step(arm, held, impossiblePalm, 0.8f, false);
					bSwitchedEarly|= arm.fused.armSolve[0].bRootSwitched;
				}
				check(!bSwitchedEarly && glm::length(elbow - held) < 0.02f,
					  "(c7) one model frame short of the run, the root holds, however often that frame repeats");

				step(arm, held, impossiblePalm, 0.8f, true);
				check(arm.fused.armSolve[0].bRootSwitched, "(c7) the root switches on the frame that completes the run");
				step(arm, held, impossiblePalm, 0.8f, false);
				check(!arm.fused.armSolve[0].bRootSwitched, "(c7) the switch is reported on its own model frame only");

				bool bSwitchedAgain= false;
				for (int i= 0; i < 20; ++i)
				{
					elbow= step(arm, held, impossiblePalm, 0.8f, true);
					bSwitchedAgain|= arm.fused.armSolve[0].bRootSwitched;
				}
				MIKAN_LOG_INFO("test-bodypose")
					<< "(c7) after the switch the elbow sits " << glm::length(elbow - other) * 1000.f
					<< " mm from the other root, wrist bend " << arm.fused.armSolve[0].wristBendDegrees << " deg";
				check(!bSwitchedAgain && glm::length(elbow - other) < 0.02f,
					  "(c7) the elbow lands on the other root and stays");
			}

			// A hand too weak to trust its palm does not count
			{
				Arm arm;
				settle(arm);
				bool bSwitched= false;
				for (int i= 0; i < 12; ++i)
				{
					step(arm, held, impossiblePalm, 0.4f, true);
					bSwitched|= arm.fused.armSolve[0].bRootSwitched;
				}
				check(!bSwitched, "(c7) a low-confidence hand does not take the root");
			}

			// A wrist bent hard but possibly holds its root
			{
				Arm arm;
				settle(arm);
				bool bSwitched= false;
				for (int i= 0; i < 12; ++i)
				{
					step(arm, held, palmAt(60.f), 0.8f, true);
					bSwitched|= arm.fused.armSolve[0].bRootSwitched;
				}
				check(!bSwitched, "(c7) a wrist bent 60 degrees does not take the root");
			}

			// A palm that fits neither root says nothing about which is right
			{
				Arm arm;
				settle(arm);
				bool bSwitched= false;
				for (int i= 0; i < 12; ++i)
				{
					step(arm, held, -glm::normalize(heldForward + otherForward), 0.8f, true);
					bSwitched|= arm.fused.armSolve[0].bRootSwitched;
				}
				check(!bSwitched, "(c7) a palm that fits neither root does not take the root");
			}

			// A held root with an impossible wrist keeps the arm when the other
			// root's wrist is no ordinary one either: a misread palm reads so
			{
				Arm arm;
				settle(arm);
				bool bSwitched= false;
				for (int i= 0; i < 12; ++i)
				{
					step(arm, held, palmAt(rootAngle + 45.f), 0.8f, true);
					bSwitched|= arm.fused.armSolve[0].bRootSwitched;
				}
				check(!bSwitched, "(c7) a palm 45 degrees off the other root does not take the root");
			}

			// An interrupted run starts over
			{
				Arm arm;
				settle(arm);
				bool bSwitched= false;
				for (int round= 0; round < 3; ++round)
				{
					for (int i= 0; i < 5; ++i)
					{
						step(arm, held, impossiblePalm, 0.8f, true);
						bSwitched|= arm.fused.armSolve[0].bRootSwitched;
					}
					step(arm, held, heldForward, 0.8f, true);
				}
				check(!bSwitched, "(c7) a run broken by one possible frame starts over");
			}
		}
	}

	// (c8) The forearm reach shortfall: how far the elbow ray passes outside
	// the sphere of one forearm about the wrist. Zero when the ray reaches it,
	// the gap when it does not, whatever root the arm ends on.
	{
		const glm::vec3 elbowSeen(0.30f, 0.05f, 1.05f);
		const glm::vec3 ray= glm::normalize(elbowSeen);
		const glm::vec3 across= glm::normalize(glm::cross(ray, glm::vec3(0.f, 1.f, 0.f)));

		auto shortfallAt= [&](float wristFromRay) {
			TestRig rig;
			rig.setShoulders(dims.shoulderWidthMeters, 1.10f);
			rig.body().modelFrameIndex= 1;
			rig.setLandmark(ePoseLandmark::LEFT_ELBOW, elbowSeen);

			BodyPoseSolver solver;
			TrackingFrameResult fused;
			fused.timestampMs= 1000.0;
			setPoseWithWrist(fused.poses[0], 0, elbowSeen + across * wristFromRay, 0.8f);
			solver.solve(rig.candidates, dims, fused);
			return fused.armSolve[0].forearmReachShortfallMeters;
		};

		check(shortfallAt(dims.forearmLengthMeters - 0.05f) == 0.f, "(c8) a ray within the forearm's reach has no shortfall");
		const float shortfall= shortfallAt(dims.forearmLengthMeters + 0.05f);
		MIKAN_LOG_INFO("test-bodypose") << "(c8) a ray 50 mm out of reach reports " << shortfall * 1000.f << " mm";
		check(fabsf(shortfall - 0.05f) < 1e-3f, "(c8) a ray out of reach reports the gap");
	}

	// (c9) The forearm reach warning: a shortfall has to last before it warns,
	// the warning names the length the worst frame needs, and it outlives the
	// lift that raised it by a few seconds
	{
		const float forearm= dims.forearmLengthMeters;
		ForearmReachWatch watch;
		double timestampMs= 1000.0;
		auto step= [&](float leftShortfall, float rightShortfall) {
			TrackingFrameResult fused;
			timestampMs+= 33.0;
			fused.timestampMs= timestampMs;
			fused.armSolve[0].forearmReachShortfallMeters= leftShortfall;
			fused.armSolve[1].forearmReachShortfallMeters= rightShortfall;
			return watch.update(fused, forearm);
		};

		bool bWarned= false;
		for (int i= 0; i < 20; ++i)
			bWarned|= step(0.f, 0.f) > 0.f;
		for (int i= 0; i < 20; ++i)
			bWarned|= step(0.01f, 0.f) > 0.f;
		check(!bWarned, "(c9) no shortfall, or one inside the landmark's noise, raises no warning");

		for (int i= 0; i < 40; ++i)
			bWarned|= step(0.f, forearm * 0.6f) > 0.f;
		check(!bWarned, "(c9) a ray far off the arm raises no warning");

		// 9 frames span 264 ms from the first, short of the run
		for (int i= 0; i < 9; ++i)
			bWarned|= step(0.03f, 0.f) > 0.f;
		check(!bWarned, "(c9) a short run raises no warning");
		step(0.f, 0.f);
		for (int i= 0; i < 9; ++i)
			bWarned|= step(0.03f, 0.f) > 0.f;
		check(!bWarned, "(c9) a broken run starts over");

		float needed= 0.f;
		for (int i= 0; i < 3; ++i)
			needed= step(0.05f, 0.f);
		check(fabsf(needed - (forearm + 0.05f)) < 1e-6f, "(c9) a run that lasts warns with the length its worst frame needs");
		needed= step(0.02f, 0.04f);
		check(fabsf(needed - (forearm + 0.05f)) < 1e-6f, "(c9) the warning keeps its peak across both arms");

		// 5 seconds past the last warning frame is 151 frames of 33 ms
		for (int i= 0; i < 150; ++i)
			needed= step(0.f, 0.f);
		check(needed > 0.f, "(c9) the warning outlives the lift");
		for (int i= 0; i < 3; ++i)
			needed= step(0.f, 0.f);
		check(needed == 0.f, "(c9) the warning clears");

		for (int i= 0; i < 12; ++i)
			needed= step(0.03f, 0.f);
		check(fabsf(needed - (forearm + 0.03f)) < 1e-6f, "(c9) a later warning starts from its own peak");
		timestampMs+= 5000.0;
		check(step(0.03f, 0.f) == 0.f, "(c9) a jump in time starts the watch over");
	}

	// (d) The shoulder RAY breaks the cold-start tie: the two intersections
	// are ~40cm apart, and one of them can be too far from the shoulder ray
	// to be reachable by any upper arm - a test that needs no shoulder DEPTH,
	// which matters because the shoulder is solved by chaining off this very
	// elbow and so cannot arbitrate its own input.
	{
		TestRig rig;
		TrackingFrameResult fused;
		fused.timestampMs= 1000.0;
		const glm::vec3 wristWorld(0.f, 0.f, 1.00f);
		// The near candidate lies toward the camera; the far one away from it
		const glm::vec3 elbowTrue=
			wristWorld + glm::normalize(glm::vec3(0.35f, 0.15f, -0.9f)) * dims.forearmLengthMeters;
		setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
		rig.setLandmark(ePoseLandmark::LEFT_ELBOW, elbowTrue);
		// A shoulder ray passing right by the near candidate, so only that
		// candidate is reachable
		rig.setLandmark(ePoseLandmark::LEFT_SHOULDER,
						elbowTrue + glm::vec3(0.05f, -dims.upperArmLengthMeters, 0.f));

		BodyPoseSolver solver;
		solver.solve(rig.candidates, dims, fused);

		const glm::vec3 elbowSolved= fused.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);
		const float trueSign= glm::dot(elbowTrue - wristWorld, glm::vec3(0.f, 0.f, 1.f));
		const float solvedSign= glm::dot(elbowSolved - wristWorld, glm::vec3(0.f, 0.f, 1.f));
		check(fused.poses[0].hasForearmPose && (trueSign * solvedSign) > 0.f,
			  "shoulder ray picks the reachable root");

		// With no shoulder in view there is nothing to break the tie, so the
		// desk prior (elbow behind the wrist) applies
		TestRig blindRig;
		TrackingFrameResult blindFused;
		blindFused.timestampMs= 1000.0;
		setPoseWithWrist(blindFused.poses[0], 0, wristWorld, 0.8f);
		blindRig.setLandmark(ePoseLandmark::LEFT_ELBOW, elbowTrue);
		blindRig.body().visibility[(int)ePoseLandmark::LEFT_SHOULDER]= 0.f;
		BodyPoseSolver blindSolver;
		blindSolver.solve(blindRig.candidates, dims, blindFused);
		const glm::vec3 blindElbow= blindFused.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);
		check(glm::dot(blindElbow - wristWorld, glm::vec3(0.f, 0.f, 1.f)) > 0.f,
			  "no shoulder falls back to the behind-the-wrist prior");
	}

	// (d2) With no history and two valid points on the bone circle, the
	// avatar's elbow seed picks the arm when one is configured, and only
	// without one does the desk prior (the candidate farther from the camera)
	// decide. The seed here points at the NEARER candidate, the one the desk
	// prior would reject, so the two rules disagree.
	{
		glm::vec3 leftShoulder, rightShoulder;
		placeSymmetricPair(dims.shoulderWidthMeters, 1.10f, -0.2f, leftShoulder, rightShoulder);
		const glm::vec3 wristWorld= leftShoulder + glm::vec3(0.05f, 0.35f, -0.10f);
		const glm::vec3 axis= glm::normalize(wristWorld - leftShoulder);
		const glm::vec3 planeX= glm::normalize(glm::cross(glm::vec3(0.f, 0.f, 1.f), axis));
		const glm::vec3 planeY= glm::cross(axis, planeX);

		// The first elbow on a fixed sweep of the circle whose ray admits two
		// well separated circle points
		bool bFoundPair= false;
		glm::vec3 landmarkElbow(0.f);
		BodyPoseSolver::BoneCircleHit pair;
		for (int i= 0; i < 21 && !bFoundPair; ++i)
		{
			const float angle= 0.3f * (float)i;
			glm::vec3 elbow(0.f);
			if (!BodyPoseSolver::solveElbowNearestTo(
					leftShoulder, wristWorld, dims.upperArmLengthMeters, dims.forearmLengthMeters,
					leftShoulder + planeX * cosf(angle) + planeY * sinf(angle), elbow))
				continue;
			BodyPoseSolver::BoneCircleHit hit;
			if (BodyPoseSolver::solveElbowOnBoneCircle(
					leftShoulder, wristWorld, dims.upperArmLengthMeters, dims.forearmLengthMeters,
					glm::vec3(0.f), glm::normalize(elbow), hit) &&
				hit.count == 2 && glm::length(hit.candidates[0] - hit.candidates[1]) > 0.10f)
			{
				bFoundPair= true;
				landmarkElbow= elbow;
				pair= hit;
			}
		}
		check(bFoundPair, "(d2) fixture: an elbow ray admits two well separated circle points");
		if (bFoundPair)
		{
			const bool bFirstFarther= glm::length(pair.candidates[0]) >= glm::length(pair.candidates[1]);
			const glm::vec3 fartherCandidate= bFirstFarther ? pair.candidates[0] : pair.candidates[1];
			const glm::vec3 nearerCandidate= bFirstFarther ? pair.candidates[1] : pair.candidates[0];

			auto coldSolve= [&](const BodyDimensions& dimensions) {
				TestRig rig;
				rig.setLandmark(ePoseLandmark::LEFT_SHOULDER, leftShoulder);
				rig.setLandmark(ePoseLandmark::RIGHT_SHOULDER, rightShoulder);
				rig.setLandmark(ePoseLandmark::LEFT_ELBOW, landmarkElbow);
				TrackingFrameResult fused;
				fused.timestampMs= 1000.0;
				setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
				BodyPoseSolver solver;
				solver.solve(rig.candidates, dimensions, fused);
				return fused.poses[0].hasForearmPose
					? fused.poses[0].getElbowPositionWorld(dimensions.forearmLengthMeters)
					: glm::vec3(0.f);
			};

			const glm::vec3 unseededElbow= coldSolve(dims);

			BodyDimensions seeded= dims;
			seeded.bHasElbowSeed[0]= true;
			seeded.elbowSeedOffsetMeters[0]= nearerCandidate - leftShoulder;
			const glm::vec3 seededElbow= coldSolve(seeded);

			MIKAN_LOG_INFO("test-bodypose")
				<< "(d2) unseeded elbow (" << unseededElbow.x << ", " << unseededElbow.y << ", "
				<< unseededElbow.z << "), seeded elbow (" << seededElbow.x << ", " << seededElbow.y << ", "
				<< seededElbow.z << "), candidates " << glm::length(fartherCandidate - nearerCandidate) * 1000.f
				<< " mm apart";
			check(nearlyEqual(unseededElbow, fartherCandidate, 0.01f),
				  "with no seed the cold start takes the candidate farther from the camera");
			check(nearlyEqual(seededElbow, nearerCandidate, 0.01f),
				  "an elbow seed takes the cold start to the candidate nearest the seed");
		}
	}

	// (e) Grazing ray clamps to the sphere and stays continuous through
	// tangency, rather than switching to a different estimator
	{
		auto solveWithMiss= [&](float missFactor) -> glm::vec3 {
			TestRig rig;
			TrackingFrameResult fused;
			fused.timestampMs= 1000.0;
			const glm::vec3 wristWorld(0.10f, 0.05f, 1.00f);
			setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
			const glm::vec3 closestPoint=
				wristWorld + glm::vec3(0.f, 1.f, 0.f) * (dims.forearmLengthMeters * missFactor);
			rig.setLandmark(ePoseLandmark::LEFT_ELBOW, closestPoint);
			rig.body().visibility[(int)ePoseLandmark::LEFT_SHOULDER]= 0.f;
			rig.body().visibility[(int)ePoseLandmark::RIGHT_SHOULDER]= 0.f;

			BodyPoseSolver solver;
			solver.solve(rig.candidates, dims, fused);
			check(fused.poses[0].hasForearmPose, "grazing-ray elbow solved");
			return fused.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);
		};

		const glm::vec3 wristWorld(0.10f, 0.05f, 1.00f);
		const glm::vec3 missed= solveWithMiss(1.05f);
		check(fabsf(glm::length(missed - wristWorld) - dims.forearmLengthMeters) < 1e-4f,
			  "clamped elbow sits one forearm length from the wrist");
		check(nearlyEqual(solveWithMiss(1.0005f), solveWithMiss(0.9995f), 0.02f),
			  "elbow continuous across tangency");
	}

	// (f) A repeated observation HOLDS: the elbow rides the fresh wrist
	// through the held direction rather than re-intersecting a stale ray, and
	// the shoulder keeps its torso-fixed world position
	{
		TestRig rig;
		const glm::vec3 wristA(0.10f, 0.05f, 1.00f);
		const glm::vec3 elbowTrue=
			wristA + glm::normalize(glm::vec3(0.3f, 0.2f, -0.8f)) * dims.forearmLengthMeters;
		rig.setLandmark(ePoseLandmark::LEFT_ELBOW, elbowTrue);
		rig.setShoulders(dims.shoulderWidthMeters, 1.10f);

		BodyPoseSolver solver;
		TrackingFrameResult first;
		first.timestampMs= 1000.0;
		setPoseWithWrist(first.poses[0], 0, wristA, 0.8f);
		solver.solve(rig.candidates, dims, first);
		const glm::vec3 elbowA= first.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);
		const glm::vec3 dirA= glm::normalize(elbowA - wristA);
		const glm::vec3 shoulderA= first.poses[0].shoulderPositionWorld;

		// Same observation (same modelFrameIndex), wrist moved 10 cm
		const glm::vec3 wristB= wristA + glm::vec3(0.10f, 0.f, 0.f);
		TrackingFrameResult second;
		second.timestampMs= 1033.0;
		setPoseWithWrist(second.poses[0], 0, wristB, 0.8f);
		solver.solve(rig.candidates, dims, second);

		check(second.poses[0].hasForearmPose, "held observation still publishes a forearm");
		check(nearlyEqual(second.poses[0].getElbowPositionWorld(dims.forearmLengthMeters),
						  wristB + dirA * dims.forearmLengthMeters, 1e-4f),
			  "held elbow rides the fresh wrist");
		check(nearlyEqual(second.poses[0].shoulderPositionWorld, shoulderA, 1e-6f),
			  "held shoulder stays torso-fixed");
	}

	// (g) Continuity governs the root once there is a previous estimate, so a
	// noisy shoulder cannot teleport the elbow on a single frame
	{
		TestRig rig;
		const glm::vec3 wristWorld(0.f, 0.f, 1.00f);
		const glm::vec3 elbowTrue=
			wristWorld + glm::normalize(glm::vec3(0.35f, 0.15f, -0.9f)) * dims.forearmLengthMeters;
		rig.setLandmark(ePoseLandmark::LEFT_ELBOW, elbowTrue);
		const glm::vec3 shoulderTrue=
			elbowTrue + glm::normalize(glm::vec3(0.2f, -0.9f, 0.1f)) * dims.upperArmLengthMeters;
		rig.setLandmark(ePoseLandmark::LEFT_SHOULDER, shoulderTrue);
		rig.setLandmark(ePoseLandmark::RIGHT_SHOULDER,
						shoulderTrue - glm::vec3(dims.shoulderWidthMeters, 0.f, 0.f));

		BodyPoseSolver solver;
		TrackingFrameResult first;
		first.timestampMs= 1000.0;
		setPoseWithWrist(first.poses[0], 0, wristWorld, 0.8f);
		solver.solve(rig.candidates, dims, first);
		const glm::vec3 elbowA= first.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);

		// A new model frame whose shoulders jumped somewhere implausible
		rig.body().modelFrameIndex= 1;
		rig.setShoulders(dims.shoulderWidthMeters, 2.5f);
		TrackingFrameResult second;
		second.timestampMs= 1100.0;
		setPoseWithWrist(second.poses[0], 0, wristWorld, 0.8f);
		solver.solve(rig.candidates, dims, second);
		const glm::vec3 elbowB= second.poses[0].getElbowPositionWorld(dims.forearmLengthMeters);

		check(nearlyEqual(elbowB, elbowA, 0.05f), "one bad shoulder frame does not flip the elbow");
	}

	// (h) IMU precedence: a pre-filled forearm is left untouched
	{
		TestRig rig;
		TrackingFrameResult fused;
		fused.timestampMs= 1000.0;
		const glm::vec3 wristWorld(0.10f, 0.05f, 1.00f);
		setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
		rig.setLandmark(ePoseLandmark::LEFT_ELBOW,
						wristWorld + glm::vec3(0.f, -dims.forearmLengthMeters, 0.f));

		const glm::quat imuForearm= glm::normalize(glm::quat(0.8f, 0.1f, 0.5f, 0.2f));
		fused.poses[0].hasForearmPose= true;
		fused.poses[0].forearmOrientationWorld= imuForearm;
		fused.poses[0].forearmConfidence= 0.77f;

		BodyPoseSolver solver;
		solver.solve(rig.candidates, dims, fused);

		check(fused.poses[0].forearmOrientationWorld == imuForearm, "IMU forearm orientation untouched");
		check(fused.poses[0].forearmConfidence == 0.77f, "IMU forearm confidence untouched");
	}

	// (i) Head from the two ear rays plus the known head width, with an
	// orthonormal frame built from deliberately non-orthogonal inputs
	{
		TestRig rig;
		TrackingFrameResult fused;
		fused.timestampMs= 1000.0;
		glm::vec3 leftEar, rightEar;
		placeSymmetricPair(dims.headWidthMeters, 1.20f, 0.1f, leftEar, rightEar);
		const glm::vec3 earMid= 0.5f * (leftEar + rightEar);
		// Nose forward of the ear axis AND skewed along it, at the modelled
		// distance so the ray-sphere solve recovers it exactly
		const glm::vec3 nose=
			earMid + glm::normalize(glm::vec3(0.02f, 0.01f, -0.10f)) * dims.noseForwardMeters;
		rig.setLandmark(ePoseLandmark::LEFT_EAR, leftEar);
		rig.setLandmark(ePoseLandmark::RIGHT_EAR, rightEar);
		rig.setLandmark(ePoseLandmark::NOSE, nose);

		BodyPoseSolver solver;
		solver.solve(rig.candidates, dims, fused);

		check(fused.head.valid, "head solved");
		check(nearlyEqual(fused.head.positionWorld, earMid, 1e-3f), "head at the ear midpoint");

		const glm::mat3 frame= glm::mat3_cast(fused.head.orientationWorld);
		const bool bOrthonormal=
			fabsf(glm::dot(frame[0], frame[1])) < 1e-5f && fabsf(glm::dot(frame[0], frame[2])) < 1e-5f &&
			fabsf(glm::dot(frame[1], frame[2])) < 1e-5f && fabsf(glm::length(frame[0]) - 1.f) < 1e-5f &&
			fabsf(glm::length(frame[1]) - 1.f) < 1e-5f && fabsf(glm::length(frame[2]) - 1.f) < 1e-5f;
		check(bOrthonormal, "head frame orthonormal");
		// FORWARD is the axis that survives orthonormalization, exactly; the
		// ear axis gives up its forward component instead. The other way round
		// deletes yaw, which lives entirely in the nose's skew along the ears.
		check(glm::dot(frame[0], glm::normalize(nose - earMid)) > 0.9999f, "head +X exactly toward the nose");
		check(glm::dot(frame[1], glm::normalize(leftEar - rightEar)) > 0.9f, "head +Y near the ear axis");
	}

	// (i2) A yawed head must report its yaw. The ear axis alone cannot carry
	// it - both ears are placed at one range, so that axis is always square to
	// the view - which is why forward has to be the axis the frame is built
	// from. Deriving forward from the ears instead read 10 degrees of yaw
	// ANTI-correlated with the truth over recording 2026-08-14_19-53-18, while
	// 48 degrees were being performed.
	{
		const glm::vec3 up(0.f, -1.f, 0.f); // camera +Y is down, so up is -Y
		const glm::vec3 headCenter(0.f, 0.f, 1.10f);
		const glm::vec3 zeroYawForward(0.f, 0.f, -1.f); // facing the camera

		auto solveYaw= [&](float trueYawRadians) {
			const glm::quat rotation= glm::angleAxis(trueYawRadians, up);
			const glm::vec3 forward= rotation * zeroYawForward;
			const glm::vec3 left= glm::cross(up, forward);

			TestRig rig;
			TrackingFrameResult fused;
			fused.timestampMs= 1000.0;
			rig.setLandmark(ePoseLandmark::LEFT_EAR, headCenter + left * (dims.headWidthMeters * 0.5f));
			rig.setLandmark(ePoseLandmark::RIGHT_EAR, headCenter - left * (dims.headWidthMeters * 0.5f));
			rig.setLandmark(ePoseLandmark::NOSE, headCenter + forward * dims.noseForwardMeters);

			BodyPoseSolver solver;
			solver.solve(rig.candidates, dims, fused);
			if (!fused.head.valid)
				return 0.f;

			const glm::vec3 recovered= glm::mat3_cast(fused.head.orientationWorld)[0];
			return atan2f(glm::dot(glm::cross(zeroYawForward, recovered), up),
						  glm::dot(zeroYawForward, recovered));
		};

		const float turnedLeft= glm::degrees(solveYaw(glm::radians(25.f)));
		const float turnedRight= glm::degrees(solveYaw(glm::radians(-25.f)));
		MIKAN_LOG_INFO("test-bodypose")
			<< "  yaw recovery: +25 deg reads " << turnedLeft << ", -25 deg reads " << turnedRight;
		check(fabsf(turnedLeft - 25.f) < 6.f, "a head turned one way reports that yaw");
		check(fabsf(turnedRight + 25.f) < 6.f, "a head turned the other way reports that yaw");
	}

	// (i3) An implausible range is a collapsed detection, not a distant head
	{
		TestRig rig;
		TrackingFrameResult fused;
		fused.timestampMs= 1000.0;
		glm::vec3 leftEar, rightEar;
		placeSymmetricPair(dims.headWidthMeters, 3.00f, 0.f, leftEar, rightEar);
		const glm::vec3 earMid= 0.5f * (leftEar + rightEar);
		rig.setLandmark(ePoseLandmark::LEFT_EAR, leftEar);
		rig.setLandmark(ePoseLandmark::RIGHT_EAR, rightEar);
		rig.setLandmark(ePoseLandmark::NOSE, earMid + glm::vec3(0.f, 0.f, -dims.noseForwardMeters));

		BodyPoseSolver solver;
		solver.solve(rig.candidates, dims, fused);
		check(!fused.head.valid, "a head beyond the plausible range is withheld");
	}

	// (j) Gates: low visibility withholds each output
	{
		TestRig rig;
		TrackingFrameResult fused;
		fused.timestampMs= 1000.0;
		const glm::vec3 wristWorld(0.10f, 0.05f, 1.00f);
		setPoseWithWrist(fused.poses[0], 0, wristWorld, 0.8f);
		rig.setLandmark(ePoseLandmark::LEFT_ELBOW,
						wristWorld + glm::vec3(0.f, -dims.forearmLengthMeters, 0.f));
		rig.setShoulders(dims.shoulderWidthMeters, 1.10f);
		rig.body().visibility[leftElbow]= 0.2f;
		rig.body().visibility[(int)ePoseLandmark::LEFT_EAR]= 0.2f;

		BodyPoseSolver solver;
		solver.solve(rig.candidates, dims, fused);
		check(!fused.poses[0].hasForearmPose, "low elbow visibility withholds the forearm");
		check(!fused.head.valid, "low ear visibility withholds the head");
		// The shoulders stand on their own, so an elbow gate cannot take them
		check(fused.poses[0].hasShoulder, "shoulders survive an unrelated gate");

		// One shoulder unseen removes the pair that fixes the depth
		TestRig soloRig;
		TrackingFrameResult soloFused;
		soloFused.timestampMs= 1000.0;
		soloRig.setShoulders(dims.shoulderWidthMeters, 1.10f);
		soloRig.body().visibility[(int)ePoseLandmark::RIGHT_SHOULDER]= 0.1f;
		BodyPoseSolver soloSolver;
		soloSolver.solve(soloRig.candidates, dims, soloFused);
		check(!soloFused.poses[0].hasShoulder, "a single visible shoulder fixes no depth");
	}

	// The provided mask has to survive a recording round trip, and it holds
	// 33 slots - one more than a 32-bit field can address. Untested until
	// now, which is how a shift-by-33 sat in the legacy read path.
	{
		BodyPoseObservation body;
		body.valid= true;
		body.modelFrameIndex= 7;
		body.confidence= 0.8f;
		for (int landmark= 0; landmark < POSE_LANDMARK_COUNT; ++landmark)
		{
			body.imagePoints[landmark]= glm::vec3((float)landmark, (float)(landmark * 2), 0.f);
			body.visibility[landmark]= 0.5f;
		}
		// Every slot, including the last one
		body.providedMask= (1ull << POSE_LANDMARK_COUNT) - 1ull;
		check(body.isProvided(POSE_LANDMARK_COUNT - 1), "the last slot is addressable");

		BodyPoseObservation restored;
		TrackingJson::bodyPoseFromJson(TrackingJson::bodyPoseToJson(body), restored);
		check(restored.providedMask == body.providedMask, "the full mask survives the round trip");

		// Recordings predating the field must read as all-provided, not as
		// the single slot a truncated shift would leave
		nlohmann::json legacy= TrackingJson::bodyPoseToJson(body);
		legacy.erase("providedMask");
		BodyPoseObservation legacyBody;
		TrackingJson::bodyPoseFromJson(legacy, legacyBody);
		int legacyProvided= 0;
		for (int landmark= 0; landmark < POSE_LANDMARK_COUNT; ++landmark)
			legacyProvided+= legacyBody.isProvided(landmark) ? 1 : 0;
		// The value too, so a serialization path that narrowed the field
		// would be caught even though every slot still read as provided
		check(legacyProvided == POSE_LANDMARK_COUNT && legacyBody.providedMask == body.providedMask,
			  "a mask-less recording reads as all 33 provided");
	}

	// The whole-body blocks: a 133-point model result lands each face point
	// and each hand's points in the block under the model's own index, the
	// left hand under side 0, and the blocks survive a recording round trip.
	{
		RtmPoseResult model;
		model.valid= true;
		model.keypointCount= WHOLEBODY_KEYPOINT_COUNT;
		model.hasDepth= true;
		for (int keypoint= 0; keypoint < WHOLEBODY_KEYPOINT_COUNT; ++keypoint)
		{
			model.points[keypoint]= glm::vec3((float)keypoint, (float)(keypoint * 2), (float)keypoint * 0.01f);
			model.scores[keypoint]= 0.25f + 0.005f * (float)keypoint;
		}
		// A SimCC peak above one is clamped as the slots' visibility is
		model.scores[WHOLEBODY_FACE_START]= 1.5f;

		BodyPoseObservation body;
		body.valid= true;
		BodyPoseTracker::fillObservation(model, body);

		const WholeBodyExtras& extras= body.wholeBody;
		bool bFace= extras.present && extras.faceScores[0] == 1.f;
		for (int index= 0; index < WHOLEBODY_FACE_LANDMARK_COUNT; ++index)
			bFace= bFace && extras.face[index] == model.points[WHOLEBODY_FACE_START + index];
		check(bFace, "the face block carries the 68 face points in the model's order");

		bool bHands= true;
		for (int index= 0; index < WHOLEBODY_HAND_LANDMARK_COUNT; ++index)
		{
			bHands= bHands && extras.hands[0][index] == model.points[WHOLEBODY_LEFT_HAND_START + index] &&
				extras.hands[1][index] == model.points[WHOLEBODY_RIGHT_HAND_START + index] &&
				extras.handScores[1][index] == model.scores[WHOLEBODY_RIGHT_HAND_START + index];
		}
		check(bHands, "side 0 is the model's left hand and side 1 its right");
		check(extras.face[WHOLEBODY_FACE_MOUTH_LEFT] == body.imagePoints[9] &&
				  extras.hands[0][WHOLEBODY_HAND_INDEX_MCP] == body.imagePoints[19],
			  "a point with a slot reads the same in the slot and the block");

		BodyPoseObservation restored;
		TrackingJson::bodyPoseFromJson(TrackingJson::bodyPoseToJson(body), restored);
		check(restored.wholeBody.present && restored.wholeBody.face == extras.face &&
				  restored.wholeBody.faceScores == extras.faceScores && restored.wholeBody.hands == extras.hands &&
				  restored.wholeBody.handScores == extras.handScores,
			  "the whole-body blocks survive the round trip");

		// A recording predating the blocks, and the planar backend's
		nlohmann::json legacy= TrackingJson::bodyPoseToJson(body);
		legacy.erase("wholeBody");
		BodyPoseObservation legacyBody;
		TrackingJson::bodyPoseFromJson(legacy, legacyBody);
		check(legacyBody.valid && !legacyBody.wholeBody.present, "an observation without the key has no blocks");

		RtmPoseResult planar= model;
		planar.keypointCount= COCO_KEYPOINT_COUNT;
		BodyPoseObservation planarBody;
		planarBody.valid= true;
		BodyPoseTracker::fillObservation(planar, planarBody);
		check(!planarBody.wholeBody.present && !TrackingJson::bodyPoseToJson(planarBody).contains("wholeBody"),
			  "the planar backend writes no blocks");
	}

	// The face shape ratios: a synthetic iBUG face reads the same at twice
	// the size, shifted and rolled, and each shape moves with its feature
	// alone.
	{
		// Image coordinates, y down, the person's left at larger x
		auto makeFace= [](float eyeGap, float lipGap, float browLift) {
			WholeBodyExtras extras;
			extras.present= true;
			extras.faceScores.fill(0.9f);
			auto set= [&](int index, float x, float y) { extras.face[index]= glm::vec3(x, y, 0.f); };
			// Right eye 36..41 and left eye 42..47, each 20 wide
			set(36, -40.f, 0.f);
			set(37, -33.f, -eyeGap * 0.5f);
			set(38, -27.f, -eyeGap * 0.5f);
			set(39, -20.f, 0.f);
			set(40, -27.f, eyeGap * 0.5f);
			set(41, -33.f, eyeGap * 0.5f);
			set(42, 20.f, 0.f);
			set(43, 27.f, -eyeGap * 0.5f);
			set(44, 33.f, -eyeGap * 0.5f);
			set(45, 40.f, 0.f);
			set(46, 33.f, eyeGap * 0.5f);
			set(47, 27.f, eyeGap * 0.5f);
			// Brows 17..21 right and 22..26 left
			for (int index= 0; index < 5; ++index)
			{
				set(17 + index, -45.f + 6.f * (float)index, -12.f - browLift);
				set(22 + index, 21.f + 6.f * (float)index, -12.f - browLift);
			}
			// Mouth corners, the outer lip's middle and the inner lip's gap
			set(48, -18.f, 50.f);
			set(54, 18.f, 50.f);
			set(51, 0.f, 45.f);
			set(57, 0.f, 55.f);
			set(62, 0.f, 50.f - lipGap * 0.5f);
			set(66, 0.f, 50.f + lipGap * 0.5f);
			return extras;
		};
		auto transformed= [](WholeBodyExtras extras, float scale, float rollRadians, const glm::vec2& shift) {
			const float c= std::cos(rollRadians);
			const float s= std::sin(rollRadians);
			for (glm::vec3& point : extras.face)
				point= glm::vec3(scale * (c * point.x - s * point.y) + shift.x,
								 scale * (s * point.x + c * point.y) + shift.y, 0.f);
			return extras;
		};
		auto near= [](float a, float b) { return std::fabs(a - b) < 1e-4f; };

		const WholeBodyExtras base= makeFace(6.f, 4.f, 0.f);
		const WholeBodyFaceRatios ratios= computeWholeBodyFaceRatios(base);
		const WholeBodyFaceRatios moved=
			computeWholeBodyFaceRatios(transformed(base, 2.f, 0.4f, glm::vec2(300.f, 120.f)));
		check(ratios.valid && near(ratios.faceWidthPx, 80.f) && near(moved.faceWidthPx, 160.f) &&
				  near(ratios.minScore, 0.9f),
			  "the face width is the outer eye corner span");
		check(near(ratios.eyeOpenness[0], moved.eyeOpenness[0]) && near(ratios.eyeOpenness[1], moved.eyeOpenness[1]) &&
				  near(ratios.mouthOpen, moved.mouthOpen) && near(ratios.mouthWidth, moved.mouthWidth) &&
				  near(ratios.mouthCornerLift[0], moved.mouthCornerLift[0]) &&
				  near(ratios.browHeight[1], moved.browHeight[1]) &&
				  near(ratios.browInnerHeight, moved.browInnerHeight),
			  "the ratios read the same at twice the size, rolled and shifted");
		check(near(ratios.eyeOpenness[0], 6.f / 20.f) && near(ratios.mouthOpen, 4.f / 80.f) &&
				  near(ratios.mouthWidth, 36.f / 80.f) && near(ratios.browHeight[0], 12.f / 80.f),
			  "each ratio is its distance over its span");

		const WholeBodyFaceRatios closed= computeWholeBodyFaceRatios(makeFace(1.f, 4.f, 0.f));
		const WholeBodyFaceRatios open= computeWholeBodyFaceRatios(makeFace(6.f, 12.f, 0.f));
		const WholeBodyFaceRatios raised= computeWholeBodyFaceRatios(makeFace(6.f, 4.f, 5.f));
		check(closed.eyeOpenness[0] < 0.25f * ratios.eyeOpenness[0] && near(closed.mouthOpen, ratios.mouthOpen),
			  "a closing eye lowers the openness and nothing else");
		check(open.mouthOpen > 2.5f * ratios.mouthOpen && near(open.eyeOpenness[1], ratios.eyeOpenness[1]),
			  "an opening mouth raises the mouth ratio alone");
		check(raised.browHeight[0] > ratios.browHeight[0] && raised.browInnerHeight > ratios.browInnerHeight &&
				  near(raised.eyeOpenness[0], ratios.eyeOpenness[0]),
			  "raised brows raise the brow heights alone");

		// One eye alone moves its own side: side 0 is the person's left, the
		// iBUG points 42 to 47
		WholeBodyExtras wink= base;
		for (int index : {43, 44, 46, 47})
			wink.face[index].y= 0.f;
		const WholeBodyFaceRatios winked= computeWholeBodyFaceRatios(wink);
		check(winked.eyeOpenness[0] < 0.01f && near(winked.eyeOpenness[1], ratios.eyeOpenness[1]),
			  "side 0 is the person's left eye");
		check(!computeWholeBodyFaceRatios(WholeBodyExtras()).valid, "no block, no ratios");
	}

	if (failures == 0)
		MIKAN_LOG_INFO("test-bodypose") << "All body-pose solver tests passed";
	return failures == 0 ? 0 : 1;
}

MIKAN_REGISTER_TEST("--test-bodypose", "Body-pose solver: rays + known lengths, root choice, hold, gates",
					eTestCategory::SelfTest, runBodyPoseTest);
