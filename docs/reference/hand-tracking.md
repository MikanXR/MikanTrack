# Hand tracking

The hand pipeline end to end: the two ONNX models and their inference wrapper, the per-camera MediaPipe-style tracking graph, the monocular 3D lift, the parametric hand pose model, multi-camera fusion, and the state estimator that produces the streamed pose. See [architecture.md](./architecture.md) for the threads these stages run on, [calibration.md](./calibration.md) for the intrinsics, extrinsics, hand scale, and bone measurements the 3D stages consume, [conventions.md](./conventions.md) for the coordinate frames, [body-pose.md](./body-pose.md) for the separate elbow/shoulder/head stage, [imu.md](./imu.md) for the forearm channel, [wire-protocol.md](./wire-protocol.md) for how the fused pose leaves over OSC, and [debugging.md](./debugging.md) for the diagnostic surfaces. Experiment history behind the design choices lives in [LEARNINGS.md](../../LEARNINGS.md).

---

## Models and inference

`OnnxSession` (`src/Vision/OnnxSession.h`) is the only ONNX Runtime touchpoint. `create(modelPath, preferredEp)` with `"directml"` tries the DirectML execution provider on the highest-performance GPU with the session options DML requires (memory pattern disabled, sequential execution) and falls back to a plain CPU session on any failure. The adapter is chosen by performance preference, not by adapter index, because index 0 on a hybrid-GPU laptop is the integrated GPU. The first session logs the adapter's name as `DirectML adapter: <name>`, and `main.cpp` exports `NvOptimusEnablement` and `AmdPowerXpressRequestHighPerformance` so the OpenGL context lands on the same GPU. All sessions live on the single inference (vision) thread, sharing a process-lifetime `Ort::Env`.

Two helpers matter to callers:

- `findOutputByLastDim` maps detector outputs (score tensor vs box+keypoint regressor) by shape instead of graph order, because the opencv_zoo ONNX conversions do not order outputs consistently across models
- `runOutputs` runs a subset of outputs, and ONNX Runtime prunes the graph to what was asked for, so branches feeding only unrequested outputs never execute

The palm and person detection models do not embed SSD anchors. `src/Vision/SsdAnchors.h` regenerates them by porting MediaPipe's `ssd_anchors_calculator.cc` (fixed-anchor-size variant, so only normalized anchor centers are needed). `makePalmDetectorAnchorConfig` produces the palm table: 192x192 input, strides {8,16,16,16}, 2016 anchors, matching the table hardcoded in `mp_palmdet.py`. `weightedNonMaxSuppression` is MediaPipe-style weighted NMS: overlapping candidates are blended into the highest-scoring one with score-weighted averaging. The zoo demos use hard NMS at the same 0.3 IoU; weighted blending matches upstream MediaPipe and is smoother for single-object-per-region use.

`PalmDetector` (`src/Vision/PalmDetector.h`) ports `mp_palmdet.py`. Contract for `palm_detection.onnx`:

- input `input_1` `[1,192,192,3]` NHWC RGB float, divided by 255, aspect-preserving letterbox with black padding
- output `Identity` `[1,2016,18]` per-anchor regressors: box center/size in 192-px input units plus 7 keypoints
- output `Identity_1` `[1,2016,1]` per-anchor score logits (sigmoid applied)

Defaults are score threshold 0.5 and NMS IoU 0.3 (`m_scoreThreshold`, `m_nmsIouThreshold`). Each `PalmDetection` carries the box, 7 palm keypoints (wrist, four finger MCPs, thumb CMC and MCP), and the MediaPipe ROI rotation derived from wrist to middle-MCP.

`HandLandmarkModel` (`src/Vision/HandLandmarkModel.h`) ports `mp_handpose.py`. Contract for `hand_landmark.onnx`:

- input `input_1` `[1,224,224,3]` NHWC RGB float divided by 255, a rotated palm crop: in a frame rotated by the wrist to middle-MCP angle, the rotated palm keypoint bbox shifted [0,-0.4], enlarged 3x and padded to a square
- output `Identity` `[1,63]` 21 landmarks as (x,y,z), x/y in 224-px crop space, z relative to the wrist
- output `Identity_1` `[1,1]` presence/confidence, already in [0,1]
- output `Identity_2` `[1,1]` handedness, 0=left to 1=right in model terms (the model assumes a mirrored/selfie view)
- output `Identity_3` `[1,63]` model-space "world" landmarks, meters, hand-centered

The crop geometry is `mp_handpose.py`'s, but the image is resampled once. One `warpAffine` maps the square straight out of the source frame, black outside the frame, and no intermediate rotated image is built, so the cost is fixed by the model resolution rather than by the hand's size in the frame. A square larger than 224 px is sampled at twice the model resolution and box filtered down with `INTER_AREA`. Sampling at four times moves the landmarks under 0.1 px at the median, so twice is enough.

`HandLandmarkResult` maps the crop-space landmarks back to full-frame pixels (`imagePoints`) and keeps the metric model landmarks (`modelPoints`). Both models preallocate their input buffers and OpenCV scratch mats, so the steady-state frame path does no heap allocation.

## The per-camera pipeline

`HandTrackingPipeline` (`src/Vision/HandTrackingPipeline.h`) is the MediaPipe tracking graph rebuilt in C++ on the inference thread. It owns two hand slots (`HandSlot`), fills the image-space fields of `TrackingFrameResult`, and leaves camera space, world space, and the parametric pose to the Tracking module.

Detector cadence: the palm detector is the expensive model, so it only runs when a slot is free, and otherwise every `detectorIntervalFrames` (default 30) as a drift guard. With a slot free it runs every `freeSlotDetectorIntervalFrames` (default 1, every frame). The browser tracker sets that to the drift-guard interval, since the whole-body model's hands seed its slots and a detector run on the WASM provider costs about 13 ms. A tracked slot skips detection entirely by synthesizing its next ROI from the previous frame's landmarks (`HandRoi::fromLandmarks`). The crop math uses only the keypoints' bounding geometry plus the wrist to middle-MCP direction, so a landmark-derived ROI behaves identically to a detector-derived one.

Reacquisition: when the active slot count drops, the detector runs with the relaxed cutoff `palmScoreThresholdRelaxed` (default 0.25 instead of `palmScoreThreshold` 0.5) for `relaxedDetectorWindowFrames` (default 90). This trades precision for recall exactly when a known hand vanished, and is safe because the fusion gates downstream (clustering, residual veto, temporal and spatial priors) catch the extra false positives.

Slot lifecycle: a slot's first landmark pass has to reach `handPresenceThreshold`, whether the palm detector or a hint spawned it, or the slot is dropped the same frame and never published. A detection on something in the scene therefore costs one landmark pass, and its drop does not count as a lost hand for the reacquisition window. After that a slot deactivates after `handPresenceLostFrames` consecutive frames below `handPresenceThreshold`. New palm detections that overlap an active slot's hand box above `slotDedupeIouThreshold` are dropped. After a clap or overlap both slots can converge on the same physical hand, blocking the free slot the separated hand needs, so sustained near-identical hand boxes (IoU above `slotDuplicateIouThreshold` for `slotDuplicateKillFrames` frames) kill the lower-presence slot.

Handedness: the model's raw handedness score assumes a selfie view, so `flipHandedness` (default true for an unmirrored webcam feed) converts it into `rightProb`, the flip-adjusted probability of a right hand. A slot's published side label is sticky: it flips only after `handednessSwitchFrames` (default 15) consecutive contradictions. When both slots claim the same side, `preferredSlotOrder` resolves the collision by classifier decisiveness, `|rightProb - 0.5|`, with presence only as the tiebreak. Presence measures tracking quality and says nothing about which hand is which. The key principle downstream: per-camera L/R labels are slot bookkeeping, not evidence. A slot can be displaced to the wrong side by a collision, so fusion's side votes read the flip-adjusted `rightProb`, never the label.

Cross-camera seeding: when another camera's fused hand is missing here, its world pose projects into this camera as a `HandSearchHint` (palm center, direction, palm size in pixels), which seeds a direct landmark-model attempt with no palm detection. Hint-seeded slots are speculative: if the first landmark pass finds no confident hand they drop immediately. `isSeedRedundant` rejects hints landing on an already-tracked hand positionally rather than by label, with boxes inflated because the projected center carries the other camera's depth error. The `HandSeedStats` funnel counts every hint's fate (candidates, projection skips, offered, too small, redundant, no free slot, applied, rejected by model, accepted), because seeding runs upstream of the tracking recording and cannot be replayed offline.

Side correction on the front camera: the front-camera solver takes a hand by its side, so there the label is not left as bookkeeping. `CameraContext::process` runs `applyHandSideCorrection` (`src/Vision/HandSideMatch.h`) on the front camera after the body tracker and before the recording tap and the lift, so the recording and `LandmarkTo3D` both see each hand under the side the whole-body model's hands name for it. `correctHandSides` decides whether the frame's two published hands change places, as a pure function of the frame:

- A hand `matchHandSideByShape` decides goes to its matched side: the nearer whole-body hand by the 0.8 margin and within 0.5 palm lengths, with both whole-body hands scoring.

- A hand whose own label's whole-body hand does not score, and which is within 0.5 palm lengths of the other whole-body hand, goes to that hand's side. This is one hand in view, displaced to the wrong label by a side collision.

- Any other hand keeps its label, so the planar backend, an observation without the blocks and a hand the body model does not see behave as the pipeline published them.

- With two hands, one that is decided takes its side and the other takes the side left over. Two that want the same side are two slots on one hand, or one on it and one on nothing. The one already under that side keeps it while it is within 0.5 palm lengths of that side's whole-body hand, and gives it to a decided other when it is not. Two slots on one hand differ in distance by jitter, so the nearer taking the entry would trade it back and forth.

A hand that changed entries carries `TrackedHand::bSideCorrected`, which rides the recording as the optional `sideCorrected` key and the dump. A hand whose side the whole-body hands name on the frame, moved or not, carries `bSideDecided` (`sideDecided` in the recording and the dump): it is under that side, within 0.5 palm lengths of that side's whole-body hand, and the shape match or the one-hand rule decided it or the other whole-body hand does not score. The lift takes the palmar side of such a hand from its side. The pipeline's slots are not told: a slot's own sticky side stays as it is, and only what is published moves. What the correction answers is the label lagging the classifier: the 15-frame stickiness holds a label for half a second after two slots change hands in a clasp, and a side collision can displace a real hand under the other label. The entry that receives a displaced slot keeps the lift's per-side memory of whatever sat there before, as any change of the slot under a side does.

Body seeding: the front camera has no fused world result to project, so its hints come from its own whole-body observation (body-pose.md). `makeBodyHandHints` (`src/Vision/BodyHandHints.h`) turns each whole-body hand whose wrist and index, middle and pinky knuckles score at least `k_bodyHandHintScoreGate` (0.3), with its palm center inside the frame, into a hint: the palm center, the wrist to middle knuckle direction and length, and the hand's own seven palm keypoints, so the seeded crop is the one `HandRoi::fromLandmarks` gives a tracked slot. `CameraContext::seedBodyHandHints` builds them from the camera's last result, one or more frames old as a cross-camera hint is, under the same three-frame retry throttle. `VisionThread::runCaptureStage` turns it on for the front camera alone, where it replaces the cross-camera path, so the two sources never share a queue. A hand also needs the body model's own confidence in it: its 21 points score 0.5 or more on average, and the body's wrist landmark of that arm is at least 0.5 visible. A hand out of view still passes them: the body model places it at the frame's edge where the arm leaves and scores it just over a half, the hand model turns the seed down, and the same hint comes back every three frames. So `BodySeedBackoff` closes a place the hand model turned a body seed down to further body hints, for 3 frames the first time and twice as long each time the same place is turned down again, up to 60. A place is the turned-down seed's box as `isSeedRedundant` measures it, so a hand that moved is seeded at once. A place not turned down for 60 frames after it reopens is forgotten, and a seed the hand model keeps there reopens it. The first wait is the hints' own cadence, so one refusal of a real hand costs nothing. On a front-camera take with the hands dropped out of view the backoff cuts the seeds from 103 to 34 with the same 9 kept, and on the rig take it changes neither the coverage nor the longest dropout. The funnel counts the hints it holds back as `skippedBackoff`. Without those two gates most seeds were wasted. On two takes no seed from a hand under either bar was kept by the hand model, and a front-camera take that kept 3 of 30 seeds keeps the same 3 of 6 with them.

A body hint takes the same path as a cross-camera one (the redundancy test, the speculative first pass) with one addition: with no free slot it may evict. `chooseSlotToEvict` picks a slot whose box touches neither whole-body hand's box, each inflated 1.25 about its center, the lower presence of two. Both hands' boxes protect, scored or not, which errs toward leaving a slot alone, and a slot still waiting on its own first landmark pass is never taken. A cross-camera hint never evicts. The body hints have their own funnel in `HandSeedStats::body` (offered, too small, redundant, no slot to take, applied, evicted, rejected by model, accepted), and the diagnostic dump writes it under `seedStats.body`.

## Monocular 3D lift

`LandmarkTo3D` (`src/Tracking/LandmarkTo3D.h`) lifts one camera's image-space landmarks into camera-space meters. Input pixels are in undistorted image space (the vision thread undistorts before inference), and camera space is the OpenCV convention: +X right, +Y down, +Z forward.

The lift is `cv::solvePnP` against a dynamic per-frame metric object model. Articulation is baked into the object model, so PnP recovers only the global rigid pose. The object model is the user's calibrated skeleton (`setCalibratedSkeleton`, from `HandBoneCalibrator`) posed by the landmark model's angles via forward kinematics when a calibration exists, and otherwise the landmark model's own metric hand rescaled so wrist to middle-MCP matches the hand scale (`m_refLengthMeters`, seeded from the `handScale.refLengthMeters` config value and live-refined by stereo). The distinction matters: the model's proportions are not the user's, and rescaling on one bone leaves an object with too little spread, which PnP can only fit by placing it too close.

The solve is warm-started per side from the previous frame's rvec/tvec with `SOLVEPNP_ITERATIVE`, and cold-started with `SOLVEPNP_SQPNP`. ITERATIVE's cold-start DLT is ill-conditioned on near-planar point sets, and a flat hand posed by FK is exactly that, collapsing to near-zero or negative depth repeatedly until the hand curls. SQPnP has no planar degeneracy. A rare solve failure just skips camera space for the frame, and fusion's staleness window absorbs the gap.

The solved camera-space points are then multiplied by that camera's per-side `liftDepthScale` (`cameras[i].liftDepthScale` in the config, `setDepthScale`, 1 by default), a similarity about the optical center that moves the hand along its rays and leaves the reprojection untouched. The landmark model's depth from one viewpoint carries a bias that depends on the view and the hand, measured 4 to 8 percent deep on a left hand from a front camera and 2 percent either way on the right, and the scale lands the lift on a depth measured another way (stereo offline, the desk plane in the single-camera wizard). In a multi-camera rig the lift only seeds fusion, so the scale matters there only through the single-view depth anchor below.

`LandmarkTo3D` also fills the parametric `HandPose` (palm transform, finger angles, skeleton) and its `fkReprojectionPx` validation metric, the mean pixel error between the 2D landmarks and the FK hand rebuilt from the extracted pose.

## The hand pose model

`HandPoseModel` (`src/Tracking/HandPoseModel.h`) is a pure math namespace over any 21-landmark set in a right-handed metric space. It defines the parametric representation everything downstream fuses and streams:

- `computePalmFrame`: palm center origin, +X toward the fingers, +Z out of the palmar surface, +Y completing right-handed (Ultraleap-compatible)
- `computeFingerAngles`: per finger a `FingerAngles` of [`lateral`, `proximal`, `intermediate`, `distal`], all zero in the rest pose, with the two distal bends measured relative to their parent bone
- `computeMetacarpalFingerAngles`: the same angles against each finger's own metacarpal as the zero instead of the skeleton's neutral directions, so a relaxed open hand reads zero with no capture: the front-camera retarget's convention (avatar.md), never the wire's
- `computeSkeleton`: `HandSkeleton`, finger base positions in the palm frame plus phalanx lengths and the flat-hand neutral directions
- `buildFingerJoints`: forward kinematics that exactly inverts `computeFingerAngles` given the same skeleton

The thumb rests pronated relative to the fingers, so its flexion hinge is the finger-style hinge rotated about the thumb bone by `kThumbPronationRad` (1.2 rad), applied identically in extraction and FK so the 4-angle schema round-trips.

The palmar sign (which side of the palm plane is the palm) is the fragile bit. `PalmarSideMemory` carries the previous answer forward, one instance per tracked hand per space, reset on reacquisition. Evidence is scored from finger curl plus a thumb-plane term (the thumb metacarpal sits palmar of the wrist-index-pinky plane). Curl evidence may only contradict the memory above the decisive threshold `kCurlOverride` (1.0), because near-flat hands genuinely hyperextend 10 to 20 degrees and the sign of a small curl sum means nothing. Even decisive contradiction must persist for `kFlipEvidenceCount` (5) distinct observations before the sign flips. The thumb term is weak but flexion-independent, so it seeds a fresh hand when curl is inconclusive rather than overturning one already tracked. Deciding the sign independently every frame is what let a palm frame invert mid-capture; see [LEARNINGS.md](../../LEARNINGS.md) for the measurements. Evidence and memory are for a hand whose side is only the hand model's label. Where the side is known the palmar side is anatomy: with the index knuckle toward the thumb, the cross of wrist-to-index with wrist-to-pinky points out of the back of a left hand and out of a right hand's palm. The lift passes `TrackedHand::bSideDecided` to `computePalmFrame`, which then takes the sign from the side and writes it to the memory. The front camera sets the flag (below), so in front-camera mode a wrong seed or a continuity carried through a mirrored lift no longer turns the palm round.

## Multi-camera fusion

`HandFusion` (`src/Tracking/HandFusion.h`, `src/Tracking/HandFusion.cpp`) fuses every camera's `CameraFrameResult` into one world-space `TrackingFrameResult`. Left/right assignment happens here, not per camera, because a camera that sees only one hand routinely mislabels it.

Clustering: all fresh world-tracked observations are clustered by palm proximity, one cluster per physical hand, by joint per-camera assignment over `pairCost`. The position term is ray-aware (`kRayDepthSlackM`, 0.5 m of slack along the observing camera's view ray), because monocular depth error lies along the ray while lateral accuracy is much better. Vote coherence discounts or bumps the cost, and two decisively opposed votes veto a merge outright unless the points practically coincide.

Side assignment: clusters get sides by minimizing pair cost over `sideAffinity`, which sums three terms per side:

- weighted classifier votes, each observation's `signedVote` built from the flip-adjusted `rightProb` and weighted by presence times decisiveness
- temporal continuity against the last fused palm position per side
- a spatial prior along `k_worldRightAxis`, the constant `(0, -1, 0)`: the printed calibration board fixes the world frame (+X forward, +Z up), so the user's right hand lives toward -Y by construction

An assignment whose winning raw affinity is negative while that side was recently tracked is refused (`assignmentRefused`): the side goes untracked this fuse rather than adopting a wrong cluster by elimination. While only one hand is tracked, `m_lastSoloSide` adds hysteresis so near-tied affinities cannot flip-flop the label.

Triangulation: for a cluster with two or more intrinsics-bearing observations, `triangulateCluster` picks the best camera pair scored per pair, `presence_A * presence_B * sin(parallax)`. Depth error goes as 1/sin(parallax), so two well-scored cameras sitting close together reconstruct worse than a lesser pair with a wide baseline. Per-camera visibility is deliberately excluded from the pair score: a camera seeing the palm edge-on is the one resolving the depth its face-on partner cannot, so multiplying two face-on scores selects for redundant viewpoints. The winning pair two-ray triangulates all 21 landmarks and measures the RMS reprojection residual against both views. A residual above `triangulationMaxResidualPx` (25 px) vetoes the pairing: it means the two observations are two different physical hands, and a veto also skips blending, keeping the best single observation instead of manufacturing a hand between them.

Solo-cluster rescue: mono depth error routinely exceeds the clustering gates (0.28 m measured during a pointing gesture), stranding one camera's observation outside the other's cluster and killing triangulation. `rescueSoloClusters` probes unpaired and below-presence observations from other cameras against a solo cluster, letting the reprojection residual, not the mono positions, decide the pairing.

Stereo hand scale: each camera's estimated palm depth scales linearly with the configured hand scale, but its view-ray direction does not, so `updateStereoScale` two-ray triangulates the palm from a two-camera cluster and derives a correction factor for the configured scale. `VisionThread` folds the sample into a slow EMA (`kScaleEmaAlpha` 0.02) and pushes the corrected length into every camera's `LandmarkTo3D`, unless both hands have calibrated skeletons, which supersede it.

Rest zero: the rest-pose offset (`fusedRestAngles` in `HandFusionConfig`, captured from the user's rest pose) is subtracted once at fusion output, in `applyFusedRestOffset` and the estimator's equivalent, so streamed zero means one thing across the estimator, triangulated, and monocular paths. The state itself stays in raw angles.

## The state estimator

`HandStateEstimator` (`src/Tracking/HandStateEstimator.h`, `.cpp`) produces the output pose whenever at least one camera has intrinsics. The classic per-frame extraction (triangulate, blend, monocular fallback) still runs every fuse: it advances the shared bookkeeping, seeds the estimator on cold start, stands in when a fit is refused, and remains the output when no camera has intrinsics. It replaced post-fusion one-euro smoothing, whose per-frame winner selections (tri vs mono, pair choice, palmar re-decision) were the discrete switches users saw as pops; see [LEARNINGS.md](../../LEARNINGS.md).

The state is 26 DoF per side (`kStateDim`): palm position (3), palm orientation as a MEKF-style error quaternion (3), and 20 raw finger angles. Each fuse predicts (constant position), then fits the state to all fresh cameras' 2D `imagePoints` at once by damped Gauss-Newton over the FK reprojection residual, with a numeric central-difference Jacobian, Huber-weighted pixel residuals (`huberDeltaPx` 10), and a hand-rolled Cholesky over the 26x26 normal equations. Bone lengths hold by construction, since the fit moves palm and angles through FK. MediaPipe's view-dependent monocular articulation (`modelPoints`) is not in the loop at all.

Rows are weighted by sqrt of the observation's measured confidence times an age factor, never by model presence. Presence stays high on a camera whose landmarks are swinging, and weighting by it let a 126 mm-jitter camera drag the fit. Every observation inside `measurementWindowMs` (66 ms) enters every fit, with deliberately no per-camera freshness dedupe: cameras deliver in turn, and fitting only the freshest camera's pixels ping-pongs the state between their systematically disagreeing solutions.

The priors and guards:

- a temporal prior holds the state near its prediction, scaled per second by `palmPosSigmaMPerS`, `palmRotSigmaRadPerS`, and `angleSigmaRadPerS`. It is a soft leash: strong measurements override it freely, so it binds only when the measurement is weak, which is exactly when the classic pipeline pops.

- single-camera fits make the position prior anisotropic via `monoDepthPriorFactor` (0.2): tight along the observing camera's view ray, normal laterally. A mono fit's only depth signal is apparent scale, which carries the per-camera bias stereo exists to remove.

- a side that has never been fitted from two views has no stereo depth for that hold to protect, and a free-angle fit to one camera's landmarks settles at a scale rather than a depth (measured 16 cm deep of the stereo truth from a front camera, where the same camera's PnP lift sat 4 cm deep). Until a second view arrives, the palm's along-ray coordinate is pulled toward that camera's own lift with `monoDepthAnchorSigmaM` (10 mm, `fusion.estimatorMonoDepthAnchorSigmaM` in the config, 0 disables). The anchor goes silent for good once the side has seen stereo, so a mono stretch in a multi-camera rig still holds the stereo depth. This is the single-camera rig's depth path, and `--replay-mono-baseline` is how it is measured.

- one-sided quadratic joint-limit penalties (`jointLimitsEnabled`, `jointLimitSigmaRad`, limits from `angleLimits`) cost nothing inside the anatomical range and absorb single-finger landmark snaps.

- a weak DIP-PIP coupling residual (`couplingSigmaRad`) pulls distal toward 0.67 times intermediate, superseded automatically by a fitted angle prior.

- an optional fitted per-user angle prior (`HandStateEstimatorConfig::AnglePrior`, the `anglePrior` block in the app config, fit offline by `--fit-angle-prior` from recordings) adds a Mahalanobis pull toward the user's own pose distribution, telling a coordinated pose change from a single-DoF landmark snap.

- a dt-scaled innovation gate (`maxStepMetersPerS`, 4 m/s) rejects fitted palm steps implying impossible speed. Those are correspondence errors whose pixels fit fine, and gated steps take the bad-fit hold path, so a genuine relocation still lands via reseed within a few fuses.

- the divergence guard holds then drops: a fit whose confidence-weighted mean pixel residual exceeds `maxResidualPx` (25 px) streams the previous state instead, and only a streak of `maxBadFitStreak` (5) drops the state for a reseed. An instant drop turned every marginal frame into a drop, snap, reseed pop cycle on real recordings.

A side unobserved for `resetGapMs` (264 ms) resets, mirroring fusion's staleness handling. The whole solver is deterministic by construction, with no wall clock, no randomness, and a fixed iteration cap (`maxIterations` 4), so replaying a recording reproduces the live output bit-exactly.

## Confidence

Model confidence outputs answer "is a hand here", never "is this pose good". Presence stays high on an edge-on hand whose depth solve swings by centimeters. Quality is therefore measured, not reported:

- per-observation confidence is presence times a jitter stability factor, where jitter is the EMA of the constant-velocity residual `|p(t) - 2p(t-1) + p(t-2)|` of the palm (zero for smooth motion of any speed, large for frame-to-frame noise) and `stabilityFactor` is a soft inverse-variance weight around `jitterReferenceM`
- reprojection residuals arbitrate geometry: the triangulation veto, the estimator's divergence guard, and the `residualFactor` term in triangulated and estimator confidence all judge how well a pose explains what the cameras actually saw
- fused `HandPose::confidence` is presence times output stability times the residual factor on the estimator and triangulated paths, and the best single view's confidence on the blend path, since a second worse view adds information but cannot make the estimate less trustworthy. The estimator's residual here is `UpdateResult::confidenceResidualPx`: the weighted mean over its views with the worst view left out when three or more entered the fit, since one camera off a fit that two others agree with says that camera is wrong and nothing about the pose. With two views both count. The fit and its divergence guard keep every view (`residualAfterPx`).

`HandPose::confidence` is the number to gate output on. See [debugging.md](./debugging.md) for the diagnostic surfaces (`FusionDiagnostics`, the seed funnel, jitter and residual dumps) and [LEARNINGS.md](../../LEARNINGS.md) for the measurements behind each of these choices.
