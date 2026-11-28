/**
AsterTrack Optical Tracking System
Copyright (C) 2026 Seneral <seneral@seneral.dev> and contributors

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, specifically version 3.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program. If not, see <https://www.gnu.org/licenses/>.
*/

#include "pipeline.hpp"

#include "util/log.hpp"

#include "util/eigenalg.hpp"

#include "point/sequences2D.hpp"
#include "point/sequence_data.inl"
#include "calib/obs_data.inl"
#include "calib/camera_system.inl"

/**
 * Main processing pipeline for tracking and calibration
 * Currently split in explicit phases, might be organically merged in the future
 */

void InitPipelineStreaming(PipelineState &pipeline)
{ // Called when starting streaming after ResetPipelineData
	std::unique_lock processing_lock(pipeline.processingMutex);

	// Init realtime subsystems
	InitTrackingPipeline(pipeline);
}

void ResetPipelineStreaming(PipelineState &pipeline)
{ // Called when stopping streaming
	std::unique_lock processing_lock(pipeline.processingMutex);

	// Reset realtime subsystems
	ResetTrackingPipeline(pipeline);
}

static void DeletePipelineData(PipelineState &pipeline)
{
	// TODO: Rework when pipeline data is reset to not accidentally loose data
	// Currently, we resets recorded frames, target calibration, samples, etc., basically everything
	// Preferrably those were managed separately, so they can be cleaned up, but independant of whether the cameras are on or not
	// So e.g. target calibration is cleaned up after use by explicit action of user to close it
	// Continuous calibration automatically keeps only X samples
	// Recorded sections are kept until user deletes it
	// frameRecords can be configured to automatically keep only X minutes except if data is still used for any of the above
	// And internal frame indexing (frameNum) needs a rework anyway, so better to keep it running between streaming start/stops

	// Delete data
	pipeline.imuCalib.trackerInertialCalibs.contextualLock()->clear();
	pipeline.seqDatabase.contextualLock()->clear();
	*pipeline.obsDatabase.contextualLock() = {};
	pipeline.record.frames.cull_clear(); // Non-blocking, might need another delete_culled later
	pipeline.record.frames.delete_culled(); // If views into frameRecords still exist, this won't delete those blocks
	pipeline.frameNum = -1;
	for (auto &imu : pipeline.record.imus)
	{
		imu->samplesRaw.cull_clear();
		imu->samplesFused.cull_clear();
	}
	for (auto &imu : pipeline.record.imus)
	{
		imu->samplesRaw.delete_culled();
		imu->samplesFused.delete_culled();
	}
	// Delete simulated data if any
	pipeline.simulated.frames.cull_clear(); // Non-blocking, might need another delete_culled later
	pipeline.simulated.frames.delete_culled(); // If views into frameRecords still exist, this won't delete those blocks
	pipeline.simulated.imus.clear();
	pipeline.curSimulated = nullptr;
	pipeline.simulation.contextualLock()->resetState();
	pipeline.simPointIDMap.clear();
}

static void DeletePipelineSetup(PipelineState &pipeline)
{
	pipeline.cameras.contextualLock()->clear();
	pipeline.record.imus.clear();
}

void ResetPipelineState(PipelineState &pipeline)
{ // Called when leaving mode
	std::unique_lock processing_lock(pipeline.processingMutex);

	// Reset all subsystems
	ResetTrackingPipeline(pipeline);
	ResetTargetCalibration(pipeline);
	ResetPointCalibration(pipeline);

	// Delete setup and data
	DeletePipelineSetup(pipeline);
	DeletePipelineData(pipeline);
}

void ResetPipelineData(PipelineState &pipeline)
{ // Called when starting streaming
	std::unique_lock processing_lock(pipeline.processingMutex);

	// Reset all subsystems
	ResetTrackingPipeline(pipeline);
	ResetTargetCalibration(pipeline);
	ResetPointCalibration(pipeline);

	// Delete data
	DeletePipelineData(pipeline);
}

/**
 * Handles a new frame and returns it once processed
 */
void ProcessFrame(PipelineState &pipeline, std::shared_ptr<FrameRecord> frame)
{
	// Accumulate cameras to update
	std::vector<CameraPipeline*> cameras;
	cameras.reserve(frame->cameras.size());
	int fullCameraCount = 0;
	bool fullyCalibrated = true;
	{
		auto camera_lock = pipeline.cameras.contextualRLock();

		// Camera may have been added since frame was received, this will only use frame->cameras
		assert(frame->cameras.size() <= camera_lock->size());
		fullCameraCount = camera_lock->size();

		for (int c = 0; c < frame->cameras.size(); c++)
		{
			auto &cam = (*camera_lock)[c];
			if (cam->disabled)
				continue;
			auto &record = frame->cameras[cam->index];
			if (!record.received)
				continue;
			if (cam->calib.invalid())
				fullyCalibrated = false;
			PreprocessCameraData(cam->calib, record, pipeline.params.pre);
			cameras.push_back(cam.get());
		}
	}

	std::unique_lock processing_lock(pipeline.processingMutex);

	if (fullyCalibrated)
	{
		bool targetTracking = pipeline.phase == PHASE_Tracking || pipeline.phase == PHASE_Automatic;
		UpdateTrackingPipeline(pipeline, cameras, frame, targetTracking);
	}

	// TODO: Integrate tracking and calibrations into the same pipeline without phases, just hints
	// Tracking always runs, which is useful for e.g. interactive target calibration in VR
	// Clusters (3D and 2D combined) that can't be identified as a known target after a while would be flagged
	// These can then either automatically or manually be marked for target calibration
	// Point calibration should also be mostly implicit (see below)
	// Sequence2D should then only run when explicitly requested by camera calibration UI or target calibration 

	if (pipeline.recordSequences && (pipeline.phase == PHASE_Calibration_Point || pipeline.phase == PHASE_Calibration_Target))
	{ // Recording sequences is desired by point or target calibration

		auto lock = folly::detail::lock(folly::detail::wlock(pipeline.calibration), folly::detail::wlock(pipeline.seqDatabase));
		std::get<0>(lock)->verifyCameraCount(fullCameraCount); // Keep camera count up-to-date
		std::get<1>(lock)->verifyCameraCount(fullCameraCount); // Keep camera count up-to-date

		auto &params = pipeline.sequenceParams.get(pipeline.phase == PHASE_Calibration_Point? 0 : 1);

		bool update = false;
		for (auto &cam : cameras)
		{
			auto record = frame->cameras[cam->index];
			if (!record.simulation.points2GTMarker.empty())
			{
				assert(record.simulation.points2GTMarker.size() == record.points2D.size());
			}
			bool seqAdded = updateSequenceCaptures(params, *std::get<0>(lock), *std::get<1>(lock), frame->num,
				cam->index, record.points2D, record.rawPoints2D, record.properties,
				record.simulation.points2GTMarker);
			update = update || seqAdded;
		}

		static int periodicCheck = 0;
		periodicCheck = (periodicCheck+1)%1000;
		checkSequenceHealth(params, *std::get<0>(lock), *std::get<1>(lock), frame->num, update || (periodicCheck == 0));
	}

	// Handles initial point calibration via explicit instructions by UI to calibrate cameras from sequence2D data
	// Handles continuous calibration in the background or via explicit instruction by UI to optimise camera calibration using tracking database
	UpdatePointCalibration(pipeline, cameras, frame);

	// Handles initial target calibration via explicit instructions by UI to calibrate new targets from sequence2D data
	// Handles continuous calibration in the background or via explicit instruction by UI to optimise target calibrations using tracking database
	UpdateTargetCalibration(pipeline, cameras, frame->num);

	frame->finishedProcessing = true;
	pipeline.frameNum = frame->num;
}

void PreprocessCameraData(const CameraCalib &calib, CameraFrameRecord &record, const PreprocessingParameters &params)
{
	record.points2D.clear();
	record.points2D.reserve(record.rawPoints2D.size());
	if (calib.lensValid())
	{ // Undistort points based on calibration
		for (int p = 0; p < record.rawPoints2D.size(); p++)
			record.points2D.push_back(undistortPoint(calib, record.rawPoints2D[p]));
	}
	else
	{ // Initialise with raw points if starting with no calibration
		record.points2D.insert(record.points2D.begin(), record.rawPoints2D.begin(), record.rawPoints2D.end());
	}
	for (auto &properties : record.properties)
	{ // Evaluate reliability of blobs based on metrics
		evaluateBlobProperties(properties, params);
	}
}

/**
 * Updates status of e.g. calibration background tasks in the absence of new frames
 */
void UpdatePipelineStatus(PipelineState &pipeline)
{
	std::unique_lock processing_lock(pipeline.processingMutex);

	UpdatePointCalibrationStatus(pipeline);
	UpdateTargetCalibrationStatus(pipeline);
}

/* For simulation/replay to jump to a specific frame - caller has to make sure no more queued frames will be processed */
void AdoptFrameRecordState(PipelineState &pipeline, const FrameRecord &frameRecord)
{
	std::unique_lock processing_lock(pipeline.processingMutex);

	{
		auto framesRecord = pipeline.record.frames.getView();
		// Initialise the given frame in case it hasn't been replayed yet
		if (framesRecord.size() <= frameRecord.num || !framesRecord[frameRecord.num] || framesRecord[frameRecord.num].get() != &frameRecord)
			pipeline.record.frames.insert(frameRecord.num, std::make_shared<FrameRecord>(frameRecord));
		// Reset processing state of any later frame
		for (int f = frameRecord.num; f < framesRecord.endIndex(); f++)
			if (framesRecord[f]) framesRecord[f]->finishedProcessing = false;
	}
	pipeline.frameNum = frameRecord.num; // Next frame will be processed

	// Point and Target calibration pipeline can just stay as is, as long as frame records stays
	// We will be overwriting frame records, so technically leaving them as-is is not thread-safe

	// Forcefully move all trackers to dormant state (no matter whether it has inertial unit or not)
	std::move(pipeline.tracking.trackedTargets.begin(), pipeline.tracking.trackedTargets.end(), std::front_inserter(pipeline.tracking.dormantTargets));
	pipeline.tracking.trackedTargets.clear();
	for (auto &tracker : pipeline.tracking.inertialMarkers)
	{ // Interrupt as if tracking lost, but also reset IMU due to jump to another frame
		tracker.InterruptTracking();
		resetIMU(tracker.inertial);
	}

	for (auto &virtualTracker : pipeline.tracking.virtualTrackers)
	{ // Manually reset virtual trackers which can not enter dormant state
		virtualTracker.filter = {};
		virtualTracker.obs = {};
		virtualTracker.mistrust = 0;
	}

	// Adopt state for all recorded trackers in that frame to kickstart tracking
	for (auto &trackerRecord : frameRecord.trackers)
	{
		if (!trackerRecord.result.isDetected() && !trackerRecord.result.isTracked()) continue;
		auto dormantIt = std::find_if(pipeline.tracking.dormantTargets.begin(), pipeline.tracking.dormantTargets.end(),
			[&](auto &trk){ return trk.id == trackerRecord.id; });
		if (dormantIt == pipeline.tracking.dormantTargets.end()) continue;
		pipeline.tracking.trackedTargets.emplace_back(std::move(*dormantIt), trackerRecord.pose.observed, frameRecord.time, frameRecord.num, pipeline.params.track);
		pipeline.tracking.dormantTargets.erase(dormantIt);
	}

	// TODO: Adopt tracked markers
	//pipeline.tracking.inertialMarkers
	pipeline.tracking.transientMarkers.clear();
}


/* General functions */

/**
 * Log the parameters and inferred properties of the camera calibrations
 */
void DebugSpecificCameraParameters(const std::vector<CameraCalib> &calibs, const std::vector<CameraMode> &modes)
{
	for (int c = 0; c < calibs.size(); c++)
	{
		const CameraCalib &calib = calibs[c];
		float fovH = (float)getFoVH(calib, modes[c]), fovV = (float)getFoVV(calib, modes[c]), fovD = (float)getFoVD(calib, modes[c]);
		float effH = (float)getEffectiveFoVH(calib, modes[c]), effV = (float)getEffectiveFoVV(calib, modes[c]), effD = (float)getEffectiveFoVD(calib, modes[c]);
		float distH = (effH/fovH - 1) * 100, distV = (effV/fovV - 1) * 100, distD = (effD/fovD - 1) * 100;
		LOGCL("    Cam %d: FoV (H,V,D) (%f, %f, %f); P (%f, %f); D (%f, %f, %f, %f, %f); Distortion (%.2f%%, %.2f%%, %.2f%%); Effective FoV: (%.2f°, %.2f°, %.2f°)\n",
			c, fovH, fovV, fovD,
			calib.principalPoint.x(), calib.principalPoint.y(),
			calib.distortion.k1, calib.distortion.k2, calib.distortion.p1, calib.distortion.p2, calib.distortion.k3,
			distH, distV, distD, effH, effV, effD);
	}
}

/**
 * Log the parameters and inferred properties of the camera calibrations
 */
void DebugCameraParameters(const std::vector<CameraCalib> &calibs)
{
	for (int c = 0; c < calibs.size(); c++)
	{
		const CameraCalib &calib = calibs[c];
		float fovH = (float)getFoVH(calib);
		float effH = (float)getEffectiveFoVH(calib);
		float distH = (effH/fovH - 1) * 100;
		LOGC(LDebug, "    Cam %d: FoV (H) (%f); P (%f, %f); D (%f, %f, %f, %f, %f); Distortion (%.2f%%); Effective FoV: (%.2f°)\n",
			calib.id, fovH,
			calib.principalPoint.x(), calib.principalPoint.y(),
			calib.distortion.k1, calib.distortion.k2, calib.distortion.p1, calib.distortion.p2, calib.distortion.k3,
			distH, effH);
	}
}

/**
 * Update the error maps in pipeline with errors calculated from the given calibs and data
 */
void UpdateErrorMaps(PipelineState &pipeline, const ObsData &data, const std::vector<CameraCalib> &calibs)
{
	auto camera_lock = pipeline.cameras.contextualRLock();
	if (camera_lock->empty()) return; // Camera system changed
	std::vector<CameraErrorMaps*> errorMaps(calibs.size());
	std::vector<SynchronisedS<CameraErrorMaps>::LockedPtr> errorMapLocks;
	std::vector<OptErrorRes> errors(calibs.size());
	for (int c = 0; c < calibs.size(); c++)
	{
		if (calibs[c].index < 0) continue;
		if (calibs[c].index >= camera_lock->size()) return; // Camera system changed
		auto &camera = *camera_lock.asNonConstUnsafe()[calibs[c].index];
		camera.errorVisDirty = false;
		auto err_lock = camera.errorVis.contextualLock();
		if (calibs[c].invalid() || data.points.totalSamples == 0)
		{ // Clear errors
			err_lock->mapSize.setZero();
			err_lock->pointErrors.clear();
			camera.errorVisDirty = true;
			continue;
		}
		err_lock->mapSize = camera.mode.frame/32;
		// Stope pointer to error maps
		errorMaps[c] = &*err_lock;
		// Keep lock alive until error maps are not used anymore
		errorMapLocks.push_back(std::move(err_lock));
	}
	if (data.points.totalSamples == 0)
		return;
	{ // Could keep it locked, no real harm, but this may take a while to compute
		auto scoped_unlock = camera_lock.scopedUnlock();
		updateCameraErrorMaps(data, calibs, errorMaps, errors);
	}
	for (int c = 0; c < calibs.size(); c++)
	{
		if (!errorMaps[c]) continue;
		if (errorMaps[c]->pointErrors.empty())
			errorMaps[c]->mapSize.setZero(); // No data for camera
		auto &camera = *camera_lock.asNonConstUnsafe()[calibs[c].index];
		camera.errorVisDirty = true;
		camera.errorStats = errors[c];
	}
}

void UpdateErrorFromObservations(PipelineState &pipeline, bool errorMaps, bool logging)
{
	if (!pipeline.pointCalib.state) return;

	std::vector<CameraCalib> calibs = pipeline.getCalibs();

	// This discards any existing outliers (if any)
	ObsData data;
	{ // Copy data
		auto obs_lock = pipeline.seqDatabase.contextualRLock();
		addTriangulatableObservations(data.points, obs_lock->markers, 0, obs_lock->lastRecordedFrame);
	}
	*pipeline.obsDatabase.contextualLock() = data;

	if (errorMaps)
	{
		ScopedLogLevel scopedLogLevel(LDebug);
		UpdateErrorMaps(pipeline, data, calibs);
	}

	if (data.points.totalSamples > 0)
	{
		ScopedLogLevel scopedLogLevel(logging? LInfo : LDebug);
		pipeline.pointCalib.state->errors = updateReprojectionErrors(data, calibs);
	}
	else
		pipeline.pointCalib.state->errors = {};
}

static void CalculateFMStats(FundamentalMatrix &FM, const ObsData &data, const CameraCalib &calibA, const CameraCalib &calibB)
{
	for (auto &point : data.points.points)
	{
		uint8_t found = 0;
		Eigen::Vector2f ptA, ptB;
		for (auto &sample : point.samples)
		{
			if (sample.camera == calibA.index)
				ptA = sample.point;
			else if (sample.camera == calibB.index)
				ptB = sample.point;
			else continue;
			found++;
		}
		if (found < 2) continue;
		float error = ptB.homogeneous().transpose() * FM.matrix * ptA.homogeneous();
		FM.stats.update(std::abs(error));
	}
	// TODO: Expand this to target observations?
}

static void CalculateFMStats(FundamentalMatrix &FM, const SequenceData &sequences, const CameraCalib &calibA, const CameraCalib &calibB)
{
	handleSharedObservations(sequences.markers, 0, sequences.lastRecordedFrame, calibA.index, calibB.index,
		[&FM](int marker, auto itA, auto itB, int frame, int length) {
			for (int i = 0; i < length; ++i, ++itA, ++itB)
			{
				float error = itB->homogeneous().transpose() * FM.matrix * itA->homogeneous();
				FM.stats.update(std::abs(error));
			}
		});
}

template<typename DATA>
static void UpdateCalibrationRelation(CameraSystemCalibration &calibration, const SequenceParameters &params, const DATA &data, const CameraCalib &calibA, const CameraCalib &calibB)
{
	assert(calibA.index >= 0 && calibB.index >= 0);
	assert(calibA.index > calibB.index);

	// Determine fundamental matrix from calibration
	FundamentalMatrix FM = {};
	FM.matrix = calculateFundamentalMatrix<float>(calibA, calibB);
	FM.precalculated = true;
	Eigen::JacobiSVD<Eigen::Matrix3f> svd(FM.matrix);
	if (svd.rank() < 2)
	{ // Not a valid FM
		LOG(LPipeline, LWarn, "Existing camera relation %d-%d is invalid with rank %d < 2! Discarding!", calibA.index, calibB.index, (int)svd.rank());
		return;
	}

	// Calculate full error stats
	// TODO: Respect start (and end?) frame for which calibration is valid
	// E.g. might be triggered after a disruption, at which point prior samples should be ignored
	// For that, add validStart to CameraSystemCalibration and pass to calculation
	CalculateFMStats(FM, data, calibA, calibB);

	// Update trust based on the calculated errors
	updateTrustFromEpipolarStats(params.get(1), FM);

	// Set as precalculated FM
	calibration.relations.setFundamentalMatrix(calibA.index, calibB.index, FM);
}

void UpdateCalibrationRelations(CameraSystemCalibration &calibration, const SequenceParameters &params, const PipelineState::CameraList &cameras, const ObsData &observations)
{
	calibration.verifyCameraCount(cameras.size());
	for (int i = 1; i < cameras.size(); i++)
	{
		if (cameras[i]->calib.invalid())
			continue;
		for (int j = 0; j < i; j++)
		{
			if (cameras[j]->calib.invalid())
				continue;
			UpdateCalibrationRelation(calibration, params, observations, cameras[i]->calib, cameras[j]->calib);
		}
	}
}

void UpdateCalibrationRelations(CameraSystemCalibration &calibration, const SequenceParameters &params, const PipelineState::CameraList &cameras, const SequenceData &sequences)
{
	calibration.verifyCameraCount(cameras.size());
	for (int i = 1; i < cameras.size(); i++)
	{
		if (cameras[i]->calib.invalid())
			continue;
		for (int j = 0; j < i; j++)
		{
			if (cameras[j]->calib.invalid())
				continue;
			UpdateCalibrationRelation(calibration, params, sequences, cameras[i]->calib, cameras[j]->calib);
		}
	}
}

void UpdateCalibrationRelations(CameraSystemCalibration &calibration, const SequenceParameters &params, const PipelineState::CameraList &cameras, const SequenceData &sequences, int camIndex)
{
	if (cameras[camIndex]->calib.invalid())
		return;
	calibration.verifyCameraCount(cameras.size());
	for (int j = 0; j < camIndex; j++)
	{
		if (cameras[j]->calib.invalid())
			continue;
		UpdateCalibrationRelation(calibration, params, sequences, cameras[camIndex]->calib, cameras[j]->calib);
	}
	for (int j = camIndex+1; j < cameras.size(); j++)
	{
		if (cameras[j]->calib.invalid())
			continue;
		UpdateCalibrationRelation(calibration, params, sequences, cameras[j]->calib, cameras[camIndex]->calib);
	}
}

void AssumeCalibrationsValid(CameraSystemCalibration &calibration, const SequenceParameters &params, const PipelineState::CameraList &cameras, OptFrameNum frame)
{
	for (int i = 1; i < cameras.size(); i++)
	{
		if (cameras[i]->calib.invalid())
			continue;
		for (int j = 0; j < i; j++)
		{
			if (cameras[j]->calib.invalid())
				continue;
			auto &FMcand = calibration.relations.getFMEntry(i, j);
			if (FMcand.candidates.empty())
			{
				FMcand.candidates.push_back({});
				FMcand.candidates.front().matrix = calculateFundamentalMatrix<float>(cameras[i]->calib, cameras[j]->calib);
				FMcand.candidates.front().precalculated = true;
			}
			auto &FM = FMcand.getBestCandidate();
			FM.lastTrustUpdate = frame;
			FM.lastCalculation = frame;
			FM.stats.num = 6000;
			FM.stats.avg = 0.01f;
			FM.stats.M2 = 0.02f*0.02f*FM.stats.num;
			updateTrustFromEpipolarStats(params.get(1), FM);
		}
	}
}

/**
 * Determine affine transformation between current calibration and ground truth from simulation setup
 * and apply it to be able to compare to ground truth
 * Returns remaining errors (positional in mm, angular in degrees)
 */
std::pair<CVScalar,CVScalar> AlignWithGT(const PipelineState::CameraList &cameras, std::vector<CameraCalib> &calibs)
{
	// Collect camera positions as corresponding point clouds
	Eigen::Matrix<CVScalar,Eigen::Dynamic,3> trMat(calibs.size(), 3);
	Eigen::Matrix<CVScalar,3,Eigen::Dynamic> mkMat(3, calibs.size());
	for (int c = 0; c < calibs.size(); c++)
	{
		auto &camera = cameras[calibs[c].index];
		trMat.row(c) = camera->simulation.calib.transform.translation();
		mkMat.col(c) = calibs[c].transform.translation();
	}

	// Determine affine transformation between them
	Eigen::Transform<CVScalar,3,Eigen::Affine> transformGT = kabsch<CVScalar,Eigen::Affine>(trMat, mkMat);

	// Apply to calibration
	for (int c = 0; c < calibs.size(); c++)
	{
		calibs[c].transform.linear() = transformGT.rotation() * calibs[c].transform.linear();
		calibs[c].transform.translation() = transformGT * calibs[c].transform.translation();
		calibs[c].UpdateDerived();
	}

	// Calculate errors between corrected calibration and ground truth
	std::pair<CVScalar,CVScalar> camErrors;
	for (int c = 0; c < calibs.size(); c++)
	{	
		auto &camera = cameras[calibs[c].index];
		std::pair<CVScalar,CVScalar> poseError = calculatePoseError(camera->simulation.calib.transform, calibs[c].transform);
		camErrors.first += poseError.first;
		camErrors.second += poseError.second;
	}
	camErrors.first /= calibs.size();
	camErrors.second /= calibs.size();

	return camErrors;
}