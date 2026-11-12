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

// Compile Default even in Release builds
#if !defined(LOG_MAX_LEVEL_DEFAULT) || LOG_MAX_LEVEL_DEFAULT > LDebug
#undef LOG_MAX_LEVEL_DEFAULT
#define LOG_MAX_LEVEL_DEFAULT LDebug
#endif

#include "pipeline.hpp"

#include "target/tracking2D.hpp"
#include "target/detection3D.hpp"
#include "target/detection2D.hpp"

#include "tracking/cluster.hpp"

#include "util/debugging.hpp"
#include "util/log.hpp"
#include "util/eigenutil.hpp"
#include "util/threading.hpp"

#include "dbscan/dbscan.hpp"

#include "ctpl/ctpl.hpp"
extern ctpl::thread_pool threadPool;

#include <numeric>

void ResetTrackingPipeline(PipelineState &pipeline)
{
	pipeline.tracking.asyncDetectionStop.request_stop();
	pipeline.tracking.inertialMarkers.clear();
	pipeline.tracking.transientMarkers.clear();
	pipeline.tracking.trackedTargets.clear();
	pipeline.tracking.dormantTargets.clear();
	pipeline.tracking.virtualTrackers.clear();
	pipeline.tracking.orphanedIMUs.clear();
	pipeline.tracking.ongoingMarkerID = 1;
}

void InitTrackingPipeline(PipelineState &pipeline)
{
	ResetTrackingPipeline(pipeline);
	for (auto &imu : pipeline.record.imus)
		pipeline.tracking.orphanedIMUs.emplace_back(imu, pipeline.params.track);
	// Trackers (both markers and targets) will be added when triggered, and IMUs reassigned
}

// ----------------------------------------------------------------------------
// TrackingRecord
// ----------------------------------------------------------------------------

static TrackerRecord& enterTrackerRecord(std::shared_ptr<FrameRecord> &frame, TrackerRecord &&record)
{
	// Async Detection writes to frame->trackers while UI is reading, meaning it has to be thread-safe (5/5)
	assert(frame->trackers.empty() || frame->trackers.size() < frame->trackers.capacity());
	frame->trackers.push_back(std::move(record));
	return frame->trackers.back();
}

static void recordTrackerInertial(TrackerRecord &record, const TrackerInertial &inertial)
{
	if (inertial)
	{
		if (dtMS(inertial.fusion.lastIntegration, inertial.fusion.time) < 20)
		{
			if (inertial.calibration.phase < IMU_CALIB_DONE)
				record.imuState = TrackerInertialState::IMU_CALIBRATING;
			else
				record.imuState = TrackerInertialState::IMU_TRACKING;
		}
		else
			record.imuState = TrackerInertialState::IMU_LOST;

		record.imuSampleInterval = inertial.fusion.sampleInterval.floating;
		record.imuLastSample = inertial.fusion.lastIntegration;
	}
	else
		record.imuState = TrackerInertialState::NO_IMU;
}

static void recordTargetTracking(TrackerRecord &record, const TrackedTarget &tracker)
{
	record.pose = tracker.obs.pose;
	record.ext = ptr::make_value<TrackerPoseExtended>(tracker.obs.ext);
	if (record.match2D)
	{
		record.error = record.match2D->error; // Keep error even if match2D is garbage-collected eventually
		record.visual = ptr::make_value<TrackerRecordVis>();
		updateVisibleMarkers(record.visual->visibleMarkers, *record.match2D);
	}
	recordTrackerInertial(record, tracker.inertial);
}

static void recordTargetProbe(TrackerRecord &record, ptr::value_ptr<TargetMatch2D> &&match2D)
{
	record.pose.observed.setIdentity();
	record.pose.filtered.setIdentity();
	record.pose.observedCov.setZero();
	record.pose.filteredCov.setZero();
	if (record.result.isState(TrackingResult::PROBED_2D) || record.result.isState(TrackingResult::SEARCHED_2D))
	{
		if (!match2D->pose.matrix().hasNaN())
		{ // At least had a candidate
			record.pose.observed = match2D->pose;
			record.pose.filtered = match2D->pose;
			record.error = match2D->error;
			// Could store match2D but seems overkill
		}
	}
}

/**
 * Consider recording tracked target into database for optimisation
 */
static void recordTrackingTargetData(PipelineState &pipeline, int trackerID, const TargetMatch2D &match2D, const TargetCalibration3D &calib, const std::shared_ptr<FrameRecord> &frame)
{
	// Consider recording target in optimisation database
	auto &params = pipeline.params.cont.targetObs;
	int sampleCount = 0, strongCameras = 0;
	for (auto &camPts : match2D.points2D)
	{
		if (camPts.size() >= params.minCameraSamples)
			sampleCount += camPts.size();
		if (camPts.size() >= params.minStrongCameraSamples)
			strongCameras++;
	}
	if (strongCameras >= params.minStrongCameras && sampleCount >= params.minTotalSamples)
	{
		auto db_lock = pipeline.obsDatabase.contextualLock();
		auto targetIt = std::find_if(db_lock->targets.begin(), db_lock->targets.end(),
			[&](auto &tgt){ return tgt.trackerID == trackerID; });
		if (targetIt == db_lock->targets.end())
		{
			db_lock->targets.emplace_back(trackerID);
			targetIt = std::prev(db_lock->targets.end());
			targetIt->markers.reserve(calib.markers.size());
			for (auto &marker : calib.markers)
			{
				targetIt->markerMap.emplace(-(int)targetIt->markers.size()-2, (int)targetIt->markers.size());
				targetIt->markers.push_back(marker.pos);
			}
		}
		if (!targetIt->frames.empty() && targetIt->frames.back().frame >= frame->num)
			return;
		targetIt->frames.push_back({});
		auto &tgtFrame = targetIt->frames.back();
		tgtFrame.tracked = true;
		tgtFrame.error = match2D.error.mean;
		tgtFrame.pose = match2D.pose;
		tgtFrame.frame = frame->num;
		tgtFrame.samples.reserve(sampleCount);
		for (int c = 0; c < match2D.points2D.size(); c++)
		{
			if (match2D.points2D[c].size() < params.minCameraSamples)
			{ // TODO: Consider adding those where all points were a good, clear match (pass TrackedTarget in here?)
				continue;
			}
			// Easily add all
			for (auto &pt : match2D.points2D[c])
				tgtFrame.samples.emplace_back(-pt.first-2, c, frame->cameras[c].rawPoints2D[pt.second]);
			targetIt->totalSamples += match2D.points2D[c].size();
		}

		/* ScopedLogCategory scopedLogCategory(LOptimisation);
		ScopedLogLevel scopedLogLevel(LInfo);
		LOGCL("Added frame to optimisation database, new error:");
		updateReprojectionErrors(*db_lock, pipeline.getCalibs()); */
	}
}

static std::vector<std::vector<int>> getMarkerMatchesFromTrackers(const std::shared_ptr<FrameRecord> &frame)
{
	std::vector<std::vector<int>> matchedMarkers(frame->cameras.size());
	for (int c = 0; c < frame->cameras.size(); c++)
		matchedMarkers[c].resize(frame->cameras[c].points2D.size(), 0);
	for (auto &tracker : frame->trackers)
	{
		if (!tracker.result.isTracked() || !tracker.match2D) continue;
		for (int c = 0; c < tracker.match2D->points2D.size(); c++)
		{
			for (auto &match : tracker.match2D->points2D[c])
				matchedMarkers[c][match.second]++;
		}
	}
	return matchedMarkers;
}

static void updateTrackerMistrust(const TargetMistrustParameters &params, const std::shared_ptr<FrameRecord> &frame,
	std::vector<std::vector<int>> matchedMarkers,
	const TargetMatch2D &match2D, TrackingResult result, float &mistrust)
{
	if (!result.isTracked())
	{
		if (result.isDetected() || result.isProbe())
			mistrust = 0;
		else // Mistrust from failure to match markers
			mistrust += params.noTrackingAccum;
		return;
	}

	// Mistrust from error above a designated threshold
	if (match2D.error.mean > params.highErrorThreshold)
		mistrust += (match2D.error.mean - params.highErrorThreshold) * params.highErrorFactor;

	// Mistrust from unmatched pairs of projections and observations
	mistrust += std::min(match2D.freeProjections, match2D.freeObservations) * params.unmatchedCertainAccum;

	// Slight mistrust from observed markers not matched in vicinity
	mistrust += match2D.freeObservations * params.unmatchedObservationsAccum;

	// Slight mistrust from projected markers not matched
	mistrust += match2D.freeProjections * params.unmatchedProjectionsAccum;

	if (!matchedMarkers.empty())
	{ // Mistrust from conflicting markers, claimed by two trackers
		for (int c = 0; c < match2D.points2D.size(); c++)
		{
			for (int p = 0; p < match2D.points2D[c].size(); p++)
			{
				int pt = match2D.points2D[c][p].second;
				if (matchedMarkers[c][pt] > 1)
					mistrust += params.conflictedMarkerAccum;
			}
		}
	}

	// Positive Trust from number of markers matched
	mistrust *= pown(params.matchedMarkerFactor, match2D.error.samples);
}

// ----------------------------------------------------------------------------
// Asnychronous and retroactive routines
// ----------------------------------------------------------------------------

static TrackerRecord retroactivelyTrackFrame(PipelineState &pipeline, TrackedTarget &tracker, std::shared_ptr<FrameRecord> &frame, const std::vector<CameraCalib> &calibs)
{
	std::vector<std::vector<Eigen::Vector2f> const *> points2D(calibs.size());
	std::vector<std::vector<BlobProperty> const *> properties(calibs.size());
	for (int c = 0; c < calibs.size(); c++)
	{
		points2D[c] = &frame->cameras[calibs[c].index].points2D;
		properties[c] = &frame->cameras[calibs[c].index].properties;
	}

	TrackerRecord record = {};
	record.id = tracker.id;
	record.match2D = ptr::make_value<TargetMatch2D>();

	if (tracker.inertial)
		integrateIMU(tracker.filter, tracker.inertial, tracker.obs, frame->time, pipeline.params.track);

	TimePoint_t start = sclock::now();
	std::vector<std::vector<int>> conflictedMatches2D; // Unused
	record.result = trackTarget(tracker.filter, tracker.target, tracker.obs, *record.match2D,
		conflictedMatches2D, calibs, points2D, properties, frame->remainingPoints2D,
		frame->time, frame->num, frame->cameras.size(), pipeline.params.track);
	record.procTimeMS = dtMS(start, sclock::now());

	// TODO: Add seeded re-detection for targets with inertial units
	// If not optically tracked, just inertially, do seeded re-detection attempts instead of tracking

	if (tracker.inertial && record.result.isTracked())
		postCorrectIMU(tracker, tracker.filter, tracker.inertial, tracker.obs, frame->time, pipeline.params.track);

	recordTargetTracking(record, tracker);

	// Update mistrust rating of tracker based on matched points
	// Don't care about occupied markers, by design retroactive tracking cannot conflict as it uses only remainingPoints2D
	std::vector<std::vector<int>> occupiedMarkers;
	updateTrackerMistrust(pipeline.params.track.mistrust, frame, occupiedMarkers,
		*record.match2D, record.result, tracker.mistrust);
	// IF tracking was successful, we should also update frame->remainingPoints2D like realtime tracking does, but not critical

	record.result.setFlag(TrackingResult::CATCHING_UP);
	record.mistrust = tracker.mistrust;
	return record;
}

static bool detectTargetAsync(std::stop_token stopToken, PipelineState &pipeline, std::shared_ptr<FrameRecord> &frame,
	std::vector<CameraCalib> &calibs, const std::vector<Cluster2D> &detectionPoints2D,
	bool useProbe, int focus, Eigen::Vector3f pos, int probeCount, DormantTarget &&dormant)
{
	float procTimeMS;
	TimePoint_t start = sclock::now();
	auto match2D = ptr::make_value<TargetMatch2D>();
	{ // Detect in the first frame

		std::vector<std::vector<Eigen::Vector2f> const *> points2D(calibs.size());
		std::vector<std::vector<BlobProperty> const *> properties(calibs.size());
		for (int c = 0; c < calibs.size(); c++)
		{
			points2D[c] = &frame->cameras[calibs[c].index].points2D;
			properties[c] = &frame->cameras[calibs[c].index].properties;
		}

		if (useProbe)
		{ // Probe target against clusters points
			*match2D = probeTarget2D(stopToken, dormant.target.calib, calibs, points2D, properties, detectionPoints2D,
				pos, frame->cameras.size(), probeCount, pipeline.params.detect, pipeline.params.track, dormant.target.data);
		}
		else
		{ // Detect target first in focusCameras 2D points, and then match with others
			*match2D = searchTarget2D(stopToken, dormant.target.calib, calibs, points2D, properties, detectionPoints2D,
				focus, frame->cameras.size(), pipeline.params.detect, pipeline.params.track, dormant.target.data);
		}
		procTimeMS = dtMS(start, sclock::now());
		if (match2D->error.samples < pipeline.params.detect.minObservations.total
			|| match2D->error.mean > (useProbe? pipeline.params.detect.probe.errorMax : pipeline.params.detect.search.errorMax))
		{
			TrackerRecord record{ dormant.id, useProbe? TrackingResult::PROBED_2D : TrackingResult::SEARCHED_2D, procTimeMS };
			recordTargetProbe(record, std::move(match2D));
			enterTrackerRecord(frame, std::move(record));
			return false;
		}

		LOG(LDetection2D, LInfo, useProbe?
			"    Detected target using probe in frame %" PRIu64 " (now %" PRId64 ") with %d 2D points and %fpx mean error in %.1fms!\n" :
			"    Detected target using search in frame %" PRIu64 " (now %" PRId64 ") with %d 2D points and %fpx mean error in %.1fms!\n",
			frame->num, pipeline.frameNum.load(), match2D->error.samples, match2D->error.mean*PixelFactor, procTimeMS);
	}

	TrackedTarget tracker(std::move(dormant), match2D->pose, frame->time, frame->num, pipeline.params.track);
	TrackerRecord record(tracker.id, useProbe? TrackingResult::DETECTED_P2D : TrackingResult::DETECTED_S2D, procTimeMS);
	record.match2D = std::move(match2D);
	recordTargetTracking(record, tracker);
	enterTrackerRecord(frame, std::move(record));

	if (stopToken.stop_requested())
		return false;

	// Then continue on tracking to catch up with the latest realtime frame
	// TODO: Skip some frames to catch up faster, should handle some skips as long as prediction is accurate
	// But may also want intermediate frames tracked for recording purposes, so do those afterwards anyway

	auto trackFrame = [&](std::shared_ptr<FrameRecord> &frameRecord)
	{
		if (calibs.size() != frameRecord->cameras.size())
		{ // Added camera since start of tracking
			calibs = pipeline.getCalibs();
			calibs.resize(frameRecord->cameras.size());
		}
		for (auto &trackRecord : frameRecord->trackers)
		{
			if (trackRecord.id != tracker.id) continue;
			if (!trackRecord.result.isDetected() && !trackRecord.result.isTracked()) continue;
			LOG(LDetection2D, LDebug, "    Detection %" PRIu64 " - Frame %" PRIu64 ": Caught up to a frame already tracked!\n", frame->num, frameRecord->num);
			return false; // Already tracked, maybe detected by 3D triangulation detection
		}
		TrackerRecord record = retroactivelyTrackFrame(pipeline, tracker, frameRecord, calibs);
		TrackerRecord &trackRecord = enterTrackerRecord(frameRecord, std::move(record));
		auto &mistrust = pipeline.params.track.mistrust;
		float trackerStartup = std::clamp<float>((float)(frameRecord->num - tracker.filter.firstObsFrame) / mistrust.mistrustEasePeriod, 0, 1);
		bool stillTrusted = tracker.mistrust < std::lerp(mistrust.maxMistrustStart, mistrust.maxMistrust, trackerStartup);
		if (!trackRecord.result.isTracked())
		{ // Don't record as real loss since this is retroactive
			LOG(LDetection2D, LDarn, "    Detection %" PRIu64 " - Frame %" PRIu64 ": Failed to find continuation of target with %d observations and %.3fpx mean error!\n",
				frame->num, frameRecord->num, trackRecord.error.samples, trackRecord.error.mean*PixelFactor);
			return false;
		}
		else if (!stillTrusted)
		{ // Don't record as real loss since this is retroactive
			LOG(LDetection2D, LDarn, "    Detection %" PRIu64 " - Frame %" PRIu64 ": Mistrusting newly detected target with %d observations and %.3fpx mean error!\n",
				frame->num, frameRecord->num, trackRecord.error.samples, trackRecord.error.mean*PixelFactor);
			return false;
		}
		LOG(LDetection2D, LTrace, "    Detection %" PRIu64 " - Frame %" PRIu64 ": Pixel Error after 2D target track: %fpx mean over %d points\n",
			frame->num, frameRecord->num, trackRecord.error.mean*PixelFactor, trackRecord.error.samples);
		if (stopToken.stop_requested())
			return false;
		return true;
	};

	FrameNum frameIndex = frame->num;

	for (int i = 0; i < 2; i++)
	{ // Do twice to reduce chance of blocking realtime processing for too long
		auto framesRecord = pipeline.record.frames.getView<false>();
		if (frameIndex >= framesRecord.endIndex())
		{ // FrameRecords were cleared while starting detection, abort
			LOG(LDetection2D, LDarn, "    Detection %" PRIu64 " - Frame %" PRIu64 ": Frames were cleared while detecting!\n", frame->num, frameIndex);
			return false;
		}
		auto frameRecordIt = framesRecord.pos(frameIndex+1);
		for (; frameRecordIt < framesRecord.end(); frameRecordIt++)
		{
			assert(frameRecordIt.accessible());
			if (!*frameRecordIt) continue;
			if (!frameRecordIt->get()->finishedProcessing) break;
			if (!trackFrame(*frameRecordIt))
				return false;
			frameIndex = frameRecordIt.index();
		}
		// Release view when leaving scope
	}

	LOG(LDetection2D, LDebug, "    Detection %" PRIu64 " - Frame %" PRIu64 ": Caught up to snapshot, syncing with realtime!\n", frame->num, frameIndex);

	std::unique_lock processing_lock(pipeline.processingMutex);
	if (stopToken.stop_requested())
		return false;

	{ // Finish the rest of the frames that were processed while waiting for the lock
		auto framesRecord = pipeline.record.frames.getView<false>();
		if (frameIndex >= framesRecord.endIndex())
		{ // FrameRecords were cleared while waiting for the lock, abort
			LOG(LDetection2D, LDarn, "    Detection %" PRIu64 " - Frame %" PRIu64 ": Frames were cleared while syncing with realtime!\n", frame->num, frameIndex);
			return false;
		}
		auto frameRecordIt = framesRecord.pos(frameIndex+1);
		for (; frameRecordIt < framesRecord.end(); frameRecordIt++)
		{
			assert(frameRecordIt.accessible());
			if (!*frameRecordIt) continue;
			if (!frameRecordIt->get()->finishedProcessing) break;
			if (!trackFrame(*frameRecordIt))
				return false;
			frameIndex = frameRecordIt.index();
		}
		// Release view when leaving scope
	}

	LOG(LDetection2D, LInfo, "    Detection %" PRIu64 " - Frame %" PRIu64 ": Caught up to most recent processed frame after %.1fms!\n", frame->num, frameIndex, dtMS(start, sclock::now()));

	// Finally, no more frames to catch up on, register as new tracked target
	int erased = std::erase_if(pipeline.tracking.dormantTargets, [&](const auto &d){ return d.id == tracker.id; });
	if (erased == 1)
	{
		pipeline.tracking.trackedTargets.push_back(std::move(tracker));
		SignalTrackerDetected(tracker.id);
	}
	return true;
}

void RetroactivelySimulateFilter(PipelineState &pipeline, FrameNum frameStart, FrameNum frameEnd)
{
	std::vector<CameraCalib> calibs = pipeline.getCalibs();

	std::unique_lock processing_lock(pipeline.processingMutex);

	std::vector<std::vector<Eigen::Vector2f> const *> points2D;
	auto &targets = pipeline.tracking.trackedTargets;

	auto framesRecord = pipeline.record.frames.getView<false>();
	frameStart = std::max(framesRecord.beginIndex(), frameStart>=3? (frameStart-3) : 0);
	frameEnd = std::min(framesRecord.endIndex(), frameEnd);
	auto frameRecordIt = framesRecord.pos(frameStart);
	while ((!*frameRecordIt || !frameRecordIt->get()->finishedProcessing) && frameRecordIt.index() < frameEnd) frameRecordIt++;
	for (; frameRecordIt.index() < frameEnd; frameRecordIt++)
	{
		if (!*frameRecordIt || !frameRecordIt->get()->finishedProcessing) continue;
		FrameRecord &frameRecord = *frameRecordIt->get();
		points2D.resize(frameRecord.cameras.size());
		for (int c = 0; c < frameRecord.cameras.size(); c++)
			points2D[c] = &frameRecord.cameras[c].points2D;
		std::vector<CameraCalib> trackCalibs(calibs.begin(), calibs.begin()+frameRecord.cameras.size());
		for (auto &trackRecord : frameRecord.trackers)
		{
			if (!trackRecord.result.isDetected() && !trackRecord.result.isTracked()) continue;
			auto targetIt = std::find_if(targets.begin(), targets.end(),
				[&](auto &e){ return e.id == trackRecord.id; });
			if (targetIt == targets.end()) continue; // Not interested in lost targets anyway
			if (targetIt->filter.lastObsFrame > frameRecord.num || trackRecord.result.isDetected())
			{ // Initialise filter as good as possible
				targetIt->filter = TrackerFilter(trackRecord.pose.filtered, frameRecord.time, frameRecord.num, pipeline.params.track);
				continue;
			}

			if (targetIt->inertial)
				integrateIMU(targetIt->filter, targetIt->inertial, targetIt->obs, frameRecord.time, pipeline.params.track);

			trackRecord.result = simulateTrackTarget(targetIt->filter, targetIt->target, targetIt->obs,
				trackCalibs, points2D, trackRecord, frameRecord.time, frameRecord.num, pipeline.params.track);

			if (targetIt->inertial)
				postCorrectIMU(*targetIt, targetIt->filter, targetIt->inertial, targetIt->obs, frameRecord.time, pipeline.params.track);

			trackRecord.pose = targetIt->obs.pose;
			trackRecord.ext = ptr::make_value<TrackerPoseExtended>(targetIt->obs.ext);
			recordTrackerInertial(trackRecord, targetIt->inertial);
		}
	}
}

void RetroactivelySimulateMistrust(PipelineState &pipeline, std::size_t frameStart, std::size_t frameEnd)
{
	std::unique_lock processing_lock(pipeline.processingMutex);

	std::map<int, float> trackerMistrust;

	auto framesRecord = pipeline.record.frames.getView<false>();
	frameStart = std::max(framesRecord.beginIndex(), frameStart>=3? (frameStart-3) : 0);
	frameEnd = std::min(framesRecord.endIndex(), frameEnd);
	auto frameRecordIt = framesRecord.pos(frameStart);
	for (; frameRecordIt.index() < frameEnd; frameRecordIt++)
	{
		if (!*frameRecordIt || !frameRecordIt->get()->finishedProcessing) continue;
		FrameRecord &frameRecord = *frameRecordIt->get();
		// Fetch mistrust from last frame
		for (auto &tracker : frameRecord.trackers)
			tracker.mistrust = trackerMistrust[tracker.id];
		// Update mistrust rating of each tracker based on matched points
		// Can rely on match2D of tracker records as this is used for debugging and can thus freely use internal data
		auto occupiedMarkers = getMarkerMatchesFromTrackers(*frameRecordIt);		
		for (auto &tracker : frameRecord.trackers)
		{
			if (!tracker.match2D) continue;
			updateTrackerMistrust(pipeline.params.track.mistrust, *frameRecordIt, occupiedMarkers,
				*tracker.match2D, tracker.result, tracker.mistrust);
		};
		// Gather new mistrust for next frame
		trackerMistrust.clear();
		for (auto &tracker : frameRecord.trackers)
		{
			if (tracker.result.hasFlag(TrackingResult::REMOVED)) continue;
			trackerMistrust[tracker.id] = tracker.mistrust;
		}
	}
}

// ----------------------------------------------------------------------------
// Synchronous Tracking Pipeline
// ----------------------------------------------------------------------------

void UpdateTrackingPipeline(PipelineState &pipeline, std::vector<CameraPipeline*> &cameras, std::shared_ptr<FrameRecord> &frame, bool trackTargets)
{
	pclock::time_point start, trk0, trk1, tri0, tri1, tri2, tri3, tri4, det0, det1, det2, tpt0, tpt1, tpt2, tpt3;
	start = pclock::now();

	// Aggregate points and camera calibrations
	std::vector<CameraCalib> calibs(cameras.size());
	std::vector<std::vector<Eigen::Vector2f> const *> rawPoints2D(cameras.size());
	std::vector<std::vector<Eigen::Vector2f> const *> points2D(cameras.size());
	std::vector<std::vector<BlobProperty> const *> properties(cameras.size());
	std::vector<std::vector<BlobUsage>*> blobUse(cameras.size());
	std::vector<std::vector<int>> remainingPoints2D(calibs.size());
	frame->remainingPoints2D.resize(frame->cameras.size());
	for (int c = 0; c < cameras.size(); c++)
	{
		calibs[c]= cameras[c]->calib;
		rawPoints2D[c] = &frame->cameras[calibs[c].index].rawPoints2D;
		points2D[c] = &frame->cameras[calibs[c].index].points2D;
		properties[c] = &frame->cameras[calibs[c].index].properties;
		blobUse[c] = &frame->cameras[calibs[c].index].blobUse;
		blobUse[c]->resize(rawPoints2D[c]->size(), BlobUsage::Unused);
		// TODO: If we ever do separated processing groups of cameras, this might want to use existing remainingPoints2D
		remainingPoints2D[c].resize(points2D[c]->size());
		std::iota(remainingPoints2D[c].begin(), remainingPoints2D[c].end(), 0);
	}

	auto &track = pipeline.tracking;
	std::vector<int> remainingPoints3D;

	/*
	track targets in remainingPoints2D
		remove from remainingPoints2D for targets, markers, triangulations
	track transient markers in remainingPoints2D for markers
		remove from remainingPoints2D for triangulations
	triangulate remainingPoints2D for triangulations
	combine tracked markers and new triangulations into markers3D (as remainingPoints3D)
	TODO: track skeletons in remainingPoints3D
		remove from remainingPoints2D for targets
	cluster remainingPoints3D
	detect targets in remainingPoints3D
		remove from remainingPoints3D
		perhaps outright invalidate tracked markers involved
		remove from remainingPoints2D for targets
	transition remainingPoints3D into transient markers
		potentially match over a few frames in 3D first
	cluster remainingPoints2D for targets
	detect targets in remainingPoints2D for targets (async)
	*/

	auto occupyConflictedMatches2D = [&](std::vector<std::vector<int>> &conflictedMatches2D)
	{
		for (int c = 0; c < calibs.size(); c++)
		{
			if (conflictedMatches2D[c].empty()) continue;
			std::sort(conflictedMatches2D[c].begin(), conflictedMatches2D[c].end());
			auto remRemoveEnd = remove_sorted(
				remainingPoints2D[c].begin(), remainingPoints2D[c].end(),
				conflictedMatches2D[c].begin(), conflictedMatches2D[c].end()
			);
			remainingPoints2D[c].erase(remRemoveEnd, remainingPoints2D[c].end());
			// Mark use of points as conflicted
			for (int &pt : conflictedMatches2D[c])
				(*blobUse[c])[pt] = BlobUsage::Conflicted;
		}
	};

	auto occupyTargetMatches2D = [&](const TargetMatch2D &targetMatch2D)
	{
		for (int c = 0; c < calibs.size(); c++)
		{
			int cc = calibs[c].index;
			if (targetMatch2D.points2D[cc].empty()) continue;
			remainingPoints2D[c].erase(std::remove_if(remainingPoints2D[c].begin(), remainingPoints2D[c].end(), [&](int p) {
				for (auto &match : targetMatch2D.points2D[cc])
					if (match.second == p)
						return true;
				return false;
			}), remainingPoints2D[c].end());
			// Mark use of points as tracked
			for (auto &match : targetMatch2D.points2D[cc])
				(*blobUse[c])[match.second] = BlobUsage::Tracked;
		}
	};

	auto occupyTargetMatches3D = [&](const TargetMatch2D &targetMatch2D)
	{ // Find and efficiently remove triangulated points if they are occupied
		auto begin_tri = std::lower_bound(remainingPoints3D.begin(), remainingPoints3D.end(), track.transientMarkers.size());
		remainingPoints3D.erase(std::remove_if(begin_tri, remainingPoints3D.end(), [&](int p)
		{
			// TODO: Invalidate transient markers involved in detection3D? Would need to switch here
			auto &tri = track.triangulations3D[p - track.transientMarkers.size()];
			for (auto &sample : tri.samples)
			{
				// NOTE: Relies on sample.camera indexing into full cameras
				for (auto &match : targetMatch2D.points2D[sample.camera])
					if (sample.blob == match.second)
						return true;
			}
			return false;
		}), remainingPoints3D.end());	
	};

	auto occupyTargetCandidate3D = [&](const TargetCandidate3D &candidate)
	{ // Find and efficiently remove triangulated points if they are occupied
		// TODO: Invalidate transient markers involved in detection3D? Would need to switch here
		remainingPoints3D.erase(std::remove_if(remainingPoints3D.begin(), remainingPoints3D.end(), [&](int p)
		{
			return std::find(candidate.points.begin(), candidate.points.end(), p) != candidate.points.end();
		}), remainingPoints3D.end());	
	};

	auto checkAndAdoptTransientMarkers = [&]()
	{ // Assign IDs to markers validated for minimum period
		auto frames = pipeline.record.frames.getView();
		for (auto markerIt = track.transientMarkers.begin(); markerIt != track.transientMarkers.end();)
		{
			auto &marker = *markerIt;
			if (marker.id != 0)
			{ // Already assigned
				markerIt++;
				continue;
			}
			bool conflicted = false;
			for (auto &initMarker : marker.initTris)
				if (frames[initMarker.first]->markers3D[initMarker.second].id != 0)
					conflicted = true;
			if (conflicted)
			{ // Conflicted (another marker claimed one used in this)
				LOG(LTracking, LDebug, "Found conflict in newly detected, not yet validated tracked marker!");
				markerIt = track.transientMarkers.erase(markerIt);
				continue;
			}
			if (marker.initTris.size() >= pipeline.params.marker.detect.minValidationFrames)
			{ // Accept and assign ID - and retroactively set that ID for init markers
				marker.id = track.ongoingMarkerID++;
				LOG(LTracking, LDebug, "Validated newly detected tracked marker with ID %d!", marker.id);
				for (auto &initMarker : marker.initTris)
					frames[initMarker.first]->markers3D[initMarker.second].id = marker.id;
				marker.initTris = {}; // Clear
			}
			markerIt++;
		}
	};

	{ // Integrate orphaned IMU up until recent frame
		int i = 0;
		for (auto &tracker : track.orphanedIMUs)
		{
			LOG(LTracking, LDebug, "Integrating orphaned IMU %d!\n", i++);
			integrateIMU(tracker.filter, tracker.inertial, tracker.obs, frame->time, pipeline.params.track);
		}
		// TODO: Associate orphaned IMU with tracked target
	}

	if (trackTargets)
	{ // 6-DOF Target Tracking

		trk0 = pclock::now();

		// Async Detection writes to frame->trackers while UI is reading, meaning it has to be thread-safe (2/5)
		// Preallocate memory for these trackers + 1 async detection (reallocate on synchronous detections as required)
		frame->trackers.reserve(track.trackedTargets.size() + track.virtualTrackers.size() + 1);
		assert(frame->trackers.empty());
		frame->trackers.resize(track.trackedTargets.size());

		// Preallocate conflictedMatches for all trackers
		static std::vector<std::vector<std::vector<int>>> conflictedMatches2D;
		preallocConservative<true>(conflictedMatches2D, track.trackedTargets.size(), calibs.size());

	#pragma omp parallel for schedule(dynamic) num_threads(std::min<int>(track.trackedTargets.size(), pipeline.params.track.maxParallelism))
		for (int t = 0; t < track.trackedTargets.size(); t++)
		{
			LazyNameWorkerThread();

			auto &tracker = *std::next(track.trackedTargets.begin(), t);
			LOG(LTracking, LDebug, "Tracking target %d (name %s) with %d markers!",
				tracker.id, tracker.label.c_str(), (int)tracker.target.calib.markers.size());

			auto &record = frame->trackers[t];
			record.id = tracker.id;
			record.match2D = ptr::make_value<TargetMatch2D>();

			if (tracker.inertial)
				integrateIMU(tracker.filter, tracker.inertial, tracker.obs, frame->time, pipeline.params.track);

			// TODO: Add seeded re-detection for targets with inertial units
			// If not optically tracked, just inertially, do seeded re-detection attempts instead of tracking

			TimePoint_t start = sclock::now();
			record.result = trackTarget(tracker.filter, tracker.target, tracker.obs, *record.match2D,
				conflictedMatches2D[t], calibs, points2D, properties, remainingPoints2D,
				frame->time, frame->num, frame->cameras.size(), pipeline.params.track);
			record.procTimeMS = dtMS(start, sclock::now());

			if (tracker.inertial && record.result.isTracked())
				postCorrectIMU(tracker, tracker.filter, tracker.inertial, tracker.obs, frame->time, pipeline.params.track);

			recordTargetTracking(record, tracker);

			// Shortcut to output tracking results
			SignalTrackerTracked(*frame, record, tracker.filter, tracker.inertial);
		}

		auto occupiedMarkers = getMarkerMatchesFromTrackers(frame);
		int t = 0;
		for (auto &tracker : track.trackedTargets)
		{
			auto &record = frame->trackers[t];
			auto &conflicts = conflictedMatches2D[t];
			t++;

			// Has to run on main pipeline thread for recursive pipeline mutex to work
			if (tracker.inertial && tracker.inertial.calibDirty)
				SignalIMUCalibUpdate(tracker.id, tracker.inertial.imu->id, tracker.inertial.calib);

			// Update mistrust rating of tracker based on matched points
			auto &mistrust = pipeline.params.track.mistrust;
			updateTrackerMistrust(mistrust, frame, occupiedMarkers,
				*record.match2D, record.result, tracker.mistrust);
			record.mistrust = tracker.mistrust;
			float trackerStartup = std::clamp<float>((float)(frame->num - tracker.filter.firstObsFrame) / mistrust.mistrustEasePeriod, 0, 1);
			bool stillTrusted = record.mistrust < std::lerp(mistrust.maxMistrustStart, mistrust.maxMistrust, trackerStartup);

			if (stillTrusted && record.result.isTracked() && !record.result.hasFlag(TrackingResult::FILTER_FAILED))
			{
				LOG(LTracking, LDebug, "    Found continuation of target %d (name %s) with %d observations and %.3fpx mean error!\n",
					record.id, tracker.label.c_str(), record.error.samples, record.error.mean*PixelFactor);

				// Occupy all 2D points of tracked target
				occupyTargetMatches2D(*record.match2D);
				occupyConflictedMatches2D(conflicts);
				recordTrackingTargetData(pipeline, record.id, *record.match2D, tracker.target.calib, frame);

				/* if (targetMatch2D.error.mean*PixelFactor > 0.5 && IsDebugging())
				{
					pipeline.processingMutex.unlock();
					Breakpoint();
					pipeline.processingMutex.lock();
				} */

				if (pipeline.isSimulationMode)
				{
					// Try to find ground truth pose of what it believes it is tracking (it may have detected wrong)
					Eigen::Isometry3f gtPose = pipeline.simulation.contextualRLock()->getGTPose(record.id);
					std::pair<double,double> GTErrorOpt = calculatePoseError(gtPose, record.pose.observed);
					LOG(LTracking, LDebug, "    GT Opt Tracking Error: %fmm, %fdeg\n", GTErrorOpt.first, GTErrorOpt.second);
					std::pair<double,double> GTError = calculatePoseError(gtPose, record.pose.filtered);
					LOG(LTracking, LDebug, "    GT Tracking Error: %fmm, %fdeg\n", GTError.first, GTError.second);
					if (GTError.first > 10 || GTError.second > 5)
						LOG(LTracking, LDarn, "=== WAY too high tracking error!!!\n");
				}
			}
			else
			{
				LOG(LTracking, LDarn, "Failed to track target %d (name %s), got %d observations and %.3fpx mean error!\n",
					record.id, tracker.label.c_str(), record.error.samples, record.error.mean*PixelFactor);

				if (!stillTrusted)
					record.result.setFlag(TrackingResult::REMOVED);

				if (IsDebugging())
				{
					pipeline.processingMutex.unlock();
					Breakpoint();
					pipeline.processingMutex.lock();
				}

				if (!stillTrusted)
				{ // Push to dormant targets for re-detection
					LOG(LTracking, LWarn, "Decided to drop tracking of target %d (name %s) after increased mistrust!\n",
						tracker.id, tracker.label.c_str());
				}
			}

			tracker.result = record.result;
		}

		for (auto &tracker : track.virtualTrackers)
		{
			std::vector<TrackerFilter *> subtrackers(tracker.virt.config.ids.size());
			for (int i = 0; i < tracker.virt.config.ids.size(); i++)
			{
				for (auto &trkTgt : track.trackedTargets)
				{
					if (trkTgt.id != tracker.virt.config.ids[i]) continue;
					if (trkTgt.result.isTracked()) subtrackers[i] = &trkTgt.filter;
					break;
				}
				for (auto &trkMk : track.inertialMarkers)
				{
					if (trkMk.id != tracker.virt.config.ids[i]) continue;
					if (trkMk.result.isTracked()) subtrackers[i] = &trkMk.filter;
					break;
				}
			}

			TrackingResult prevRes = tracker.result;
			TimePoint_t start = sclock::now();
			tracker.result = processVirtualTracker(tracker.filter, tracker.virt, tracker.obs, subtrackers, frame->time, frame->num, pipeline.params.virt);
			float procTimeMS = dtMS(start, sclock::now());
			if (tracker.result.isTracked() || tracker.result.isDetected())
			{
				TrackerRecord record(tracker.id, tracker.result, procTimeMS);
				record.pose = tracker.obs.pose;
				record.visual = ptr::make_value<TrackerRecordVis>();
				record.visual->virtualRelations = std::move(tracker.virt.relations);
				record.visual->virtualSubtrackers = std::move(tracker.virt.subtrackers);
				record.virtualError = tracker.virt.error;
				enterTrackerRecord(frame, std::move(record));

				if (!prevRes.isTracked() && !prevRes.isDetected())
					SignalTrackerDetected(tracker.id);
			}
		}

		trk1 = pclock::now();
	}

	std::vector<std::vector<int>> triangulatablePoints2D = remainingPoints2D;

	if (pipeline.params.marker.enabled)
	{ // Single Marker Tracking

		tpt0 = pclock::now();

		// TODO: Integrate tracked IMUMarkers to be matched alongside TransientMarkers
		// Given the IMU support they'll have more reliable matching, but still they compete with each other

		std::vector<std::vector<int>> matches2D;
		std::vector<std::vector<int>> conflictedMatches2D(calibs.size());
		trackMarker(track.transientMarkers, matches2D, conflictedMatches2D, frame->markerSearch,
			calibs, points2D, properties, remainingPoints2D,
			frame->time, frame->num, frame->cameras.size(), pipeline.params.marker);

		// Remove matched points from points used for triangulation
		for (int c = 0; c < calibs.size(); c++)
		{
			std::sort(matches2D[c].begin(), matches2D[c].end());
			std::sort(conflictedMatches2D[c].begin(), conflictedMatches2D[c].end());
			auto triRemoveEnd = triangulatablePoints2D[c].end();
			triRemoveEnd = remove_sorted(
				triangulatablePoints2D[c].begin(), triRemoveEnd,
				matches2D[c].begin(), matches2D[c].end()
			);
			triRemoveEnd = remove_sorted(
				triangulatablePoints2D[c].begin(), triRemoveEnd,
				conflictedMatches2D[c].begin(), conflictedMatches2D[c].end()
			);
			triangulatablePoints2D[c].erase(triRemoveEnd, triangulatablePoints2D[c].end());
			// triangulatablePoints2D[c] remains sorted, though it's not required to be

			// Mark use of points
			for (int &pt : conflictedMatches2D[c])
				(*blobUse[c])[pt] = BlobUsage::Conflicted;
			for (int &pt : matches2D[c])
				(*blobUse[c])[pt] = BlobUsage::Tracked;
		}

		// Remove lost TransientMarkers
		for (auto markerIt = track.transientMarkers.begin(); markerIt != track.transientMarkers.end();)
		{
			if (markerIt->result.isTracked() || (markerIt->id > 0 && (frame->num - markerIt->filter.lastObsFrame) <= pipeline.params.marker.maxDropoutFrames))
			{ // Tracked marker, or validated marker within dropout tolerances
				markerIt++;
			}
			else
			{ // Not yet validated marker or outside dropout tolerances
				LOG(LTracking, LDebug, "Failed to find continuation of tracked marker!");
				markerIt = track.transientMarkers.erase(markerIt);
			}
		}

		// TODO: Try to match TransientMarkers with an untracked IMUMarker, or even an OrphanedIMU
		// Consider cues over multiple frames from the respective IMUs, and eventually associate with IMUMarker

		tpt1 = pclock::now();
	}
	else
	{
		tpt0 = tpt1 = pclock::now();
		track.transientMarkers.clear();
	}

	{ // Triangulate unoccupied 2D points
		auto &params = pipeline.params.tri;

		tri0 = pclock::now();

		track.lastTriangulations3D.swap(track.triangulations3D);
		track.triangulations3D.clear();

		// Find potential point correspondences as TriangulatedPoints
		triangulateRayIntersections(calibs, points2D, triangulatablePoints2D, track.triangulations3D,
			params.maxIntersectError, params.minIntersectError);

		tri1 = pclock::now();

		// Resolve conflicts between triangulated points by dropping conflicting observations and points below confidence level
		// Note this uses internal data from triangulateRayIntersections to help resolve
		resolveTriangulationConflicts(calibs, track.triangulations3D, params.maxIntersectError, params.minIntersectionConfidence);

		LOG(LTracking, LDebug, "%d triangulated points detected", (int)track.triangulations3D.size());

		tri2 = pclock::now();

		// Refine triangulation
		for (auto &tri : track.triangulations3D)
			refineTriangulationIterative<float>(points2D, properties, calibs, tri, params.refineIterations);

		tri3 = pclock::now();
	}

	// Compile markers into unified format
	frame->markers3D.reserve(track.transientMarkers.size() + track.triangulations3D.size());
	frame->markersCov.reserve(track.transientMarkers.size() + track.triangulations3D.size());
	std::vector<Eigen::Vector3f> points3D;
	points3D.reserve(track.transientMarkers.size() + track.triangulations3D.size());

	for (auto &marker : track.transientMarkers)
	{
		if (marker.result.isState(TrackingResult::NO_TRACK))
			continue; // Or record with 0 samples?

		// TODO: Use raw position instead if sample count over a limit?
		Eigen::Vector3f pos = marker.filter.state.position().cast<float>();
		Eigen::Matrix3f cov = marker.filter.state.errorCovariance().topLeftCorner<3,3>().cast<float>();
		float uncertainty3D = get3DUncertainty(cov);
		float confidence = getTriConfidence(marker.samples.size()-marker.uncertain, marker.uncertain);

		LOG(LTriangulation, LTrace, "    -> Tracked marker of size %.3fmm with %d samples (confidence %.1f), %.2fmm 3D uncertainty and %.2fpx reprojection RMSE",
			marker.marker.size*1000, (int)marker.samples.size(), confidence, uncertainty3D*1000, marker.error2D*PixelFactor);

		if (marker.id == 0)
		{ // Not yet validated, add init marker using markers3D index
			marker.initTris.emplace_back(frame->num, frame->markers3D.size());
		}

		frame->markers3D.emplace_back(marker.id, pos, marker.error2D, uncertainty3D, marker.marker.size, marker.samples.size(), confidence);
		frame->markersCov.emplace_back(cov.cast<CovStorageScalar>());
		points3D.emplace_back(pos);
	}

	for (auto &tri : track.triangulations3D)
	{
		float error2D = getTriReprojectionRMSE<float>(points2D, calibs, tri);

		// Estimate size
		tri.size = 0.0f;
		for (auto &sample : tri.samples)
		{
			float size2D = properties[sample.camera]->at(sample.blob).size;
			Eigen::Vector2f rawPt = rawPoints2D[sample.camera]->at(sample.blob);
			float size3D = estimate3DSize(calibs[sample.camera], tri.pos, rawPt, size2D);
			//float size3D = estimate3DSizeSimple(calibs[sample.camera], tri.pos, size2D);
			tri.size += size3D;
			LOG(LTriangulation, LTrace, "        Cam %d estimated size is %.3fmm", sample.camera, size3D*1000);
		}
		tri.size /= tri.samples.size();

		// Mark use of points
		for (auto &sample : tri.samples)
			(*blobUse[sample.camera])[sample.blob] = BlobUsage::Triangulated;

		// Remap camera indices from current subset to all cameras for storage
		for (auto &sample : tri.samples)
			sample.camera = calibs[sample.camera].index;

		LOG(LTriangulation, LTrace, "    -> Triangulation of size %.3fmm with %d samples (confidence %.1f), %.2fmm 3D error and %.2fpx reprojection RMSE",
			tri.size*1000, (int)tri.samples.size(), tri.confidence, tri.error*1000, error2D*PixelFactor);

		frame->markers3D.emplace_back(0, tri.pos, error2D, tri.error, tri.size, tri.samples.size(), tri.confidence);
		frame->markersCov.emplace_back(Eigen::Vector3f::Constant(tri.error*tri.error).cast<CovStorageScalar>().asDiagonal());
		points3D.emplace_back(tri.pos);
	}

	if (pipeline.params.marker.enabled)
	{ // Check if any new marker is now validated and assign an ID to them
		checkAndAdoptTransientMarkers();
	}

	const auto &clustering = pipeline.params.cluster;

	std::vector<TriCluster3D> clustersTri3D;
	std::vector<Cluster3DStats> trackedClustersTri3D;
	{ // 3D Marker Clustering

		// Fill point 3D index list to pass to functions
		remainingPoints3D.resize(points3D.size());
		std::iota(remainingPoints3D.begin(), remainingPoints3D.end(), 0);

		// Clustering triangulated points
		clustersTri3D = dbscan<3,float, int>(points3D, clustering.tri3DCluster.maxDistance, clustering.tri3DCluster.minPoints);
		trackedClustersTri3D.reserve(clustersTri3D.size());
		for (auto &cluster : clustersTri3D)
			trackedClustersTri3D.emplace_back(calculateClusterStats3D(cluster, points3D));
		// TODO: Use for target detection in 3D point cloud
		// TODO: Track clusters in 3D (2/5) and use for cycling through detections to spread across frames
		// TODO: Triangulated clusters2D (clusters2DTri) will likely be a superset of this, merge somehow?

		LOG(LTracking, LDebug, "Grouped %d 3D markers into %d clusters!", (int)points3D.size(), (int)clustersTri3D.size());
		for (auto &cluster : clustersTri3D)
			LOG(LTracking, LDebug, "    Cluster has %d 3D points!", (int)cluster.size());
	}

	tri4 = pclock::now();

	if (pipeline.isSimulationMode && pipeline.curSimulated && SHOULD_LOG(LTriangulation, LTrace))
	{
		if (pipeline.tracking.ongoingMarkerID > pipeline.simPointIDMap.size())
			pipeline.simPointIDMap.resize((pipeline.tracking.ongoingMarkerID+100)*2, -1);

		auto sim_lock = pipeline.simulation.contextualRLock();
		for (int p = 0; p < frame->markers3D.size(); p++)
		{
			auto trMk = frame->markers3D[p];
			float bestDistSq = std::numeric_limits<float>::max();
			int bestID = -1;
			for (auto &gtMk : pipeline.curSimulated->markers3D)
			{
				float distSq = (trMk.pos - gtMk.pos).squaredNorm();
				if (distSq < bestDistSq)
				{
					bestDistSq = distSq;
					bestID = gtMk.id;
				}
			}

			if (trMk.id == 0)
			{
				if (bestID >= 0 && bestDistSq > 0.005*0.005)
				{
					LOG(LTriangulation, LDarn, "    Triangulated point %d has closest GT marker %d with distance of %.2fmm!\n",
						p, bestID, std::sqrt(bestDistSq)*1000);
				}
				continue;
			}

			auto mk = std::find_if(track.transientMarkers.begin(), track.transientMarkers.end(), [&](auto &m){ return m.id == trMk.id; });

			int gtID = pipeline.simPointIDMap[trMk.id];
			if (gtID == -1)
			{
				int alive = mk->filter.lastObsFrame - mk->filter.firstObsFrame;
				if (bestDistSq < 0.005*0.005)
				{
					pipeline.simPointIDMap[trMk.id] = bestID;
					LOG(LTriangulation, alive > 5? LWarn : (alive > 1? LDarn : LDebug), "    Marker %d was associated with closest GT marker %d with distance of %.2fmm after %d frames!\n",
						trMk.id, bestID, std::sqrt(bestDistSq)*1000, alive);
				}
				else if (bestID >= 0)
				{
					LOG(LTriangulation, alive >= 5? LWarn : LDarn, "    Marker %d failed to associate with closest GT marker %d with distance of %.2fmm after %d frames!\n",
						trMk.id, bestID, std::sqrt(bestDistSq)*1000, alive);
				}
			}
			else
			{ // Already associated to a GT marker
				auto gtPt = std::find_if(sim_lock->points.begin(), sim_lock->points.end(), [&](auto &p){ return p.id == gtID; });
				bool gtExists = gtPt != sim_lock->points.end();
				float gtDist = gtExists? (trMk.pos - gtPt->pos).norm() : 0;
				if (!gtExists)
				{
					LOG(LTriangulation, LError, "    Marker %d maps to GT marker %d which disappeared and became untrackable, but it now tracks closest %d with distance of %.2fmm!\n",
						trMk.id, gtID, bestID, std::sqrt(bestDistSq)*1000);
					Breakpoint(1);
				}
				else if (gtID != bestID)
				{
					LOG(LTriangulation, LError, "    Marker %d maps to GT marker %d (distance %.2fmm) but is closest to %d with distance of %.2fmm!\n",
						trMk.id, gtID, gtDist*1000, bestID, std::sqrt(bestDistSq)*1000);
					pipeline.simPointIDMap[trMk.id] = bestID; // Only warn once
					Breakpoint(1);
				}
				else if (gtDist > 0.02)
				{
					LOG(LTriangulation, LWarn, "    Marker %d maps to GT marker %d (distance %.2fmm) but is drifting away! Closest to %d with distance of %.2fmm!\n",
						trMk.id, gtID, gtDist*1000, bestID, std::sqrt(bestDistSq)*1000);
				}
			}
		}
	}

	if (IsDebugging(2))
	{
		for (int c = 0; c < calibs.size(); c++)
		{
			for (int p = 0; p < points2D[c]->size(); p++)
			{
				Eigen::Vector2f pt = (*points2D[c])[p];
				float blobSize = (*properties[c])[p].size * calibs[c].resFactor;
				BlobUsage usage = (*blobUse[c])[p];
				int exact = 0, fitting = 0, closeby = 0;
				for (int m = 0; m < frame->markers3D.size(); m++)
				{
					auto trMk = frame->markers3D[m];
					Eigen::Vector2f proj = projectPoint2D(calibs[c].camera, trMk.pos);
					float projSize = calculate2DSizeSimple(calibs[c], trMk.pos, trMk.size) * calibs[c].resFactor;
					float dist = (pt - proj).norm() * calibs[c].resFactor;
					float rayHit = dist - projSize;
					float overlap = dist - projSize - blobSize;
					LOG(LPipeline, LTrace, "Camera %d Observation %d dist %.2fpx, proj size %.2fpx, blob size %.2fpx, ray hit %.2fpx, overlap %.2fpx, ",
						c, p, dist*PixelFactor, projSize*PixelFactor, blobSize*PixelFactor, rayHit*PixelFactor, overlap*PixelFactor);
					if (dist < 0.6f * PixelSize) exact++;
					if (dist < 1.5f * PixelSize || rayHit < 0.0f * PixelSize) fitting++;
					if (dist < 5.0f * PixelSize || overlap < -0.5f * PixelSize) closeby++;
				}
				const char *basUsage = nullptr;
				if (usage == BlobUsage::Unused && closeby > 0)
					basUsage = "Unused";
				else if (usage == BlobUsage::Triangulated && (exact != 1 || closeby > 1))
					basUsage = "Triangulated";
				else if (usage == BlobUsage::Tracked && (exact != 1 && fitting != 1))
					basUsage = "Tracked";
				else if (usage == BlobUsage::Conflicted && closeby < 2)
					basUsage = "Conflicted";
				if (basUsage != nullptr)
				{
					LOG(LPipeline, LWarn, "Frame %" PRIu64 " Camera %d Observation %d is %s but nearby points suggest otherwise: "
						"%d exact, %d fitting, %d closeby!", frame->num, c, p, basUsage, exact, fitting, closeby);
					Breakpoint(2);
				}
			}
		}
	}

	det0 = pclock::now();

	const auto &detect = pipeline.params.detect;

	if (trackTargets && !detect.suspendDetections)
	{ // Target detection in 3D point cloud

		auto dormantIt = pipeline.tracking.dormantTargets.begin();
		while (dormantIt != pipeline.tracking.dormantTargets.end())
		{
			if (!dormantIt->target.detectionConfig.match3D)
			{
				dormantIt++;
				continue;
			}
			DormantTarget &dormant = *dormantIt;
			int minPtCnt = std::max(3, std::min((int)dormant.target.calib.markers.size(), detect.tri.minPointCount));
			if (frame->markers3D.size() < minPtCnt)
			{
				dormantIt++;
				continue;
			}
			LOG(LTracking, LDebug, "Trying to detect target %d (name %s) with %d markers in 3D point cloud!\n",
				dormant.id, dormant.label.c_str(), (int)dormant.target.calib.markers.size());
			TimePoint_t start = sclock::now();

			// Detect target in remaining 3D point cloud
			Detection3DConfig config(
				detect.tri.sigmaError * dormantIt->target.detectionConfig.matchTolerance,
				detect.tri.poseSigmaError * dormantIt->target.detectionConfig.matchTolerance,
				detect.tri.quickAssignTargetMatches,
				dormantIt->target.detectionConfig.matchUncertainty
			);
			TargetCandidate3D candidate = detectTarget3D(dormant.target.calib,
				frame->markers3D, remainingPoints3D, config);

			float maxError = dormantIt->target.detectionConfig.matchUncertainty + detect.tri.maxErrorRMSE * dormantIt->target.detectionConfig.matchTolerance;
			bool acceptCandidate = candidate.points.size() >= minPtCnt && candidate.MSE < maxError*maxError;
			if (acceptCandidate)
			{
				// Use pose candidate to track target with 2D points
				// TODO: Consider lower (numeric?) covariance - 3D point detection is accurate enough to not need thiss
				CovarianceMatrix covariance = pipeline.params.track.filter.getSyntheticCovariance<float>() * detect.tri.covSigma;
				auto match2D = ptr::make_value<TargetMatch2D>();
				std::vector<std::vector<int>> conflictedMatches2D(calibs.size());
				trackTarget2D(pipeline.params.track, dormant.target.calib,
					candidate.pose, covariance,
					calibs, frame->cameras.size(), points2D, properties, remainingPoints2D,
					conflictedMatches2D, *match2D, dormant.target.data);

				float procTimeMS = dtMS(start, sclock::now());
				acceptCandidate = match2D->error.samples >= pipeline.params.track.quality.minTotalObs
								&& match2D->error.mean < pipeline.params.track.quality.maxTotalError;
				if (acceptCandidate)
				{ // Register as tracked target
					{ // Make sure no async detection of this target is ongoing
						if (pipeline.tracking.asyncDetection && pipeline.tracking.asyncDetectTargetID == dormant.id)
						{
							LOG(LDetection2D, LDebug, "    Interrupting async detection because tracker has been found!\n");
							pipeline.tracking.asyncDetectionStop.request_stop();
						}
					}

					LOG(LTracking, LInfo, "    Added dormant tracked target %s back with %d points and %fmm RMSE"
						", now with %d 2D points and %fpx mean error!\n",
						dormant.label.c_str(), (int)candidate.points.size(), std::sqrt(candidate.MSE),
						match2D->error.samples, match2D->error.mean*PixelFactor);

					// Occupy points matched to target
					occupyTargetCandidate3D(candidate);
					//occupyTargetMatches3D(*match2D); // Above should do about the same but faster
					occupyTargetMatches2D(*match2D);
					occupyConflictedMatches2D(conflictedMatches2D);

					// Create tracked target
					TrackedTarget tracker(std::move(dormant), match2D->pose, frame->time, frame->num, pipeline.params.track);

					// Create tracker record
					TrackerRecord record(tracker.id, TrackingResult::DETECTED_M3D, procTimeMS);
					record.match2D = std::move(match2D);
					recordTargetTracking(record, tracker);

					// Shortcut to output tracking results
					SignalTrackerDetected(tracker.id);
					SignalTrackerTracked(*frame, record, tracker.filter, tracker.inertial);

					enterTrackerRecord(frame, std::move(record));

					pipeline.tracking.trackedTargets.push_back(std::move(tracker));
				}
				else
				{
					LOG(LTracking, LDebug, "    No good candidate, best has %d points and %fmm RMSE!\n",
						(int)candidate.points.size(), std::sqrt(candidate.MSE));

					TrackerRecord record{ dormant.id, TrackingResult::MATCHED_3D, procTimeMS };
					recordTargetProbe(record, std::move(match2D));
					enterTrackerRecord(frame, std::move(record));
				}

				// Async Detection writes to frame->trackers while UI is reading, meaning it has to be thread-safe (3/5)
				// Ensure that after any 3D detections we still have space allocated for a potential async detection entry 
				frame->trackers.reserve(frame->trackers.capacity() + 1);

				if (IsDebugging())
				{
					pipeline.processingMutex.unlock();
					Breakpoint();
					pipeline.processingMutex.lock();
				}
			}
			else if (candidate.points.size() > 0)
			{
				LOG(LTracking, LDebug, "    No good candidate, best has %d points and %fmm RMSE!\n",
					(int)candidate.points.size(), std::sqrt(candidate.MSE));
			}

			if (pipeline.isSimulationMode)
			{
				// Try to find ground truth pose of what it believes it is tracking (it may have detected wrong)
				Eigen::Isometry3f gtPose = pipeline.simulation.contextualRLock()->getGTPose(dormant.id);
				std::pair<double,double> GTError = calculatePoseError(gtPose, candidate.pose);
				LOG(LTracking, LDebug, "    Best candidate has GT Error %fmm, %fdeg!\n", GTError.first, GTError.second);
			}

			if (acceptCandidate)
				dormantIt = pipeline.tracking.dormantTargets.erase(dormantIt);
			else
				dormantIt++;
		}
	}

	tpt2 = pclock::now();

	if (pipeline.params.marker.enabled && pipeline.frameNum.load() >= 0 && pipeline.frameNum.load() == track.lastTrackedFrame)
	{ // Find reasonable matches between last and current triangulations to start tracking as transient markers

		// NOTE: Passing both frames internal triangulations3D and frameRecord with stored markers3D
		// triangulations3D is only required if we care for samples to properly initialise covariance
		// frameRecords could be replaced by respective time and frame number, since markers3D is unused as well
		// But it also relies how they map to each other (all triangulated points are at the end of markers3D)

		std::shared_ptr<FrameRecord> lastFrame = pipeline.record.frames.getView()[pipeline.frameNum.load()];
		auto calibSuperset = pipeline.getCalibs(); // With calibs for both frames
		adoptTransientMarkers(track.transientMarkers, remainingPoints3D,
			track.triangulations3D, track.lastTriangulations3D,
			frame, lastFrame, calibSuperset, pipeline.params.marker);
		
		// Filter out new markers conflicting with markers detected last frame
		// (above function does not check if triangulations since got an ID assigned)
		// And, if minValidationFrames == 2, immediately assign IDs to new markers
		checkAndAdoptTransientMarkers();
	}

	tpt3 = pclock::now();

	det1 = pclock::now();

	// Cluster 2D points and calculate stats of each
	std::vector<std::vector<Cluster2D>> clusters2D(calibs.size());
	std::vector<std::vector<Cluster2DStats>> cluster2DStats(calibs.size());
	for (int c = 0; c < calibs.size(); c++)
	{ // 2D Point clustering
		clusters2D[c] = dbscanSubset<2,float,int>(*points2D[c], remainingPoints2D[c], clustering.blob2DCluster.maxDistance, clustering.blob2DCluster.minPoints);
		cluster2DStats[c].resize(clusters2D[c].size());
		for (int i = 0; i < clusters2D[c].size(); i++)
			cluster2DStats[c][i] = calculateClusterStats2D(clusters2D[c][i], *points2D[c]);

		LOG(LCluster, LDebug, "Camera %u: Clustered %d/%d relevant points into %d groups:", calibs[c].id, (int)remainingPoints2D[c].size(), (int)points2D[c]->size(), (int)clusters2D[c].size());
		for (int i = 0; i < clusters2D[c].size(); i++)
		{
			LOG(LCluster, LDebug, "    Cluster has %d 2D points, variance of %fx%fpx!", (int)clusters2D[c][i].size(),
				std::sqrt(cluster2DStats[c][i].covariance(0,0))*PixelFactor, std::sqrt(cluster2DStats[c][i].covariance(1,1))*PixelFactor);
		}
	}

	// Match those 2D clusters to potential 3D clusters using triangulation
	std::vector<Cluster2DTri3D> clusters2DTri = triangulateClusters2D(cluster2DStats, calibs, frame->cameras.size(), clustering);
	std::sort(clusters2DTri.begin(), clusters2DTri.end(), [](auto &a, auto &b){ return a.score > b.score; });

	// TODO: Track clusters in 3D (3/5)
	// NOTE: Keep in mind clusters2DTri.camClusters is currently indexed with subset of cameras (calibs)
	std::vector<Cluster3DStats> trackedClusters2DTri;
	trackedClusters2DTri.reserve(clusters2DTri.size());
	for (auto &clusterTri : clusters2DTri)
	{
		trackedClusters2DTri.emplace_back(clusterTri.score, clusterTri.center, Eigen::Matrix3f::Identity() * 0.02f);
	}

	if (trackTargets && !pipeline.tracking.asyncDetection && (!clusters2DTri.empty() || detect.search.allowSingleCamera) && !detect.suspendDetections)
	{
		// Select target, cluster, and detection method
		int opt, focusPoints, focusCamera;
		Eigen::Vector3f focusPos;
		std::vector<int> clusters;
		auto dormantIt = pipeline.tracking.dormantTargets.begin();
		for (; dormantIt != pipeline.tracking.dormantTargets.end(); dormantIt++)
		{ // FIFO queue of dormant targets, but targets may skip until conditions are good while retaining their positions
			bool singleCamera = clusters2DTri.empty();

			// Select cluster and focus camera to detect in
			focusPoints = 0;
			focusCamera = -1;
			if (singleCamera)
			{
				focusPos = Eigen::Vector3f::Constant(NAN);
				for (int c = 0; c < calibs.size(); c++)
					if (!clusters2D[c].empty() && (focusCamera < 0 || clusters2D[focusCamera].front().size() < clusters2D[c].front().size()))
						focusCamera = c;
				if (focusCamera < 0)
					continue;
				clusters.clear();
				clusters.resize(calibs.size(), -1);
				clusters[focusCamera] = 0;
				focusPoints = clusters2D[focusCamera].front().size();
			}
			else
			{
				focusPos = clusters2DTri.front().center;
				clusters = clusters2DTri.front().camClusters;
				// TODO: Track clusters in 3D (4/5) - would allow nearby points below cluster limit to be used here
				for (int c = 0; c < calibs.size(); c++)
				{
					int cIndex = clusters[c];
					if (cIndex >= 0 && focusPoints < clusters2D[c][cIndex].size())
					{
						focusPoints = clusters2D[c][cIndex].size();
						focusCamera = c;
					}
				}
			}

			TargetDetectionConfig config = dormantIt->target.detectionConfig;
			int &optCycle = dormantIt->detectionCycle;

			// Cycle through methods to use (per target)
			std::array<bool,2> options = {
				config.search2D && focusPoints >= detect.minObservations.focus,
				config.probe2D && !singleCamera // Needs valid focusPos
			};
			opt = -1;
			for (int i = 0; i < options.size(); i++, optCycle++)
			{
				if (!options[optCycle%options.size()]) continue;
				opt = optCycle%options.size();
				break;
			}
			optCycle = (optCycle+1)%4;
			if (opt == -1) continue;

			break;
		}

		if (dormantIt != pipeline.tracking.dormantTargets.end())
		{
			pipeline.tracking.dormantTargets.splice(pipeline.tracking.dormantTargets.end(), pipeline.tracking.dormantTargets, dormantIt);
			DormantTarget &dormant = pipeline.tracking.dormantTargets.back();
			TargetDetectionConfig config = dormant.target.detectionConfig;

			bool useProbe = opt == 1;

			LOG(LDetection2D, LDarn, opt == 1?
				"Probing for target %d (name %s) with %d markers!\n" :
				"Searching for target %d (name %s) with %d markers!\n",
				dormant.id, dormant.label.c_str(), (int)dormant.target.calib.markers.size());

			// Prepare selection of points
			std::vector<Cluster2D> detectionPoints2D(calibs.size());
			for (int c = 0; c < calibs.size(); c++)
			{
				int cIndex = clusters[c];
				if (cIndex < 0) continue;
				// TODO: Track clusters in 3D (5/5) - would allow nearby points below cluster limit to be used here
				detectionPoints2D[c] = clusters2D[c][cIndex];
			}

			if (detect.useAsyncDetection)
			{
				pipeline.tracking.asyncDetection = true;
				pipeline.tracking.asyncDetectionStop = {};
				pipeline.tracking.asyncDetectTargetID = dormant.id;
				threadPool.push([&pipeline](int, std::stop_token stopToken, std::shared_ptr<FrameRecord> frameRec,
					std::vector<CameraCalib> &calibs, std::vector<Cluster2D> &detectionPoints2D,
					bool useProbe, int focus, Eigen::Vector3f pos, int probeCount, DormantTarget dormant)
				{ // Working with copy of dormant tracker
					detectTargetAsync(stopToken, pipeline, frameRec, calibs, detectionPoints2D, 
						useProbe, focus, pos, probeCount, std::move(dormant));
					pipeline.tracking.asyncDetection = false;
				}, pipeline.tracking.asyncDetectionStop.get_token(), frame, calibs, std::move(detectionPoints2D),
					useProbe, focusCamera, focusPos, config.probeCount, dormant);
			}
			else
			{
				pipeline.tracking.syncDetectionStop = {};
				TimePoint_t start = sclock::now();
				auto match2D = ptr::make_value<TargetMatch2D>();
				if (useProbe)
				{ // Probe target against clusters points
					*match2D = probeTarget2D(pipeline.tracking.syncDetectionStop.get_token(),
						dormant.target.calib, calibs, points2D, properties, detectionPoints2D, focusPos,
						frame->cameras.size(), config.probeCount, pipeline.params.detect, pipeline.params.track, dormant.target.data);
				}
				else
				{ // Detect target first in focusCameras 2D points, and then match with others
					*match2D = searchTarget2D(pipeline.tracking.syncDetectionStop.get_token(),
						dormant.target.calib, calibs, points2D, properties, detectionPoints2D,
						focusCamera, frame->cameras.size(), pipeline.params.detect, pipeline.params.track, dormant.target.data);
				}
				float procTimeMS = dtMS(start, sclock::now());
				if (match2D->error.samples < pipeline.params.detect.minObservations.total
					|| match2D->error.mean > (useProbe? pipeline.params.detect.probe.errorMax : pipeline.params.detect.search.errorMax))
				{
					TrackerRecord record{ dormant.id, useProbe? TrackingResult::PROBED_2D : TrackingResult::SEARCHED_2D, procTimeMS };
					recordTargetProbe(record, std::move(match2D));
					enterTrackerRecord(frame, std::move(record));
				}
				else
				{
					LOG(LDetection2D, LInfo, useProbe?
					"    Detected target using probe in frame %" PRIu64 " (now %" PRId64 ") with %d 2D points and %fpx mean error!\n" :
					"    Detected target using search in frame %" PRIu64 " (now %" PRId64 ") with %d 2D points and %fpx mean error!\n",
						frame->num, pipeline.frameNum.load(), match2D->error.samples, match2D->error.mean*PixelFactor);

					// Create tracked target
					TrackedTarget tracker(std::move(dormant), match2D->pose, frame->time, frame->num, pipeline.params.track);

					// Create tracker record
					TrackerRecord record(tracker.id, useProbe? TrackingResult::DETECTED_P2D : TrackingResult::DETECTED_S2D, procTimeMS);
					record.match2D = std::move(match2D);
					recordTargetTracking(record, tracker);

					// Shortcut to output tracking results
					SignalTrackerDetected(tracker.id);
					SignalTrackerTracked(*frame, record, tracker.filter, tracker.inertial);

					enterTrackerRecord(frame, std::move(record));

					pipeline.tracking.trackedTargets.push_back(std::move(tracker));
					pipeline.tracking.dormantTargets.pop_back();
				}

				// Async Detection writes to frame->trackers while UI is reading, meaning it has to be thread-safe (3/5)
				// Ensure that after any 3D detections we still have space allocated for a potential async detection entry 
				frame->trackers.reserve(frame->trackers.capacity() + 1);
			}
		}
	}

	det2 = pclock::now();

	if (trackTargets)
	{ // Move lost trackedTargets to dormantTargets
		// This is intended to prevent loosing and re-detecting a target in the same frame
		// That would overwrite the lost result making it harder to debug and hiding issues
		// We're also relying on frame->trackers to be thread-safe, and appending is, but overwriting is not
		// Async Detection writes to frame->trackers while UI is reading, meaning it has to be thread-safe (4/5)
		for (auto tracker = track.trackedTargets.begin(); tracker != track.trackedTargets.end();)
		{
			if (tracker->result.hasFlag(TrackingResult::REMOVED))
			{
				// TODO: Add seeded re-detection for targets with inertial units (1/3)
				// if (tracker->inertial)
				{ // Keep targets with inertial unit, but inform to start seeded re-detection
					tracker->InterruptTracking();
				}
				// else
				{ // Move to dormant targets to queue for full unseeded re-detection
					track.dormantTargets.emplace_back(std::move(*tracker));
					tracker = track.trackedTargets.erase(tracker);
					continue;
				}
			}
			tracker++;
		}
	}

	track.lastTrackedFrame = frame->num;

	// Record single-marker and auxiliary tracking artifacts
	frame->cluster2DTri = std::move(trackedClusters2DTri);
	frame->clusterTri3D = std::move(trackedClustersTri3D);
	frame->dtMarkerTrack = dtS(tpt0, tpt1) + dtS(tpt2, tpt3);
	frame->dtTriangulation = dtS(tri0, tri3);
	frame->dtMarkerCluster = dtS(tri3, tri4);
	for (int c = 0; c < calibs.size(); c++)
	{
		int cc = calibs[c].index;
		frame->cameras[cc].clusters2D = std::move(cluster2DStats[c]);
		frame->remainingPoints2D[cc] = std::move(remainingPoints2D[c]);
	}

	{ // Log timing
		float frameTime = dtMS(start, pclock::now());
		static float accumFrameTime = 0.0f;
		static OptFrameNum lastFrame = -1, frameCount = 0;
		if (frame->num < lastFrame)
		{
			accumFrameTime = 0;
			frameCount = 0;
		}
		lastFrame = frame->num;
		accumFrameTime += frameTime;
		frameCount++;
		LOG(LPipeline, LDebug, "Tracking took %.3fms - average after %" PRId64 " cycles %f\n", frameTime, frameCount, accumFrameTime/frameCount);
		LOG(LPipeline, LDebug, "Targets %.3fms; Markers %.3fms; Points %f ms; Target Detection 3D %.3fms; Target Detection 2D %.3fms\n",
			dtMS(trk0, trk1), dtMS(tpt0, tpt1), dtMS(tri0, tri4), dtMS(det0, det1), dtMS(det1, det2));
		LOG(LPipeline, LDebug, "Points split up: Triangulation %.3fms; Resolution %.3fms; Refinement %.3fms; Clustering %.3fms;\n",
			dtMS(tri0, tri1), dtMS(tri1, tri2), dtMS(tri2, tri3), dtMS(tri3, tri4));
	}
}

// ----------------------------------------------------------------------------
// Manage active trackers
// ----------------------------------------------------------------------------

void RemoveTrackedTarget(PipelineState &pipeline, int ID)
{
	// assert(unique_lock(processingMutex));

	auto tracked = std::find_if(pipeline.tracking.trackedTargets.begin(), pipeline.tracking.trackedTargets.end(), [&ID](const auto &tracker){ return tracker.id == ID; });
	if (tracked != pipeline.tracking.trackedTargets.end())
		pipeline.tracking.trackedTargets.erase(tracked);
	auto dormant = std::find_if(pipeline.tracking.dormantTargets.begin(), pipeline.tracking.dormantTargets.end(), [&ID](const auto &tracker){ return tracker.id == ID; });
	if (dormant != pipeline.tracking.dormantTargets.end())
		pipeline.tracking.dormantTargets.erase(dormant);
}

void SetTrackedTarget(PipelineState &pipeline, int ID, std::string label, TargetCalibration3D calib, TargetDetectionConfig detectionConfig)
{
	// assert(unique_lock(processingMutex));

	for (auto &tracker : pipeline.tracking.trackedTargets)
	{
		if (tracker.id != ID) continue;
		tracker.label = label;
		tracker.target.calib = calib;
		tracker.target.detectionConfig = detectionConfig;
		return;
	}
	for (auto &tracker : pipeline.tracking.dormantTargets)
	{
		if (tracker.id != ID) continue;
		tracker.label = label;
		tracker.target.calib = calib;
		tracker.target.detectionConfig = detectionConfig;
		return;
	}
	pipeline.tracking.dormantTargets.emplace_back(ID, label, TrackerTarget(std::move(calib), detectionConfig));
}

void RemoveTrackedMarker(PipelineState &pipeline, int ID)
{
	// assert(unique_lock(processingMutex));

	auto tracked = std::find_if(pipeline.tracking.inertialMarkers.begin(), pipeline.tracking.inertialMarkers.end(), [&ID](const auto &tracker){ return tracker.id == ID; });
	if (tracked != pipeline.tracking.inertialMarkers.end())
		pipeline.tracking.inertialMarkers.erase(tracked);
}

void SetTrackedMarker(PipelineState &pipeline, int ID, std::string label, float size)
{
	// assert(unique_lock(processingMutex));

	for (auto &tracker : pipeline.tracking.inertialMarkers)
	{
		if (tracker.id != ID) continue;
		tracker.label = label;
		tracker.marker.size = size;
		return;
	}
	pipeline.tracking.inertialMarkers.emplace_back(ID, label, TrackerMarker(size));
}

void RemoveVirtualTracker(PipelineState &pipeline, int ID)
{
	// assert(unique_lock(processingMutex));

	auto virtTrk = std::find_if(pipeline.tracking.virtualTrackers.begin(), pipeline.tracking.virtualTrackers.end(), [&ID](const auto &tracker){ return tracker.id == ID; });
	if (virtTrk != pipeline.tracking.virtualTrackers.end())
		pipeline.tracking.virtualTrackers.erase(virtTrk);
}

void SetVirtualTracker(PipelineState &pipeline, int ID, std::string label, TrackerVirtualConfig config)
{
	// assert(unique_lock(processingMutex));

	for (auto &tracker : pipeline.tracking.virtualTrackers)
	{
		if (tracker.id != ID) continue;
		tracker.label = label;
		config.offsetPos.swap(tracker.virt.config.offsetPos);
		config.offsetRot.swap(tracker.virt.config.offsetRot);
		tracker.virt.config = std::move(config);
		tracker.virt.alignmentDirty = true;
		return;
	}
	pipeline.tracking.virtualTrackers.emplace_back(ID, label, config);
}

bool AssociateIMU(PipelineState &pipeline, std::shared_ptr<IMU> &imu, int trackerID, IMUCalib calib)
{
	// assert(unique_lock(processingMutex));

	OrphanIMU(pipeline, imu);
	for (auto &tracker : pipeline.tracking.trackedTargets)
	{
		if (tracker.id != trackerID) continue;
		tracker.inertial = TrackerInertial(imu, calib); // new shared_ptr
		tracker.filter.lastIMUSample = -1;
		std::erase_if(pipeline.tracking.orphanedIMUs, [&](const auto &t){ return t.inertial.imu == imu; });
		return true;
	}
	for (auto &tracker : pipeline.tracking.dormantTargets)
	{
		if (tracker.id != trackerID) continue;
		tracker.inertial = TrackerInertial(imu, calib); // new shared_ptr
		std::erase_if(pipeline.tracking.orphanedIMUs, [&](const auto &t){ return t.inertial.imu == imu; });
		return true;
	}
	for (auto &tracker : pipeline.tracking.inertialMarkers)
	{
		if (tracker.id != trackerID) continue;
		tracker.inertial = TrackerInertial(imu, calib); // new shared_ptr
		tracker.filter.lastIMUSample = -1;
		std::erase_if(pipeline.tracking.orphanedIMUs, [&](const auto &t){ return t.inertial.imu == imu; });
		return true;
	}
	// Ensure it's orphaned
	if (std::find_if(pipeline.tracking.orphanedIMUs.begin(), pipeline.tracking.orphanedIMUs.end(),
		[&](const auto &t){ return t.inertial.imu == imu; }) == pipeline.tracking.orphanedIMUs.end())
		pipeline.tracking.orphanedIMUs.emplace_back(imu, pipeline.params.track);
	return false;
}

void DisassociateIMU(PipelineState &pipeline, int trackerID)
{
	// assert(unique_lock(processingMutex));

	std::shared_ptr<IMU> imu = nullptr;
	for (auto &tracker : pipeline.tracking.trackedTargets)
	{
		if (tracker.id != trackerID) continue;
		imu = std::move(tracker.inertial.imu);
		tracker.inertial = {};
		tracker.filter.lastIMUSample = -1;
		break;
	}
	for (auto &tracker : pipeline.tracking.dormantTargets)
	{
		if (tracker.id != trackerID) continue;
		imu = std::move(tracker.inertial.imu);
		tracker.inertial = {};
		break;
	}
	for (auto &tracker : pipeline.tracking.inertialMarkers)
	{
		if (tracker.id != trackerID) continue;
		imu = std::move(tracker.inertial.imu);
		tracker.inertial = {};
		tracker.filter.lastIMUSample = -1;
		break;
	}
	if (imu)
	{
		// Ensure it's orphaned
		if (std::find_if(pipeline.tracking.orphanedIMUs.begin(), pipeline.tracking.orphanedIMUs.end(),
			[&](const auto &t){ return t.inertial.imu == imu; }) == pipeline.tracking.orphanedIMUs.end())
			pipeline.tracking.orphanedIMUs.emplace_back(imu, pipeline.params.track);
	}
}

void OrphanIMU(PipelineState &pipeline, std::shared_ptr<IMU> &imu)
{
	// assert(unique_lock(processingMutex));

	// Disconnect
	for (auto &tracker : pipeline.tracking.trackedTargets)
		if (tracker.inertial.imu == imu) tracker.inertial = {};
	for (auto &tracker : pipeline.tracking.dormantTargets)
		if (tracker.inertial.imu == imu) tracker.inertial = {};
	for (auto &tracker : pipeline.tracking.inertialMarkers)
		if (tracker.inertial.imu == imu) tracker.inertial = {};

	// Ensure it's orphaned
	if (std::find_if(pipeline.tracking.orphanedIMUs.begin(), pipeline.tracking.orphanedIMUs.end(),
		[&](const auto &t){ return t.inertial.imu == imu; }) == pipeline.tracking.orphanedIMUs.end())
		pipeline.tracking.orphanedIMUs.emplace_back(imu, pipeline.params.track);
}