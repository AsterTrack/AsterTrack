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

//#define LOG_MAX_LEVEL LTrace

#include "tracking/tracking.hpp"
#include "tracking/detail/kalman.hpp"
#include "point/triangulation.hpp"

#include "signals.hpp"

#include "util/log.hpp"
#include "util/matching.hpp"
#include "util/debugging.hpp"

#include "flexkalman/FlexibleKalmanFilter.h"
#include "flexkalman/FlexibleUnscentedCorrect.h"
#include "flexkalman/FlexibleKalmanCorrect.h"

#include "unsupported/Eigen/NonLinearOptimization"

TrackingResult simulateTrackTarget(TrackerFilter &filter, TrackerTarget &target, TrackerObservation &obs,
	const std::vector<CameraCalib> &calibs, const std::vector<std::vector<Eigen::Vector2f> const *> &points2D,
	const TrackerRecord &record, TimePoint_t time, FrameNum frame, const TargetTrackingParameters &params)
{
	TrackerFilter::Model model(params.filter.dampeningPos, params.filter.dampeningRot, params.filter.noisePos, params.filter.noiseRot);

	double timestep = dtS(filter.time, time);
	if (timestep > 0.00001)
	{ // Predict new state if not done already using IMU samples
		flexkalman::predict(filter.state, model, timestep);
		filter.time = time;
		obs.ext.extrapolated = filter.state.getIsometry().cast<float>();
	}
	obs.ext.predicted = filter.state.getIsometry().cast<float>();
	obs.ext.predictedCov = filter.state.errorCovariance().topLeftCorner<6,6>().cast<CovStorageScalar>();

	if (!record.result.isTracked()) return record.result;
	if (!record.match2D) return record.result;
	TargetMatch2D &match2D = *record.match2D;
	obs.pose.observed = match2D.pose;
	auto obsCov = match2D.covariance;
	if (params.filter.pose.useSyntheticCov)
		obsCov = params.filter.getSyntheticCovariance<float>() * params.filter.trackSigma*params.filter.trackSigma;
	obs.pose.observedCov = obsCov.cast<CovStorageScalar>();

	int pointCount = match2D.count();
	bool trackSparse = pointCount > 0 && pointCount <= params.filter.point.obsLimit;
	TrackingResult trackResult = trackSparse? TrackingResult::TRACKED_SPARSE : TrackingResult::TRACKED_POSE;
	if (trackSparse)
	{
		LOG(LTrackingFilter, LDarn, "Using Point Filter Update with %d points!", match2D.error.samples);

		TargetReprojectionError<double, OptUndistorted> errorTerm(calibs);
		errorTerm.setData(points2D, match2D, target.calib);

		TargetMatchMeasurement measurement(errorTerm, params.filter.point.stdDev*params.filter.point.stdDev);
		measurement.useNumerical(params.filter.point.useNumericJac, params.filter.point.jacobianEpsilon);

		bool success = true;
		flexkalman::SigmaPointParameters sigmaParams(params.filter.sigmaAlpha, params.filter.sigmaBeta, params.filter.sigmaKappa);
		if (params.filter.point.separateCorrections)
		{
			for (int i = 0; i < errorTerm.m_observedPoints.size(); i++)
			{
				measurement.setSample(i);
				if (params.filter.point.useUnscented)
					success &= flexkalman::correctUnscented(filter.state, measurement, true, sigmaParams);
				else success &= flexkalman::correctExtended(filter.state, model, measurement, true);
			}
			measurement.setSample(-1);
		}
		else
		{
			if (params.filter.point.useUnscented)
				success = flexkalman::correctUnscented(filter.state, measurement, true, sigmaParams);
			else success = flexkalman::correctExtended(filter.state, model, measurement, true);
		}
		Eigen::VectorXd error(errorTerm.m_observedPoints.size()*2);
		errorTerm.calculatePointErrors(filter.state.getIsometry(), error);
		auto residual = measurement.getResidual(filter.state);
		LOG(LTrackingFilter, LDarn, "    Remaining residual %fpx, error %fpx!", residual.cwiseAbs().mean()*PixelFactor, error.cwiseAbs().mean()*PixelFactor);
		if (!success)
		{ // TODO: Actually reset
			LOG(LTrackingFilter, LWarn, "Failed to correct pose using sparse filter! Reset!");
			trackResult.setFlag(TrackingResult::FILTER_FAILED);
		}
	}
	else
	{
		LOG(LTrackingFilter, LDebug, "Using Pose Filter Update with %d points!", match2D.error.samples);
		AbsolutePoseMeasurement measurement(
			obs.pose.observed.translation().cast<double>(),
			Eigen::Quaterniond(obs.pose.observed.rotation().cast<double>()),
			obsCov.cast<double>()
		);
		flexkalman::SigmaPointParameters sigmaParams(params.filter.sigmaAlpha, params.filter.sigmaBeta, params.filter.sigmaKappa);
		bool success = flexkalman::correctUnscented(filter.state, measurement, true, sigmaParams);
		if (!success)
		{ // TODO: Actually reset
			LOG(LTrackingFilter, LWarn, "Failed to correct pose using pose filter! Reset!");
			trackResult.setFlag(TrackingResult::FILTER_FAILED);
		}
	}
	filter.lastObservation = time;
	filter.lastObsFrame = frame;

	obs.pose.filtered = filter.state.getIsometry().cast<float>();
	obs.pose.filteredCov = filter.state.errorCovariance().topLeftCorner<6,6>().cast<CovStorageScalar>();
	obs.time = time;

	return trackResult;
}

TrackingResult trackTarget(TrackerFilter &filter, TrackerTarget &target, TrackerObservation &obs, TargetMatch2D &match2D,
	std::vector<std::vector<int>> &conflictedMatches2D,
	const std::vector<CameraCalib> &calibs,
	const std::vector<std::vector<Eigen::Vector2f> const *> &points2D,
	const std::vector<std::vector<BlobProperty> const *> &properties,
	const std::vector<std::vector<int>> &relevantPoints2D,
	TimePoint_t time, FrameNum frame, int cameraCount, const TargetTrackingParameters &params)
{
	TrackerFilter::Model model(params.filter.dampeningPos, params.filter.dampeningRot, params.filter.noisePos, params.filter.noiseRot);

	float timestep = dtS(filter.time, time);
	if (timestep > 0.00001)
	{ // Predict new state if not done already using IMU samples
		if (timestep > 0.05) LOG(LTracking, LWarn, "Timestep for target was %.1fms", timestep*1000.0f);
		flexkalman::predict(filter.state, model, timestep);
		filter.time = time;
		obs.ext.extrapolated = filter.state.getIsometry().cast<float>();
	}
	obs.ext.predicted = filter.state.getIsometry().cast<float>();
	obs.ext.predictedCov = filter.state.errorCovariance().topLeftCorner<6,6>().cast<CovStorageScalar>();
#if !defined(NDEBUG)
	if (conditionCovariance(obs.ext.predictedCov, (CovStorageScalar)0))
		LOG(LTrackingFilter, LDarn, "Filter prediction covariance was not positive semi-definite!");
#endif

	// Match target with points and optimise pose
	trackTarget2D(params, target.calib,
		obs.ext.predicted.cast<float>(), obs.ext.predictedCov.cast<float>(),
		calibs, cameraCount, points2D, properties, relevantPoints2D,
		conflictedMatches2D, match2D, target.data);
	int pointCount = match2D.count();
	if (pointCount != match2D.error.samples)
	{
		LOG(LTracking, LDarn, "Target Match has %d / %d points with %fpx mean error!",
			pointCount, match2D.error.samples, match2D.error.mean*PixelFactor);
	}
	if (pointCount < params.quality.minTotalObs || match2D.error.mean > params.quality.maxTotalError)
		return TrackingResult::NO_TRACK;
	LOG(LTracking, LDebug, "    Pixel Error after 2D target track: %fpx mean over %d points\n",
		match2D.error.mean*PixelFactor, match2D.error.samples);
	obs.pose.observed = match2D.pose;
	auto obsCov = match2D.covariance;
	if (params.filter.pose.useSyntheticCov)
		obsCov = params.filter.getSyntheticCovariance<float>() * params.filter.trackSigma*params.filter.trackSigma;
	obs.pose.observedCov = obsCov.cast<CovStorageScalar>();

	// Update state

	bool trackSparse = pointCount <= params.filter.point.obsLimit;
	TrackingResult trackResult = trackSparse? TrackingResult::TRACKED_SPARSE : TrackingResult::TRACKED_POSE;
	if (trackSparse)
	{
		LOG(LTrackingFilter, LDarn, "Using Point Filter Update with %d points!",
			match2D.error.samples);

		TargetReprojectionError<double, OptUndistorted> errorTerm(calibs);
		errorTerm.setData(points2D, match2D, target.calib);

		TargetMatchMeasurement measurement(errorTerm, params.filter.point.stdDev*params.filter.point.stdDev);
		measurement.useNumerical(params.filter.point.useNumericJac, params.filter.point.jacobianEpsilon);

		bool success = true;
		flexkalman::SigmaPointParameters sigmaParams(params.filter.sigmaAlpha, params.filter.sigmaBeta, params.filter.sigmaKappa);
		if (params.filter.point.separateCorrections)
		{
			for (int i = 0; i < errorTerm.m_observedPoints.size(); i++)
			{
				measurement.setSample(i);
				if (params.filter.point.useUnscented)
					success &= flexkalman::correctUnscented(filter.state, measurement, true, sigmaParams);
				else success &= flexkalman::correctExtended(filter.state, model, measurement, true);
			}
			measurement.setSample(-1);
		}
		else
		{
			if (params.filter.point.useUnscented)
				success = flexkalman::correctUnscented(filter.state, measurement, true, sigmaParams);
			else success = flexkalman::correctExtended(filter.state, model, measurement, true);
		}
		Eigen::VectorXd error(errorTerm.m_observedPoints.size()*2);
		errorTerm.calculatePointErrors(filter.state.getIsometry(), error);
		auto residual = measurement.getResidual(filter.state);
		LOG(LTrackingFilter, LDarn, "    Remaining residual %fpx, error %fpx!", residual.cwiseAbs().mean()*PixelFactor, error.cwiseAbs().mean()*PixelFactor);
		if (!success)
		{ // TODO: Actually reset
			LOG(LTrackingFilter, LWarn, "Failed to correct pose using sparse filter! Reset!");
			trackResult.setFlag(TrackingResult::FILTER_FAILED);
		}
	}
	else
	{
		LOG(LTrackingFilter, LDebug, "Using Pose Filter Update with %d points!", match2D.error.samples);
		AbsolutePoseMeasurement measurement(
			obs.pose.observed.translation().cast<double>(),
			Eigen::Quaterniond(obs.pose.observed.rotation().cast<double>()),
			obsCov.cast<double>()
		);
		flexkalman::SigmaPointParameters sigmaParams(params.filter.sigmaAlpha, params.filter.sigmaBeta, params.filter.sigmaKappa);
		bool success = flexkalman::correctUnscented(filter.state, measurement, true, sigmaParams);
		if (!success)
		{ // TODO: Actually reset
			LOG(LTrackingFilter, LWarn, "Failed to correct pose using pose filter! Reset!");
			trackResult.setFlag(TrackingResult::FILTER_FAILED);
		}
	}
	filter.lastObservation = time;
	filter.lastObsFrame = frame;

	obs.pose.filtered = filter.state.getIsometry().cast<float>();
	obs.pose.filteredCov = filter.state.errorCovariance().topLeftCorner<6,6>().cast<CovStorageScalar>();
	obs.time = time;
#if !defined(NDEBUG)
	if (conditionCovariance(obs.pose.filteredCov, (CovStorageScalar)0))
		LOG(LTrackingFilter, LDarn, "Filter covariance after correction was not positive semi-definite!");
#endif

	return trackResult;
}

void trackMarker(std::list<TransientMarker> &markers,
	std::vector<std::vector<int>> &matches2D,
	std::vector<std::vector<int>> &conflictedMatches2D,
	std::vector<MarkerSearchRecord> &markerSearch,
	const std::vector<CameraCalib> &calibs,
	const std::vector<std::vector<Eigen::Vector2f> const *> &points2D,
	const std::vector<std::vector<BlobProperty> const *> &properties,
	const std::vector<std::vector<int>> &relevantPoints2D,
	TimePoint_t time, FrameNum frame, int cameraCount, const MarkerTrackingParameters &params)
{
	MarkerFilter::Model model(params.filter.dampeningPos, params.filter.noisePos);

	matches2D.resize(calibs.size());
	for (int c = 0; c < calibs.size(); c++)
		matches2D[c].clear();

	markerSearch.clear();
	markerSearch.reserve(markers.size());

	// Maintain allocation of match candidates for every camera and marker
	typedef MatchCandidates<int, MatchCandidate<float>, 2> PointCandidates;
	thread_local std::vector<std::vector<PointCandidates>> matchCandidates;
	preallocConservative<true>(matchCandidates, calibs.size());
	for (int c = 0; c < calibs.size(); c++)
		matchCandidates[c].resize(markers.size());

	LOG(LTracking, LTrace, "Tracking %d transient markers!", (int)markers.size());

	float findRadiusSq = params.find.radius*params.find.radius;
	float findIncludeRadiusSq = findRadiusSq*params.find.match.primAdvantage*params.find.match.primAdvantage;
	float fitRadiusSq = params.fit.radius*params.fit.radius;
	float fitIncludeRadiusSq = fitRadiusSq*params.fit.match.primAdvantage*params.fit.match.primAdvantage;

	auto collectMatchCandidates = [&](PointCandidates &matches, int c, Eigen::Vector2f proj, float projSizeSq, float radiusSq)
	{
		auto &camPoints = *points2D[c];
		auto &camProps = *properties[c];

		MatchCandidate<float> matchCand = {};
		int matchCnt = 0;
		for (int p : relevantPoints2D[c])
		{
			float distSq = (camPoints[p] - proj).squaredNorm();
			float blobSizeSq = camProps[p].size * camProps[p].size;
			// TODO: Compare blobSizeSq to projSizeSq
			matchCand.value = std::max(0.0f, distSq - blobSizeSq) * calibs[c].resFactor * calibs[c].resFactor;
			if (matchCand.value > radiusSq) continue;
			matchCand.index = p;
			matchCnt++;
			recordMatchCandidate(matches, matchCand);
		}
		return matchCnt;
	};

	std::vector<int> camMatchCnt(calibs.size(), 0);
	int m = -1;
	for (TransientMarker &marker : markers)
	{
		m++;

		double timestep = dtS(marker.filter.time, time);
		if (timestep > 0.00001)
		{  // Predict new state if not done already
			if (timestep > 0.05) LOG(LTracking, LWarn, "Timestep for marker was %.1fms", timestep*1000.0f);
			flexkalman::predict(marker.filter.state, model, timestep);
			marker.filter.time = time;
		}

		Eigen::Vector3f predPos = marker.filter.state.position().cast<float>();
		Eigen::Matrix3f predCov = marker.filter.state.errorCovariance().topLeftCorner<3,3>().cast<float>();
		// Record as search, whether tracked, dropped or still searching
		markerSearch.emplace_back(marker.id, predPos, predCov.cast<CovStorageScalar>(), true);

		for (int c = 0; c < calibs.size(); c++)
		{
			if (calibs[c].invalid()) continue;
			Eigen::Vector2f proj = projectPoint2D(calibs[c].camera, predPos);
			float size = calculate2DSizeSimple(calibs[c], predPos, marker.marker.size);

			auto &matches = matchCandidates[c][m];
			int matchCnt = collectMatchCandidates(matches, c, proj, size*size, findIncludeRadiusSq);
			if (matchCnt > 0)
			{
				camMatchCnt[c]++;

				auto &pri = matches.matches[0], &sec = matches.matches[1];
				LOG(LTracking, LTrace, "      Marker %d Cam %d has %d potential matches, best %d with %.2fpx and %d with %.2fpx", marker.id, c, matchCnt,
					pri.index, pri.index < 0? 0 : std::sqrt(pri.getValue())*PixelFactor,
					sec.index, sec.index < 0? 0 : std::sqrt(sec.getValue())*PixelFactor);
			}
		}
	}

	// Resolve match candidates tentatively
	for (int c = 0; c < calibs.size(); c++)
	{
		if (calibs[c].invalid()) continue;
		int numMatches = resolveMatchCandidates(matchCandidates[c], points2D[c]->size(), params.find.match.squared());
		LOG(LTracking, LTrace, "    %d / %d markers had initial matches in camera %d, resolved to %d potential matches!\n", camMatchCnt[c], (int)markers.size(), c, numMatches);
		camMatchCnt[c] = 0;
	}

	TriangulatedPoint tri;
	m = -1;
	for (TransientMarker &marker : markers)
	{
		m++;

		// Collect probable tri samples
		tri.samples.clear();
		for (int c = 0; c < calibs.size(); c++)
		{
			if (calibs[c].invalid()) continue;
			auto &match = matchCandidates[c][m].matches.front();
			if (!match.valid()) continue;
			if (match.getValue() > findRadiusSq) continue;
			tri.samples.emplace_back(c, match.index);
		}

		if (tri.samples.size() <= 1)
		{ // Reduce error just to realistically compete with others matches
			for (int c = 0; c < calibs.size(); c++)
			{
				auto &match = matchCandidates[c][m].matches.front();
				if (match.index >= 0) match.value *= 0.8f * 0.8f;
			}
		}
		else
		{ // Reevaluate all existing candidates
			Eigen::Vector3f newPos = refineTriangulation<float>(points2D, calibs, tri);
			for (int c = 0; c < calibs.size(); c++)
			{ // Reevaluate
				if (calibs[c].invalid()) continue;

				// Start matching from scratch
				auto &matches = matchCandidates[c][m];
				matches.matches = {};

				Eigen::Vector2f proj = projectPoint2D(calibs[c].camera, newPos);
				float size = calculate2DSizeSimple(calibs[c], newPos, marker.marker.size);

				int matchCnt = collectMatchCandidates(matches, c, proj, size*size, fitIncludeRadiusSq);
				if (matchCnt > 0)
					camMatchCnt[c]++;
			}
		}
	}

	// Resolve match candidates finally
	for (int c = 0; c < calibs.size(); c++)
	{
		if (calibs[c].invalid()) continue;
		int numMatches = resolveMatchCandidates(matchCandidates[c], points2D[c]->size(), params.fit.match.squared());
		LOG(LTracking, LTrace, "    %d / %d markers had fitting matches in camera %d, resolved to %d final matches!\n", camMatchCnt[c], (int)markers.size(), c, numMatches);
	}

	flexkalman::SigmaPointParameters sigmaParams(params.filter.sigmaAlpha, params.filter.sigmaBeta, params.filter.sigmaKappa);
	m = -1;
	for (TransientMarker &marker : markers)
	{
		m++;

		// Collect fitting tri samples
		int uncertainSamples = 0;
		tri.samples.clear();
		for (int c = 0; c < calibs.size(); c++)
		{
			if (calibs[c].invalid()) continue;
			auto &pri = matchCandidates[c][m].matches[0], &sec = matchCandidates[c][m].matches[1];
			if (pri.index < 0) continue;
			if (pri.getValue() > fitRadiusSq)
			{
				LOG(LTracking, LTrace, "      Marker %d Cam %d is ignoring match to %d after all, %.2fpx outside final match radius", marker.id, c,
					pri.index, std::sqrt(pri.getValue())*PixelFactor);
				continue;
			}
			if (pri.invalid)
			{
				if (c < conflictedMatches2D.size())
					conflictedMatches2D[c].emplace_back(pri.index); // This can handle duplicates

				// TODO: Even if conflicting, a merged blob may still provide some constraint on marker
				// Use as very uncertain TriangulationObservationMeasurement, especially if it would otherwise have few?

				LOG(LTracking, LTrace, "      Marker %d Cam %d has reevaluated matches, best %d with %.2fpx and %d with %.2fpx, conflicting!", marker.id, c,
					pri.index, pri.index < 0? 0 : std::sqrt(pri.getValue())*PixelFactor,
					sec.index, sec.index < 0? 0 : std::sqrt(sec.getValue())*PixelFactor);
				continue;
			}
			// TODO: Check advantage again to find uncertain samples?
			//uncertainSamples++;
			tri.samples.emplace_back(c, pri.index);

			LOG(LTracking, LTrace, "      Marker %d Cam %d has reevaluated matches, best %d with %.2fpx and %d with %.2fpx, accepting %d!", marker.id, c,
				pri.index, pri.index < 0? 0 : std::sqrt(pri.getValue())*PixelFactor,
				sec.index, sec.index < 0? 0 : std::sqrt(sec.getValue())*PixelFactor,
				pri.index);
		}
		if (tri.samples.size() < params.minObservations)
		{
			LOG(LTracking, LDarn, "      Marker %d lost tracking entirely!", marker.id);
			marker.result = TrackingResult::NO_TRACK;
			marker.uncertain = 0;
			marker.error2D = 0;
			marker.samples.clear();
			// Mark search as unsuccessful
			markerSearch[m].found = false;
			Breakpoint(3);
			continue;
		}

		for (auto &sample : tri.samples)
			matches2D[sample.camera].emplace_back(sample.blob);

		// Update state
		if (tri.samples.size() <= params.filter.obsLimit)
		{ // Use 2D observations and rely on kalman to determine filtered posistion
			LOG(LTracking, LTrace, "      Marker %d retained tracking with jump from %d to %d markers, using 2D filter update!", marker.id, (int)marker.samples.size(), (int)tri.samples.size());
			auto measurement = TriangulationObservationMeasurement(
				points2D, calibs, tri, params.filter.stdDevObs*params.filter.stdDevObs);
			if (!flexkalman::correctUnscented(marker.filter.state, measurement, true, sigmaParams))
			{
				LOG(LTrackingFilter, LWarn, "Failed to correct marker filter with %d observed samples! Reset!", (int)tri.samples.size());
				marker.result.setFlag(TrackingResult::FILTER_FAILED);
			}
			tri.pos = marker.filter.state.position().cast<float>();
		}
		else
		{ // Refine properly and use 3D position to update kalman filter
			auto measurement = AbsolutePositionMeasurement(
				refineTriangulationIterative<float>(points2D, calibs, tri).cast<double>(),
				Eigen::Vector3d::Constant(params.filter.stdDevPos*params.filter.stdDevPos));
			if (!flexkalman::correctUnscented(marker.filter.state, measurement, true, sigmaParams))
			{
				LOG(LTrackingFilter, LWarn, "Failed to correct marker filter with pose from %d samples! Reset!", (int)tri.samples.size());
				marker.result.setFlag(TrackingResult::FILTER_FAILED);
			}
			LOG(LTracking, LTrace, "      Marker %d retained tracking with jump from %d to %d markers, correcting prediction with 3D pos!", marker.id, (int)marker.samples.size(), (int)tri.samples.size());
		}

		marker.error2D = getTriReprojectionRMSE<float>(points2D, calibs, tri);
		marker.result = TrackingResult::TRACKED_MARKER;
		marker.uncertain = uncertainSamples;
		marker.filter.lastObsTime = time;
		marker.filter.lastObsFrame = frame;
		marker.filter.time = time;
		marker.samples.clear();
		marker.samples.reserve(tri.samples.size());
		for (auto &sample : tri.samples)
			marker.samples.emplace_back(calibs[sample.camera].index, sample.blob);
	}
}

void adoptTransientMarkers(
	std::list<TransientMarker> &transientMarkers,
	const std::vector<int> &remainingPoints3D,
	const std::vector<TriangulatedPoint> &triangulations,
	const std::vector<TriangulatedPoint> &preTriangulations,
	const std::shared_ptr<FrameRecord> &frame, const std::shared_ptr<FrameRecord> &preFrame,
	const std::vector<CameraCalib> &calibs, const MarkerTrackingParameters &params)
{
	// Could rephrase as a function of speed and delta time
	float radiusSq = params.detect.maxMovement*params.detect.maxMovement;

	typedef MatchCandidates<int, MatchCandidate<>, 2> TriCandidates;
	std::vector<TriCandidates> matchCandidates;
	for (int p : remainingPoints3D)
	{
		if (p < transientMarkers.size()) continue;
		const TriangulatedPoint &tri = triangulations[p - transientMarkers.size()];

		TriCandidates candidates = { (int)(p - transientMarkers.size()) };
		MatchCandidate<> matchCand = {};
		for (int tt = 0; tt < preTriangulations.size(); tt++)
		{ // Compare current triangulation (in markers3D) to past triangulations
			const TriangulatedPoint &preTri = preTriangulations[tt];
			float distSq = (tri.pos - preTri.pos).squaredNorm();
			if (distSq > radiusSq) continue;
			float sizePenalty = tri.size > preTri.size? tri.size/preTri.size : preTri.size/tri.size;
			matchCand.value = distSq * sizePenalty*sizePenalty;
			matchCand.index = tt;
			recordMatchCandidate(candidates, matchCand);
		}
		if (candidates.matches.front().valid())
			matchCandidates.push_back(candidates);
	}

	resolveMatchCandidates(matchCandidates, preTriangulations.size(), params.detect.match.squared());

	for (auto &match : matchCandidates)
	{
		if (!match.matches.front().valid()) continue;
		int t = match.context, tt = match.matches.front().index;
		const TriangulatedPoint &tri = triangulations[t], &preTri = preTriangulations[tt];

		// Add marker with direct estimate of velocity, without any estimate of covariance
		TransientMarker &marker = transientMarkers.emplace_back(
			tri.pos, (preTri.size + tri.size) / 2, tri.samples,
			frame->time, frame->num, params);
		marker.filter.state.velocity() = (tri.pos - preTri.pos).cast<double>() * (1.0f / dtS(preFrame->time, frame->time));
		// COULD use calibs, points2D, and both frame records, to initialise covariance properly using both TriangulatedPoints

		// Record markers used for initialisation
		marker.initTris.reserve(params.detect.minValidationFrames);
		marker.initTris.emplace_back(preFrame->num, (int)(preFrame->markers3D.size() - preTriangulations.size() + tt));
		marker.initTris.emplace_back(frame->num, (int)(frame->markers3D.size() - triangulations.size() + t));

		LOG(LTracking, LDebug, "    New Marker detected with %d and %d samples, moved %.2fmm, filter reflects %.2fmm!",
			(int)preTri.samples.size(), (int)tri.samples.size(), (tri.pos - preTri.pos).norm()*1000,
			marker.filter.state.velocity().norm()*dtS(preFrame->time, frame->time)*1000);
	}
}
