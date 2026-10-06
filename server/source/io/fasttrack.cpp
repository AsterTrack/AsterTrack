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

#include "server/server.hpp"
#include "tracking/tracking.hpp"
#include "pipeline/record.hpp"
#include "io/integrations.hpp"

#include "util/log.hpp"

#include "flexkalman/FlexibleKalmanFilter.h"

void SignalTrackerTracked(const FrameRecord &frame, TrackerRecord &record, const TrackerFilter &filter, const TrackerInertial &inertial)
{ // Lowest-latency signal of tracker being tracked or detected
	// For now only called from pipeline thread under processingMutex
	// In the future, may be called from individual tracker thread
	//   NOTE: Need to ensure we're still under processingMutex then!
	// Either way, filter and inertial are safe to access and copy
	// But server needs to be accessed in a thread-safe manner
	ServerState &state = GetState();

	// Valid throughout streaming, only modified under processingMutex
	TrackerOutput &output = state.trackerOutput.at(record.id);
	TrackerOutputData data { frame.num, record.pose.filtered, frame.time, record.pose.filtered };

	// If configured, extrapolate filter (with or without additional inertial samples)
	auto &params = state.pipeline.params.track;
	bool extrapolated = true;
	if (inertial && (output.config.extrapolateWithIMU || output.config.extrapolateAlways))
	{ // Extrapolate with any new IMU samples
		data.processedTime = sclock::now();
		// TODO: there may be none, and will still extrapolate to current time - not really intended
		TrackerFilter extFilter = filter;
		TrackerInertial extInertial = inertial;
		TrackerObservation dummy;
		integrateIMU(extFilter, extInertial, dummy, data.processedTime, params);
		data.processedPose = extFilter.state.getIsometry().cast<float>();
	}
	else if (output.config.extrapolateAlways)
	{ // Extrapolate just based on current filter
		data.processedTime = sclock::now();
		TrackerFilter::State extState = filter.state;
		TrackerFilter::Model model(params.filter.dampeningPos, params.filter.dampeningRot);
		flexkalman::predict(extState, model, dtS(filter.time, data.processedTime));
		data.processedPose = extState.getIsometry().cast<float>();
	}
	else extrapolated = false;

	auto filterPose = [&](auto &filter, Eigen::Isometry3f &pose, TimePoint_t time)
	{ // Apply simple filter
		if (output.config.applyFiltering == TrackerOutputConfig::ONE_EURO_FILTER)
		{
			pose.translation() = filter.oneeuro.pos.filter(pose.translation(), time);
			pose.linear() = filter.oneeuro.rot.filter(Eigen::Quaternionf(pose.rotation()), time).toRotationMatrix();
			LOG(LIO, LTrace, "Post-Proc-Filter chose alphas %.5f (%.5f) and %.5f (%.5f)!",
				filter.oneeuro.pos.filterValue.alpha, filter.oneeuro.pos.filterDelta.alpha,
				filter.oneeuro.rot.filterValue.alpha, filter.oneeuro.rot.filterDelta.alpha);
		}
	};

	filterPose(output.filter, data.processedPose, data.processedTime);

	// Fast-track output to selected integrations and record for remaining
	IntegrationsSendTracker(state.io, output, data, frame.time);

	if (output.storeSmoothed)
	{ // If smoothed output is desired for visualisation
		if (extrapolated)
		{ // Need to re-filter with non-extrapolated pose
			record.pose.smoothed = record.pose.filtered;
			filterPose(output.filterStore, record.pose.smoothed, frame.time);
		}
		else // Can use output pose
			record.pose.smoothed = data.processedPose;
	}
}