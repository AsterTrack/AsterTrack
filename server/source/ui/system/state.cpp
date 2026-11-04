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

#include "ui/ui.hpp"

#include "pipeline/pipeline.hpp"
#include "device/tracking_camera.hpp"
#include "comm/wireless_server_client.hpp"

#include "point/sequences2D.hpp"
#include "point/sequence_data.inl"

#include "calib/camera_system.inl"

#include "ui/gl/visualisation.hpp"

#include "ctpl/ctpl.hpp"
extern ctpl::thread_pool threadPool;


void InterfaceState::UpdateSequences(bool reset)
{
	PipelineState &pipeline = GetState().pipeline;
	if (reset) visState.incObsUpdate.resetFirstFrame = 0;
	if (pipeline.phase == PHASE_Calibration_Point)
	{
		// Do incremental update of all observation stats and visualisations
		UpdateIncrementalSequencesVis(*pipeline.seqDatabase.contextualRLock(), true, true);

		// Not synchronised, but can read it here since it's only updated in UpdateIncrementalObservationVis before this
		auto &obsVis = visState.incObsUpdate;

		int total2DPoints = 0;
		for (int c = 0; c < obsVis.cameraTriObservations.size(); c++)
			total2DPoints += obsVis.cameraTriObservations[c];
		if (obsVis.markerCount == 0)
			*calibSamples.contextualLock() = std::string("No Samples");
		else // Note: point count includes unstable, min2DPoints doesn't
			*calibSamples.contextualLock() = std::string(asprintf_s("%d samples", total2DPoints));

		UpdateCalibrationError(reset);
	}

	if (visState.incObsUpdate.showSeq2DTrail)
	{ // For e.g. target calibration
		if (pipeline.phase != PHASE_Calibration_Point)
		{ // Do incremental update of all observation stats and visualisations
			UpdateIncrementalSequencesVis(*pipeline.seqDatabase.contextualRLock(), false, false);
		}

		auto frames = pipeline.record.frames.getView();
		if (visState.incObsUpdate.showSeq2DLabels && !frames.empty())
		{
			auto &frame = frames.back();
			std::vector<std::vector<SceneLabel>> labels(frame->cameras.size());
			for (int c = 0; c < frame->cameras.size(); c++)
			{
				auto &cam = frame->cameras[c];
				for (int p = 0; p < cam.points2D.size(); p++)
				{
					SceneLabel label;
					label.position.head<2>() = cam.points2D[p];
					label.radius = 1 * PixelSize;
					label.id = rand();
					label.text = asprintf_s("Size: %.2fpx, Value: %.3f", cam.properties[p].size*PixelFactor, cam.properties[p].value);
					label.color = Color{ 0.3, 0.8, 0, 1 };
					labels[c].push_back(label);
				}
			}
			for (auto &map : cameraViews)
			{
				int index = map.second.camera->pipeline->index;
				std::move(std::begin(labels[index]), std::end(labels[index]), std::back_inserter(map.second.vis.observations.labels));
			}
		}
	}
	else if (pipeline.phase != PHASE_Calibration_Point)
	{
		ResetIncrementalSequenceVis();
	}

	visState.incObsUpdate.lastFrameUpdated = pipeline.frameNum.load();
}

void InterfaceState::UpdateCalibrationError(bool reset, bool userTrigger)
{
	if (reset || userTrigger)
	{
		if (reset && GetState().pipeline.pointCalib.state)
			GetState().pipeline.pointCalib.state->errors = {};
		calibError.dirty = true;
		calibError.triggered = true;
	}
	if (calibError.dirty && !calibError.calculating && (calibError.triggered || dtMS(calibError.lastCalc, sclock::now()) > 1000))
	{ // Regularly update error if it needs it
		calibError.dirty = false;
		calibError.calculating = true;
		calibError.lastCalc = sclock::now();
		threadPool.push([](int, bool triggered){
			UpdateErrorFromObservations(GetState().pipeline, false, false);
			GetUI().calibError.lastCalc = sclock::now();
			GetUI().calibError.calculating = false;
			GetUI().RequestUpdates();
		}, calibError.triggered);
		calibError.triggered = false;
	}
}

void InterfaceState::UpdateCalibrations()
{ // Check how many cameras are calibrated, and whether their calibration has been verified
	calibrationsDirty = false;
	auto &state = calibState;
	state = {};

	PipelineState &pipeline = GetState().pipeline;
	auto minTrust = pipeline.sequenceParams.get(1).FM.ConfidentMinTrust;
	auto camera_lock = pipeline.cameras.contextualRLock();
	auto calib_lock = pipeline.calibration.contextualRLock();
	for (int i = 0; i < camera_lock->size(); i++)
	{
		if ((*camera_lock)[i]->calib.invalid())
		{
			state.numUncalibrated++;
			continue;
		}
		state.numCalibrated++;
		for (int j = 0; j < i; j++)
		{
			if ((*camera_lock)[j]->calib.invalid())
				continue;
			if (calib_lock->relations.FMStore.size() <= j)
			{
				state.relUncertain++;
				continue;
			}
			auto FMcand = calib_lock->relations.getFMEntry(i, j);
			if (FMcand.candidates.empty() || FMcand.getBestCandidate().floatingTrust < minTrust)
				state.relUncertain++;
			else
				state.relCertain++;
		}
	}

	// Tell visualisation to update precalculated calibration data
	for (auto &cam : cameraViews)
		cam.second.vis.calibration.dirtyCalib = true;
}

void InterfaceState::ResetIncrementalSequenceVis()
{
	auto &inc = visState.incObsUpdate;

	inc.cameraTriObservations.clear();
	inc.pointsStable = 0;
	for (auto &map : cameraViews)
	{
		map.second.vis.observations.frameIndices.clear();
		map.second.vis.observations.ptsStable.clear();
	}
	inc.frameIndices.clear();
	inc.frameStable = 0;
}

void InterfaceState::UpdateIncrementalSequencesVis(const SequenceData &sequences, bool updateStable, bool rawPoints)
{
	auto &inc = visState.incObsUpdate;

	int cameraCount = sequences.temporary.size();
	int markerCount = sequences.markers.size();
	std::size_t prevPoints = inc.pointsStable;

	if (markerCount < inc.markerCount && inc.resetFirstFrame < 0)
	{
		LOG(LGUI, LWarn, "Incremental observation visualisation hadn't been notified of a reset in observations!");
		inc.resetFirstFrame = 0;
	}
	if (inc.resetFirstFrame >= 0)
	{ // Clear state
		if (inc.resetFirstFrame == 0)
		{
			LOG(LGUI, LDebug, "Resetting incremental observation completely!");
			ResetIncrementalSequenceVis();
		}
		else
		{ // Find [frame, index] checkpoint where frame < inc.resetAfterFrame and reset to it (or (0,0))
			inc.cameraTriObservations.resize(cameraCount, 0);
			for (auto &map : cameraViews)
			{
				auto reset = map.second.vis.observations.frameIndices.lower_bound(inc.resetFirstFrame);
				std::size_t prevSize = map.second.vis.observations.ptsStable.size();
				if (reset == map.second.vis.observations.frameIndices.begin())
					map.second.vis.observations.ptsStable.clear();
				else
					map.second.vis.observations.ptsStable.resize(std::prev(reset)->second);
				inc.cameraTriObservations[map.second.camera->pipeline->index] = map.second.vis.observations.ptsStable.size();
			}
			auto reset = inc.frameIndices.lower_bound(inc.resetFirstFrame);
			if (reset == inc.frameIndices.begin())
			{
				int lastCheckpoint = inc.frameIndices.empty()? 0 : std::prev(inc.frameIndices.end())->first;
				LOG(LGUI, LDebug, "Resetting visualisation back to frame 0 from frame %d because there was no checkpoint going back before %ld - last %d", inc.frameStable, inc.resetFirstFrame, lastCheckpoint);
				inc.pointsStable = 0;
				inc.frameStable = 0;
			}
			else
			{
				reset = std::prev(reset);
				LOG(LGUI, LDebug, "Resetting visualisation back to frame %d from frame %d, intended to go back before frame %ld", reset->first, inc.frameStable, inc.resetFirstFrame);
				inc.pointsStable = reset->second;
				inc.frameStable = reset->first;
			}
		}
		inc.resetFirstFrame = -1;
	}
	inc.markerCount = markerCount;

	// Init state
	inc.cameraTriObservations.resize(cameraCount, 0);

	OptFrameNum curStableFrame = sequences.lastRecordedFrame - stableSequenceDelay;
	OptFrameNum curTemporaryFrame = sequences.lastRecordedFrame - stableSequenceDelay;
	if (updateStable)
	{ // Stable Update
		std::vector<std::vector<Eigen::Vector2f>> newPointsStable(cameraCount);
		for (int m = 0; m < markerCount; m++)
		{ // Gather new stable points for each camera
			const MarkerSequences &marker = sequences.markers[m];
			if (marker.lastFrame < inc.frameStable) continue;
			std::map<FrameNum, std::size_t> frameMap;
			inc.pointsStable += getTriangulationFrameMap(marker, frameMap, inc.frameStable, curStableFrame);
			handleMappedSequences(marker, frameMap, [&]
				(const PointSequence &seq, int c, int s, int seqOffset, int start, int length)
			{ // Sequences part of triangulatable points in new frame span
				auto &points = rawPoints? seq.rawPoints : seq.points;
				newPointsStable[c].insert(newPointsStable[c].end(), points.begin()+seqOffset, points.begin()+seqOffset+length);
			});
		}
		for (auto &map : cameraViews)
		{
			int index = map.second.camera->pipeline->index;
			for (Eigen::Vector2f &pt : newPointsStable[index])
				map.second.vis.observations.ptsStable.push_back(pt);
			inc.cameraTriObservations[index] = map.second.vis.observations.ptsStable.size();
		}
		// Update stable state
		inc.frameStable = curStableFrame;
		if (prevPoints != inc.pointsStable)
			calibError.dirty = true;

		// Create checkpoint to easily reset when a marker was merged way beyond stableSequenceDelay
		const int MAX_CHECKPOINTS = 50, CHECKPOINT_INTERVAL = 100;
		int lastCheckpoint = inc.frameIndices.empty()? 0 : std::prev(inc.frameIndices.end())->first;
		if (curStableFrame-lastCheckpoint > CHECKPOINT_INTERVAL)
		{
			for (auto &map : cameraViews)
			{
				auto &obs = map.second.vis.observations;
				obs.frameIndices[curStableFrame] = obs.ptsStable.size();
				while (obs.frameIndices.size() > MAX_CHECKPOINTS)
					obs.frameIndices.erase(obs.frameIndices.begin());
			}
			inc.frameIndices[curStableFrame] = inc.pointsStable;
			while (inc.frameIndices.size() > MAX_CHECKPOINTS)
				inc.frameIndices.erase(inc.frameIndices.begin());
		}
	}
	{ // Recreate unstable points completely (all before curStableFrame will have moved to stable)
		inc.pointsUnstable = 0;
		std::vector<std::vector<Eigen::Vector2f>> newPointsUnstable(cameraCount);
		std::vector<std::vector<Eigen::Vector2f>> newPointsTemporary(cameraCount);
		std::vector<std::vector<Eigen::Vector2f>> newPointsInactive(cameraCount);
		for (int m = 0; m < markerCount; m++)
		{
			const MarkerSequences &marker = sequences.markers[m];
			if (marker.lastFrame < curStableFrame) continue;

			/* std::map<int, int> frameMap;
			inc.pointsUnstable += getTriangulationFrameMap(marker, frameMap, curStableFrame, curTemporaryFrame);
			handleMappedSequences(marker, frameMap, [&]
				(const PointSequence &seq, int c, int s, int seqOffset, int start, int length)
			{
				// inc.cameraTriObservations[c] is incremental - just don't include unstable, it's fine
				auto &points = rawPoints? seq.rawPoints : seq.points;
				newPointsUnstable[c].insert(newPointsUnstable[c].end(), points.begin()+seqOffset, points.begin()+seqOffset+length);
			}); */

			for (int c = 0; c < marker.cameras.size(); c++)
			{
				const CameraSequences &camSeq = marker.cameras[c];
				auto frame = camSeq.upper(curTemporaryFrame);
				while (frame != camSeq.end())
				{
					if (camSeq.sequences[frame.seq].isInactive())
						newPointsInactive[c].push_back(rawPoints? frame.raw() : *frame);
					else
					 	newPointsUnstable[c].push_back(rawPoints? frame.raw() : *frame);
					frame++;
				}
			}
		}
		for (int c = 0; c < cameraCount; c++)
		{
			for (int t = 0; t < sequences.temporary[c].size(); t++)
			{
				auto &temp = sequences.temporary[c][t];
				auto &points = rawPoints? temp.rawPoints : temp.points;
				if (temp.isInactive())
					newPointsInactive[c].insert(newPointsInactive[c].end(), points.begin(), points.end());
				else
					newPointsTemporary[c].insert(newPointsTemporary[c].end(), points.begin(), points.end());
			}
		}
		for (auto &map : cameraViews)
		{
			int index = map.second.camera->pipeline->index;
			map.second.vis.observations.ptsUnstable = std::move(newPointsUnstable[index]);
			map.second.vis.observations.ptsTemp = std::move(newPointsTemporary[index]);
			map.second.vis.observations.ptsInactive = std::move(newPointsInactive[index]);
		}
	}
	{
		std::vector<std::vector<SceneLabel>> labels(sequences.temporary.size());
		for (int m = 0; m < markerCount; m++)
		{
			const MarkerSequences &marker = sequences.markers[m];
			if (marker.lastFrame < sequences.lastRecordedFrame-5) continue;

			for (int c = 0; c < marker.cameras.size(); c++)
			{
				const CameraSequences &camSeq = marker.cameras[c];
				if (camSeq.sequences.empty() || camSeq.sequences.back().lastFrame() < sequences.lastRecordedFrame-5)
					continue;
				auto &seq = camSeq.sequences.back();

				SceneLabel label;
				label.position.head<2>() = (rawPoints? seq.rawPoints.back() : seq.points.back()) + Eigen::Vector2f(1, 1) * PixelSize;
				label.radius = 1 * PixelSize;
				label.id = 164656 * (m * cameraCount + c);
				label.text = asprintf_s("Radius: %.2fpx", seq.radius*PixelFactor);
				label.color = Color{ 0, 0.4f, 0.8f, 1 };
				labels[c].push_back(label);
			}
		}
		for (int c = 0; c < cameraCount; c++)
		{
			for (int t = 0; t < sequences.temporary[c].size(); t++)
			{
				auto &seq = sequences.temporary[c][t];
				SceneLabel label;
				label.position.head<2>() = (rawPoints? seq.rawPoints.back() : seq.points.back()) + Eigen::Vector2f(1, 1) * PixelSize;
				label.radius = 1 * PixelSize;
				label.id = rand();
				label.text = asprintf_s("Value: %.2f", seq.radius);
				label.color = Color{ 0.8f, 0.3f, 0.0f, 1 };
				labels[c].push_back(label);
			}
		}
		for (auto &map : cameraViews)
		{
			int index = map.second.camera->pipeline->index;
			map.second.vis.observations.labels = std::move(labels[index]);
		}
	}
}

CameraConfig& getCameraConfig(const TrackingCameraState &camera)
{
	return GetState().cameraConfig.getCameraConfig(camera.id);
}

std::vector<std::string> getCameraDefects(const TrackingCameraState &camera, bool &hasDefects)
{
	std::vector<std::string> statusMsgs;
	hasDefects = false;
	if (GetState().mode != MODE_Device)
	{
		return statusMsgs;
	}
	if (!camera.storage.receivedInfo && !camera.storage.receivedMCUInfo)
	{
		statusMsgs.push_back("Hardware status still unknown.");
		return statusMsgs;
	}
	auto &info = camera.storage.info;

	if (info.sbcHWDetection & SBC_HW_NO_MCU || (info.mcuFWVersion.num == 0 && info.mcuUniqueID[0] == 0))
	{
		statusMsgs.push_back("The Cameras SBC could not connect with the MCU - if it exists at all.\n"
			"If the MCU is bricked, check the documentation or contact support for recovery instructions.\n"
			"Designs without MCUs are not supported.");
		hasDefects = true;
	}

	if (info.sbcHWDetection & SBC_HW_NO_SENSOR)
	{
		statusMsgs.push_back("The Cameras SBC could not identify the camera sensor.\n"
			"Please check if the SBC and Camera CSI FFC are connected and undamaged.\n"
			"For DIY builds, please check if the sensor is supported with a driver.");
		hasDefects = true;
	}

	if (info.sbcHWDetection & SBC_HW_UNRELIABLE_WIRED)
	{
		statusMsgs.push_back("The Cameras SBC does not have a reliable wired link.\n"
			"Raspberry Pi SBC have known issues and use the MCU to forward control packets.\n"
			"If the MCU is bricked in some way, it falls back to unreliable UART RX.\n"
			"Please check the MCU firmware compatibility.");
		hasDefects = true;
	}

	if (info.mcuHWDetection & MCU_HW_UNRELIABLE_CLOCK)
	{
		statusMsgs.push_back("The Cameras MCU uses the unstable HSI clock, not an HSE crystal.\n"
			"This may indicate an issue with the hardware or an insufficient PCB Design.\n"
			"Please check if the SBC and Camera CSI FFC are connected and undamaged.\n"
			"On production designs, the HSE requires both of them to be available.");
		hasDefects = true;
	}

	if (info.mcuHWDetection & MCU_HW_ALT_BOOT)
	{
		statusMsgs.push_back("The Cameras MCU is in a non-default boot mode.\n"
			"This may prevent firmware update from flashing the MCU correctly.\n"
			"Unless you configured this explicitly, this may need to be reverted."); // Can't hardcode exact instructions
		hasDefects = true;
	}

	return statusMsgs;
}

std::vector<std::string> getAbnormalStatus(const TrackingCameraState &camera, bool &abnormalStreamingState)
{
	std::vector<std::string> statusMsgs;
	if (GetState().mode != MODE_Device)
	{
		abnormalStreamingState = false;
		return statusMsgs;
	}
	auto status = *camera.state.contextualRLock(); // Copy

	// Detect if camera may need a streaming restart
	bool expectingStreaming = GetState().isStreaming && !status.error;
	bool isCameraStreaming = camera.isStreaming();// && camera.state.fsEnabled;
	bool recentlySentCommand = camera.hasSetStreaming() && dtMS(camera.modeSet.time, sclock::now()) < 1000;
	abnormalStreamingState = expectingStreaming && !isCameraStreaming && !recentlySentCommand;

	if (camera.controller && status.commState != COMM_SBC_READY)
	{ // Controller comms to camera not established
		if (status.commState == COMM_MCU_READY)
		{
			if (camera.client && camera.client->ready)
				statusMsgs.push_back("SBC fails to connect with MCU! Check Firmwares.");
			else
				statusMsgs.push_back("Camera is connected and starting up...");
		}
		else if ((status.commState & COMM_READY) != COMM_NO_CONN || dtMS(status.lastConnecting, sclock::now()) < 1000)
			statusMsgs.push_back("Camera is trying to reconnect...");
		else if (camera.client)
			statusMsgs.push_back("Camera is only connected wirelessly.");
		else
			statusMsgs.push_back("Camera is disconnected from controller.");
	}

	if (!camera.client && status.hadServerConnected)
	{ // Server client comms to camera not established
		if (dtMS(status.lastWirelessConnection, sclock::now()) < 5000)
			statusMsgs.push_back("Camera wireless connection dropped out.");
		else if (!camera.controller)
			statusMsgs.push_back("Wireless camera is disconnected.");
	}

	// Display recent error
	if (status.error.encountered)
		statusMsgs.push_back(asprintf_s("'%s' (Recovering)", ErrorTag_String[status.error.code]));
	else if (status.error.recovered && dtMS(status.error.recoverTime, sclock::now()) < 3000)
		statusMsgs.push_back(asprintf_s("'%s' (Recovered)", ErrorTag_String[status.error.code]));
	else if (expectingStreaming && !isCameraStreaming)
	{ // May happen if controller stopped streaming on it's own and told cameras to stop, too
		// e.g. when server hung for several seconds in debug
		statusMsgs.push_back("Camera is not streaming!");
	}

	// Display hardware abnormalities temporarily
	{
		if (status.unsupported.triggered && dtMS(status.unsupported.time, sclock::now()) < 5000)
		{ // Limited use as of now
			statusMsgs.push_back("Received an unsupported packet - ensure firmware is compatible!");
		}
		if (status.unreliableClock.triggered && dtMS(status.unreliableClock.time, sclock::now()) < 5000)
		{ // In production hardware, HSE relies on SBC and Camera FFC working
			// So if SBC is already booted, this may indicate a FFC failure
			if (status.hadPiConnected)
				statusMsgs.push_back("MCU uses HSI - check Camera CSI FFC for damage!");
			else
				statusMsgs.push_back("MCU uses HSI - check SBC and Camera CSI FFC connection!");
		}
		if (status.noMCU.triggered && dtMS(status.noMCU.time, sclock::now()) < 5000)
		{ // MCU may be disabled at this point when SBC could not automatically recover it
			statusMsgs.push_back("MCU not found - check documentation for recovery steps!");
		}
		if (status.noSensor.triggered && dtMS(status.noSensor.time, sclock::now()) < 5000)
		{ // Sensor recognised on camera
			statusMsgs.push_back("Camera Sensor not recognised - check Camera CSI FFC!");
		}
		if (status.unreliableWired.triggered && dtMS(status.unreliableWired.time, sclock::now()) < 5000)
		{ // Sensor recognised on camera
			statusMsgs.push_back("Camera has unreliable wired comms - check MCU Firmware!");
		}
		if (status.overtemp.triggered && dtMS(status.overtemp.time, sclock::now()) < 2000)
		{ // May indicate bad SBC, should not happen
			statusMsgs.push_back(asprintf_s("SoC over-temperature - %.2f°C!", camera.receiving.statistics.contextualRLock()->header.tempSOC/100.0f));
		}
	}

	return statusMsgs;
}

std::string getStatusText(const TrackingCameraState &camera)
{
	if (GetState().mode != MODE_Device)
	{
		return "Camera."; // It's true,
	}
	auto status = *camera.state.contextualRLock(); // Copy

	// Detect if camera may need a streaming restart
	bool expectingStreaming = GetState().isStreaming && !status.error;
	bool isCameraStreaming = camera.isStreaming();// && camera.state.fsEnabled;
	//bool recentlySendCommand = camera.hasSetStreaming() && dtMS(camera.modeSet.time, sclock::now()) < 1000;
	bool abnormalStreamingState = expectingStreaming && !isCameraStreaming;

	if (status.error.encountered)
	{
		if (camera.controller && status.commState != COMM_SBC_READY)
		{ // UART comms to camera not established
			if (status.commState == COMM_MCU_READY)
				return asprintf_s("Camera encountered error '%s' and is currently recovering.", ErrorTag_String[status.error.code]);
			else if ((status.commState & COMM_READY) != COMM_NO_CONN || dtMS(status.lastConnecting, sclock::now()) < 1000)
				return asprintf_s("Camera encountered error '%s' and is trying to reconnect.", ErrorTag_String[status.error.code]);
			else
				return asprintf_s("Camera encountered error '%s' and is disconnected.", ErrorTag_String[status.error.code]);
		}

		if (!camera.client && status.hadServerConnected)
		{ // Server comms to camera not established
			return asprintf_s("Camera encountered error '%s' and is currently recovering.", ErrorTag_String[status.error.code]);
		}

		// Either some comms did not disconnect YET after error, or they reconnected but failed to set error state to recovered
		return asprintf_s("Camera encountered error '%s'.", ErrorTag_String[status.error.code]);
	}

	if (camera.controller && status.commState != COMM_SBC_READY)
	{ // UART comms to camera not established
		if (status.commState == COMM_MCU_READY)
		{
			if (camera.client && camera.client->ready)
				return "SBC fails to connect with MCU! Check Firmwares.";
			else
				return "Camera is connected and starting up...";
		}
		else if ((status.commState & COMM_READY) != COMM_NO_CONN || dtMS(status.lastConnecting, sclock::now()) < 1000)
			return "Camera is trying to reconnect...";
		else if (camera.client)
			return "Camera is only connected wirelessly.";
		else
			return "Camera is disconnected from controller.";
	}

	if (!camera.client && status.hadServerConnected)
	{ // Server comms to camera not established
		if (dtMS(status.lastWirelessConnection, sclock::now()) < 1000)
			return "Camera wireless connection dropped out.";
		else if (!camera.controller)
			return "Camera is disconnected from server.";
	}

	{ // Camera is connected - may want to display past error it recovered from, or abnormal streaming state
		if (status.error.recovered && abnormalStreamingState)
		{
			return asprintf_s("Camera recovered from error '%s' but is not yet streaming!", ErrorTag_String[status.error.code]);
		}
		else if (status.error.recovered && dtMS(status.error.recoverTime, sclock::now()) < 3000)
		{
			return asprintf_s("Camera recovered from error '%s'", ErrorTag_String[status.error.code]);
		}

		std::string state, postfix = "";
		// May happen if controller stopped streaming on it's own and told cameras to stop, too
		// e.g. when server hung for several seconds in debug
		state = abnormalStreamingState? "not streaming!" : "working properly.";
		if (status.error.code != ERROR_NONE && !status.error.messages.empty())
			postfix = asprintf_s("\nLast Error was '%s'.", status.error.messages.front().c_str());
		if (camera.controller && !camera.client)
			return "Camera is connected to a controller and " + state + postfix;
		else if (!camera.controller && camera.client)
			return "Camera is connected to the server and " + state + postfix;
		else if (camera.controller && camera.client)
			return "Camera is connected to both a controller and the server and " + state + postfix;
		else
		{ // This really should not happen
			assert(false);
			return "Camera is currently not connected." + postfix;
		}
	}
}

Color getStatusColor(const TrackingCameraState &camera)
{
	ServerState &state = GetState();
	bool streamingMatch = (state.mode != MODE_Device) || (camera.isStreaming() == state.isStreaming);
	Color statusColor = { 0, 1, 0, 1.0f };
	auto camState = *camera.state.contextualRLock(); // Copy
	auto &error = camState.error;
	if (error.encountered)
		statusColor = { 1, 0, 0, 1.0f };
	else if (!streamingMatch)
		statusColor = { 1, 1, 0, 1.0f };
	statusColor.a *= 0.5f;
	return statusColor;
}

Color getStatusColor(const TrackingControllerState &controller)
{
	Color statusColor = { 0, 1, 0, 1.0f };
	statusColor.a *= 0.5f;
	// TODO: Map status of controller to a color
	return statusColor;
}