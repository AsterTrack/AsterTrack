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

#include "server.hpp"
#include "server_internal.hpp"

#include "ui/shared.hpp" // Signals to UI
#include "signals.hpp" // Signals to Server

#include "sideline/recording.hpp"

#include "device/tracking_controller.hpp"
#include "device/tracking_camera.hpp"

#include "comm/socket.hpp"
#include "comm/usb.hpp"

#include "util/log.hpp"
#include "util/util.hpp" // printBuffer, TimePoint_t
#include "util/eigenutil.hpp" // UpdateDerived used in CameraCalib()

#include "flexkalman/FlexibleKalmanFilter.h"

// Processing
#include "ctpl/ctpl.hpp"
ctpl::thread_pool threadPool = ctpl::thread_pool(6);

// util/debugging.hpp
#include "util/debugging.hpp"
std::atomic<bool> dbg_isBreaking;
std::atomic<int> dbg_debugging;

#include <fstream>
#include <filesystem>

// ----------------------------------------------------------------------------
// Server Lifetime
// ----------------------------------------------------------------------------

bool ServerInit(ServerState &state)
{
	auto handleConfigError = [](const std::optional<ErrorMessage> &&error, bool missingOK)
	{
		if (error && (!missingOK || error->code != ENOENT))
			SignalErrorToUser(error.value());
	};

	// Read configurations
	handleConfigError(parseGeneralConfigFile(persistentConfigFolder + "/general_config.json", state.config), false);
	state.generalConfigDirty = false;
	// TODO: Add UI and storage of general config
	handleConfigError(parseCameraConfigFile(persistentConfigFolder + "/camera_config.json", state.cameraConfig), true);
	state.cameraConfigDirty = false;
	// Also load lens presets in case they are needed for camera calib UI
	handleConfigError(parseLensPresets(persistentConfigFolder + "/lens_presets.json", state.lensPresets, state.defaultLens), true);
	if (state.lensPresets.empty())
		handleConfigError(parseLensPresets(persistentConfigFolder + "/lens_presets_builtin.json", state.lensPresets, state.defaultLens), false);

	// Load calibrations
	handleConfigError(parseCameraCalibrations(permanentStoreFolder + "/camera_calib.json", state.cameraCalibrations), true);
	state.cameraCalibsDirty = false;
	handleConfigError(parseTrackerConfigurations(trackerConfigFolder, state.trackerConfigs), true);
	if (state.trackerConfigs.empty())
	{
		auto error = parseTrackerConfigurationsLegacy(permanentStoreFolder + "/trackers.json", state.trackerConfigs);
		if (!error && !state.trackerConfigs.empty())
			handleConfigError(storeTrackerConfigurations(trackerConfigFolder, state.trackerConfigs), false);
		handleConfigError(std::move(error), true);
	}
	state.maxTrackerID = 0;
	for (auto &tracker : state.trackerConfigs)
		state.maxTrackerID = std::max(state.maxTrackerID, tracker.id);

	{ // Debug calibration
		ScopedLogLevel scopedLogLevelInfo(LInfo);
		LOG(LDefault, LInfo, "Loaded %d stored calibrations:\n", (int)state.cameraCalibrations.size());
		std::vector<CameraMode> modes;
		modes.reserve(state.cameraCalibrations.size());
		for (auto &calib : state.cameraCalibrations)
		{ // Mode specifies aspect ratio used for field of view calculation
			modes.push_back(getProvisionalCameraMode(state, calib.id));
		}
		DebugSpecificCameraParameters(state.cameraCalibrations, modes);
	}

	// Initialise USB subsystem (for e.g. hotplug)
	state.libusb_context = comm_init_context();

	// Initialise socket once for all wireless comms
	if (socket_initialise() < 0)
	{
		LOG(LServer, LDebug, "Failed to initialise socket!\n");
	}

	// Initialise wireless server for cameras
	WirelessServerInit();
	state.server.host = getHostnameString();

	// TODO: Use command line to trigger testing
	//state.sideline.testing.isTesting = true;
	//state.sideline.testing.condition = "Testing Condition";

	if (state.sideline.testing.isTesting)
	{
		{ // Quick and dirty parsing of UI-configured recording test set, without relying on loading UI first
			state.sideline.testing.recordings.clear();
			std::ifstream config("imgui.ini");
			std::string line;
			while (std::getline(config, line) && line != "[Testing][Recordings]");
			int rec;
			while (config >> rec)
				state.sideline.testing.recordings.push_back(rec);
		}
		
		if (!state.sideline.testing.recordings.empty())
		{
			threadPool.push([](int){
				auto &state = GetState();
				auto error = loadRecordingSet(state, state.sideline.testing.recordings);
				if (error)
				{ // TODO: Proper output usable by CI on both failure and success
					SignalErrorToUser(error.value());
					return;
				}

				// Setup to very quick tracking verification by default
				state.pipeline.params.detect.useAsyncDetection = false;
				state.sideline.advance.timing = SidelineState::ADV_QUICKLY;

				// Optionally, for detailed regression tests & comparision of logs
				state.pipeline.params.track.maxParallelism = 1;

				// Automatically start tracking
				state.pipeline.phase = PHASE_Tracking;

				StartStreaming(state);
			});
		}
	}

	return true;
}

void ServerExit(ServerState &state)
{
	StopSimulation(state);
	StopReplay(state);
	StopDeviceMode(state);

	while (threadPool.n_idle() != threadPool.size())
		std::this_thread::sleep_for(std::chrono::milliseconds(1));

	// Cleanup USB devices and USB context
	if (state.libusb_context)
		comm_exit_context(state.libusb_context);
	state.libusb_context = nullptr;

	WirelessServerCleanup();

	socket_cleanup();

	state.trackerConfigs.clear();
}

void StopCoprocessingThread(ServerState &state)
{
	if (!state.coprocessingThread) return;
	state.coprocessingThread->request_stop();
	state.sideline.advance.mode = -1;
	state.sideline.advance.mode.notify_all();
	dbg_debugging = 0;
	dbg_debugging.notify_all();
	dbg_isBreaking = false;
	dbg_isBreaking.notify_all();
	delete state.coprocessingThread;
	state.coprocessingThread = NULL;
}

// ----------------------------------------------------------------------------
// Config Updates
// ----------------------------------------------------------------------------

bool ServerUpdateTrackerIMU(ServerState &state, TrackerConfig &tracker)
{
	// TODO: RemoteIMU identity problem on reconnection (1/2)
	// This can not determine a IMU was disconnected and reconnected as a different IMUDevice

	bool updatedIMU = false;
	// Ensure IMU is properly associated
	if (tracker.imu && tracker.imu->id != tracker.imuIdent)
	{ // Switched / Removed IMU
		tracker.imu = nullptr;
		updatedIMU = true;
	}
	if (!tracker.imu && tracker.imuIdent)
	{ // Attempt to find IMU among those connected
		for (auto &imu : state.pipeline.record.imus)
		{
			if (imu->id != tracker.imuIdent) continue;
			tracker.imu = imu;
			updatedIMU = true;
		}
	}
	return updatedIMU;
}

void ServerUpdateTrackerConfig(ServerState &state, TrackerConfig &tracker, bool updatedIMU)
{
	if (!state.isStreaming) return;
	if (!tracker.triggered) return;

	std::unique_lock processing_lock(state.pipeline.processingMutex);
	
	// Ensure tracker output is registered for pipeline to use
	auto registerOutput = state.trackerOutput.emplace(tracker.id, tracker.id);
	TrackerOutput &output = registerOutput.first->second;
	{ // Update output
		output.label = tracker.label;
		output.role = tracker.role;
		output.config = tracker.output;
		output.adoptConfig();
		output.storeSmoothed = tracker.isVirtualCamera; // Or for all?
	}

	// Set (or update) tracked object with tracker config
	if (tracker.type == TrackerConfig::TRACKER_TARGET)
		SetTrackedTarget(state.pipeline, tracker.id, tracker.label, tracker.calib, tracker.detectionConfig);
	else if (tracker.type == TrackerConfig::TRACKER_MARKER)
		SetTrackedMarker(state.pipeline, tracker.id, tracker.label, tracker.markerSize);
	else if (tracker.type == TrackerConfig::TRACKER_VIRTUAL)
		SetVirtualTracker(state.pipeline, tracker.id, tracker.label, tracker.virtConfig);

	if (updatedIMU)
	{ // Ensure tracked object receives updated IMU association
		DisassociateIMU(state.pipeline, tracker.id);
		if (tracker.imu)
			AssociateIMU(state.pipeline, tracker.imu, tracker.id, tracker.imuCalib);
	}

	processing_lock.unlock();

	if (registerOutput.second)
	{ // Newly setup output
		std::unique_lock io_lock(state.io.mutex);
		if (state.io.vrpn.trackers.contains(tracker.id))
			output.vrpn = state.io.vrpn.trackers[tracker.id];
	}
}

void ServerUpdateTrackerConditions(ServerState &state, TrackerConfig &tracker, bool initial, int manualTrigger, int manualExpose)
{
	if (!state.isStreaming)
	{
		tracker.tracked = tracker.triggered = tracker.exposed = false;
		return;
	}

	if (!tracker.triggered)
	{ // Check trigger conditions
		if (manualTrigger > 0)
			tracker.triggered = true;
		else if (tracker.trigger == TrackerConfig::TRIGGER_BY_DEFAULT && initial)
			tracker.triggered = true;
		else if ((tracker.trigger & TrackerConfig::TRIGGER_ON_IMU_CONNECT) && tracker.imu)
			tracker.triggered = true;
		else if ((tracker.trigger & TrackerConfig::TRIGGER_ON_IO_CONNECT) && tracker.connected)
			tracker.triggered = true;

		if (tracker.triggered)
		{ // Update pipeline with triggered tracker
			ServerUpdateTrackerIMU(state, tracker);
			ServerUpdateTrackerConditions(state, tracker, false);
			ServerUpdateTrackerConfig(state, tracker, true);
		}
	}
	else if (manualTrigger < 0)
	{
		// Make use of recursive mutex, subroutines will also lock
		std::unique_lock processing_lock(state.pipeline.processingMutex);

		// Remove tracker
		tracker.triggered = false;
		if (tracker.type == TrackerConfig::TRACKER_TARGET)
			RemoveTrackedTarget(state.pipeline, tracker.id);
		else if (tracker.type == TrackerConfig::TRACKER_MARKER)
			RemoveTrackedMarker(state.pipeline, tracker.id);
		else if (tracker.type == TrackerConfig::TRACKER_VIRTUAL)
			RemoveVirtualTracker(state.pipeline, tracker.id);

		// Could also keep output until end of streaming
		state.trackerOutput.erase(tracker.id);
	}

	if (!tracker.exposed)
	{ // Check expose conditions
		if (manualExpose > 0)
			tracker.exposed = true;
		else if (tracker.expose == TrackerConfig::EXPOSE_BY_DEFAULT && initial)
			tracker.exposed = true;
		else if (tracker.expose == TrackerConfig::EXPOSE_ONCE_TRIGGERED && tracker.triggered)
			tracker.exposed = true;
		else if (tracker.expose == TrackerConfig::EXPOSE_ONCE_TRACKED && tracker.tracked)
			tracker.exposed = true;
		// CheckTrackingIO will update integrations with new exposed state accordingly
	}
	else if (manualExpose < 0)
	{ // CheckTrackingIO will update integrations with new exposed state accordingly
		tracker.exposed = false;
	}
}

void ServerDeleteTrackerConfig(ServerState &state, int trackerID)
{
	// Delete from disk if already saved
	std::filesystem::path trackerFolder = std::filesystem::path(trackerConfigFolder),
		trackerFile = trackerFolder / asprintf_s("tracker_%d.json", trackerID),
		targetFile = trackerFolder / asprintf_s("target_%d.json", trackerID);
	if (std::filesystem::is_regular_file(trackerFile))
		std::filesystem::remove(trackerFile);
	if (std::filesystem::is_regular_file(targetFile))
		std::filesystem::remove(targetFile); // Only for target type trackers

	TrackerConfig::TrackerType type = TrackerConfig::TRACKER_NONE;

	// Delete from database
	auto trackerIt = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
		[&](auto &t){ return t.id == trackerID; });
	if (trackerIt == state.trackerConfigs.end())
		SignalErrorToUser(asprintf_s("Failed to find target %d in database!", trackerID));
	else
	{
		type = trackerIt->type;
		state.trackerConfigs.erase(trackerIt);
	}

	{ // Interrupt optimisation
		auto tgtOptLock = state.pipeline.targetCalib.targetOptimisations.contextualLock();
		auto targetOpt = std::find_if(tgtOptLock->begin(), tgtOptLock->end(),
			[&](auto &t){ return t->targetID == trackerID; });
		if (targetOpt != tgtOptLock->end())
			(*targetOpt)->control.stop_source.request_stop();
	}

	{ // Delete collected data
		auto db_lock = state.pipeline.obsDatabase.contextualLock();
		auto targetData = std::find_if(db_lock->targets.begin(), db_lock->targets.end(),
			[&](auto &t){ return t.trackerID == trackerID; });
		if (targetData != db_lock->targets.end())
			db_lock->targets.erase(targetData);
	}

	if (!state.isStreaming)
		return;

	// Make use of recursive mutex, subroutines will also lock
	std::unique_lock processing_lock(state.pipeline.processingMutex);

	// Remove tracker
	if (type == TrackerConfig::TRACKER_TARGET)
		RemoveTrackedTarget(state.pipeline, trackerID);
	else if (type == TrackerConfig::TRACKER_MARKER)
		RemoveTrackedMarker(state.pipeline, trackerID);
	else if (type == TrackerConfig::TRACKER_VIRTUAL)
		RemoveVirtualTracker(state.pipeline, trackerID);

	// Could also keep output until end of streaming
	state.trackerOutput.erase(trackerID);
}

// ----------------------------------------------------------------------------
// Signals
// ----------------------------------------------------------------------------

void SignalErrorToUser(ErrorMessage error)
{
	LOG(LGUI, LWarn, "Error: %s", error.c_str());
	std::unique_lock lock(GetState().errorPushMutex);
	GetState().errors.push(std::move(error));
}

void SignalTargetCalibUpdate(int trackerID, TargetCalibration3D calib)
{
	for (auto &tracker : GetState().trackerConfigs)
	{
		if (tracker.id != trackerID) continue;
		tracker.calib = calib;
		tracker.targetDirty = true;
		if (tracker.isSimulated)
		{ // Ensure calibrated, simulated targets are adopted as normal targets and stored
			tracker.isSimulated = false;
		}
		// Update pipeline - this update may have come from pipeline, still
		ServerUpdateTrackerConfig(GetState(), tracker);
		return;
	}
	std::string label = asprintf_s("New Target %d", trackerID);
	GetState().trackerConfigs.emplace_back(trackerID, label, std::move(calib), TargetDetectionConfig());
	GetState().maxTrackerID = std::max(GetState().maxTrackerID, trackerID);
	ServerUpdateTrackerConditions(GetState(), GetState().trackerConfigs.back(), true);
}

void SignalIMUCalibUpdate(int trackerID, IMUIdent ident, IMUCalib calib)
{
	for (auto &tracker : GetState().trackerConfigs)
	{
		if (tracker.id != trackerID) continue;
		if (tracker.imuIdent != ident) continue;
		tracker.imuCalib = calib;
		tracker.configDirty = true;
		return;
	}
}

void SignalCameraCalibUpdate(std::vector<CameraCalib> calibs)
{
	auto &state = GetState();
	for (auto &calib : calibs)
	{ // Integrate changed calibs into stored list of calibrations
		if (calib.invalid()) continue;
		int i;
		for (i = 0; i < state.cameraCalibrations.size(); i++)
		{
			if (state.cameraCalibrations[i].id == calib.id)
			{ // Found calibration entry, update calibration data
				state.cameraCalibrations[i] = calib;
				break;
			}
		}
		if (i >= state.cameraCalibrations.size())
		{ // New camera with calibration, add as calibration entry
			state.cameraCalibrations.push_back(calib);
		}
		GetState().cameraCalibsDirty = true;
	}
	// Signal UI that calibrations got updated
	SignalServerEvent(EVT_UPDATE_CALIBS);
	// This update is assumed to have come from pipeline, so no need to update it
}

void SignalTrackerDetected(int trackerID)
{
	for (auto &tracker : GetState().trackerConfigs)
	{
		if (tracker.id != trackerID) continue;
		tracker.tracked = true;
		ServerUpdateTrackerConditions(GetState(), tracker);
		return;
	}
}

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

// ----------------------------------------------------------------------------
// Camera Setup
// ----------------------------------------------------------------------------

CameraMode getProvisionalCameraMode(ServerState &state, CameraID id)
{
	CameraConfig &config = state.cameraConfig.getCameraConfig(id);
	// Create provisional camera mode just from generic width/height config
	// Real mode supported by sensor is sent by camera on streaming start
	return CameraMode(config.width, config.height);
}

static std::shared_ptr<CameraPipeline> EnsureCameraPipeline(ServerState &state, CameraID id)
{
	auto camera_lock = state.pipeline.cameras.contextualLock();
	auto cam = std::find_if(camera_lock->begin(), camera_lock->end(), [id](const auto &c) { return c->id == id; });
	if (cam != camera_lock->end())
		return *cam;
	std::shared_ptr<CameraPipeline> camera = std::make_shared<CameraPipeline>();
	camera->id = id;
	camera->index = camera_lock->size();
	camera_lock->push_back(camera); // new shared_ptr

	// Assign slot in observations
	state.pipeline.seqDatabase.contextualLock()->verifyCameraCount(camera_lock->size());

	// Set provisional camera mode
	camera->mode = getProvisionalCameraMode(state, id);
	camera->calib.resFactor = camera->mode.PixelFactor / PixelFactor;

	// Add calibration
	for (int i = 0; i < state.cameraCalibrations.size(); i++)
	{ // Try to find calibration from those loaded
		if (state.cameraCalibrations[i].id == camera->id)
		{ // Camera has stored calibration
			camera->calib = state.cameraCalibrations[i];
			camera->calib.index = camera->index;
			break;
		}
	}
	if (state.mode == MODE_Simulation || state.mode == MODE_Replay)
	{ // Assign simulated calibration
		for (int i = 0; i < state.config.simulation.cameraDefinitions.size(); i++)
		{
			if (state.config.simulation.cameraDefinitions[i].id == camera->id)
			{ // Camera has simulated calibration
				camera->simulation.calib = state.config.simulation.cameraDefinitions[i];
				camera->simulation.calib.index = camera->index;
				if (camera->calib.invalid())
					camera->calib = camera->simulation.calib;
				break;
			}
		}
	}
	if (camera->calib.valid())
	{ // Calculate fundamental matrices from calibration
		auto lock = folly::detail::lock(folly::detail::wlock(state.pipeline.calibration), folly::detail::rlock(state.pipeline.seqDatabase));
		UpdateCalibrationRelations(*std::get<0>(lock), state.pipeline.sequenceParams, *camera_lock, *std::get<1>(lock), camera->index);
	}
	else
	{
		if (state.defaultLens > 0)
			camera->calib = CameraCalib(state.lensPresets[state.defaultLens]);
		else camera->calib = CameraCalib();
		LOG(LDefault, LInfo, "No calibration found for camera %u!\n", camera->id);
	}
	camera->calibRoom = camera->calib;

	return camera;
}

std::shared_ptr<TrackingCameraState> EnsureCamera(ServerState &state, CameraID id)
{
	// assert(unique_lock(deviceMutex));

	auto cam = std::find_if(state.cameras.begin(), state.cameras.end(), [id](const auto &c) { return c->id == id; });
	if (cam != state.cameras.end())
		return *cam;
	std::shared_ptr<TrackingCameraState> camera = std::make_shared<TrackingCameraState>(id);
	camera->pipeline = EnsureCameraPipeline(state, id);
	camera->state.contextualLock()->lastDeviceChange = sclock::now();
	camera->storage.lastFetchTime = sclock::now();
	state.cameras.push_back(camera); // new shared_ptr
	return camera;
}

std::shared_ptr<TrackingCameraState> GetCamera(ServerState &state, CameraID id)
{
	auto cam = std::find_if(state.cameras.begin(), state.cameras.end(), [id](const auto &c) { return c->id == id; });
	if (cam != state.cameras.end())
		return *cam;
	return nullptr;
}

// ----------------------------------------------------------------------------
// Streaming
// ----------------------------------------------------------------------------

bool StartStreaming(ServerState &state)
{
	if (state.mode == MODE_None || state.isStreaming)
		return false;
	LOG(LDefault, LInfo, "Starting stream!\n");

	/* if (state.cameras.empty())
	{
		LOG(LDefault, LWarn, "Will not start streaming with 0 tracking cameras!\n");
		return false;
	} */

	// Clean any prior streaming state
	// TODO: Find a way to retain records and calibration state of last Streaming (without leaving current mode!)
	// Currently after stop	ping stream, all data is retained, and only deleted after starting stream again or leaving mode
	// Now instead of deleting it upon starting stream again, append to the records and keep calibration state intact
	// Needs support for frame num generated by controller to be different from frameNum in pipeline
	// NOTE: Also edit clearing records in EVT_START_STREAMING
	ResetPipelineData(state.pipeline);

	// Initialise state - NOTE: KEEP IN LINE WITH Replay transition between captures!
	InitPipelineStreaming(state.pipeline);
	state.isStreaming = true;
	state.lastStreamingStart = sclock::now();

	// Setup trackers - NOTE: KEEP IN LINE WITH Replay transition between captures!
	for (auto &tracker : state.trackerConfigs)
	{ // Check initial trigger conditions of trackers
		ServerUpdateTrackerConditions(state, tracker, true);
	}

	if (state.mode == MODE_Device)
	{
		// In case no controller is connected, provide virtual sync group for e.g. IMUs
		SetupVirtualSyncGroup(state);

		// Tell devices (wireless and wired) to start streaming
		DevicesStartStreaming(state);

		// Start realtime processing thread
		assert(state.rtProcessingThread == NULL);
		state.rtProcessingThread = new std::jthread(RealtimeProcessingThread, &state);
	}

	{
		state.sideline.recordSections.clear();
		if (state.sideline.recordSectionStart > 0)
			state.sideline.recordSectionStart = -1;
	}

	SignalServerEvent(EVT_START_STREAMING);

	LOG(LDefault, LInfo, "Started stream!\n");
	return true;
}

void StopStreaming(ServerState &state)
{
	if (!state.isStreaming)
		return;
	LOG(LDefault, LInfo, "Stopping stream!\n");

	if (state.mode == MODE_Device)
	{
		// Tell devices (wireless and wired) to stop streaming
		DevicesStopStreaming(state);

		// Sync Group not attached to any controller - remove
		DeleteVirtualSyncGroup(state);

		// Reset streaming states
		ResetStreamState(*state.stream.contextualLock());

		// Join realtime processing thread
		state.rtProcessingThread->request_stop();
		state.processing_cv.notify_all();
		delete state.rtProcessingThread;
		state.rtProcessingThread = NULL;
	}

	state.isStreaming = false;
	ResetPipelineStreaming(state.pipeline);

	SignalServerEvent(EVT_STOP_STREAMING);

	LOG(LDefault, LInfo, "Stopped stream!\n");

	for (auto &tracker : state.trackerConfigs)
	{ // Reset after streaming and check expose conditions
		ServerUpdateTrackerConditions(state, tracker);
	}
	// Update exposed state
	IntegrationsUpdate(state.io, state);
	for (auto &tracker : state.trackerConfigs)
	{
		assert(!tracker.exposed && tracker.connected == 0);
	}
}