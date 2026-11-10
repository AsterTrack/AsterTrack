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

#include "parsing.hpp"

#include "tracking_camera.hpp"
#include "tracking_controller.hpp"

#include "server/server.hpp"
#include "ui/shared.hpp" // Signals
#include "camera_firmware.hpp"

#include "comm/usb.hpp"
#include "comm/commands.h"

#include "util/eigenutil.hpp"
#include "util/log.hpp"
#include "util/image.hpp"

#include "blob/report.hpp"

#include "ctpl/ctpl.hpp"
extern ctpl::thread_pool threadPool;

#include <bitset>


bool ReadDebugPacket(TrackingControllerState &controller, uint8_t *data, int length)
{
	if (length == 0) return false;
	//LOG(LControllerDevice, LInfo, "DEBUG of size %d:\n", length);
	int curPos = 0;
	LogLevel curLevel = LDebug;
	for (int i = 0; i < length; i++)
	{
		/* { // Used to verify continuity of debug - needs to be uncommented on controller software
			static const int digitCnt = 2;
			static uint8_t digitPos = 0, digits[digitCnt];
			static int lastNum = 0;

			if (digitPos > 0)
				digits[digitPos++ - 1] = data[i]-'0';
			if (digitPos > digitCnt)
			{
				int num = 0;
				for (int i = 0; i < digitCnt; i++)
					num += digits[i] * (int)std::pow(10, digitCnt-i-1);
				int expNum = ((lastNum+1)%(int)std::pow(10,digitCnt));
				if (expNum != num)
					LOG(LUSB, LWarn, "Num %d is not the expected %d!", num, expNum);
				lastNum = num;
				digitPos = 0;
			}
			if (data[i] == '&')
				digitPos = 1;
		} */
		if (data[i] == '\n')
		{
			if (i != curPos)
				LOG(LControllerDevice, curLevel, "%.*s", i-curPos, (char *)(data+curPos));
			curLevel = LDebug;
			curPos = i+1;
		}
		else if (data[i] < 32)
			data[i] = '*';
		else if (data[i] == '!' && curLevel < LDarn)
			curLevel = LDarn;
		else if (data[i] == '#' && curLevel < LError)
			curLevel = LError;

	}
	LOG(LControllerDevice, curLevel, "C %d: %.*s", controller.id, length-curPos, (char *)(data+curPos));
	//std::stringstream debugHex;
	//printBuffer(debugHex, data, length);
	//LOG(LControllerDevice, LTrace, "%s", debugHex.str().c_str());
	//LOG(LControllerDevice, LInfo, "DEBUG (%d): %.*s\n", length, length, (char *)data);
	return true;
}

bool ReadEventPacket(TrackingControllerState &controller, uint8_t *data, int length)
{
	if (length == 0) return false;
	int cnt = length/4;
	if (cnt*4 != length)
	{
		LOG(LControllerDevice, LWarn, "Received event packet with size %d (%d bytes remaining)", length, length-cnt*4);
		return false;
	}

	controller.eventLog.delete_culled();

	ControllerEventLog lastEvent = { 0 };
	{
		auto eventLogs = controller.eventLog.getView();
		if (!eventLogs.empty()) lastEvent = eventLogs.back();
	}
	

	uint32_t *events = (uint32_t*)data;
	TimeSync timeSync = *controller.timeSync.contextualRLock(); // Copy to not keep timeSync locked for long
	bool error = false;
	for (int i = 0; i < cnt; i++)
	{
		uint32_t timestamp = events[i] >> 8;
		uint8_t eventCode = events[i] & 0xFF;

		/* if (timestamp == 0)
		{ // Used to verify continuity of events - needs to be uncommented on controller software
			static int lastNum = 0;
			int expNum = ((lastNum+1)%256);
			if (expNum != eventCode)
				LOG(LUSB, LWarn, "Num %d is not the expected %d!", eventCode, expNum);
			lastNum = eventCode;
			continue;
		} */

		ControllerEventLog event;
		// TODO: Change if timestamp becomes sub-us
		event.timestamp = RebaseSourceTimestamp(timeSync, timestamp, 1<<24, sclock::now());
		event.timestampUS = event.timestamp;
		event.syncedTime = GetTimeSynced(timeSync, event.timestamp);

		if (lastEvent.timestampUS > 0)
		{
			dt_t usPassed = dtUS(lastEvent.syncedTime, event.syncedTime);
			if (usPassed < 0)
			{
				LOG(LControllerDevice, LWarn, "Events not continuous! New event is %" PRId64 "us before last. Might be due to updated time sync", usPassed);
			}
			if (lastEvent.timestampUS > event.timestampUS + (1<<24)/2)
			{
				LOG(LParsing, LError, "Event log timestamps overflowed! First has %" PRIu64 ", new one %" PRIu64 "", lastEvent.timestamp, event.timestamp);
				controller.eventLog.cull_all();
			}
		}

		dt_t dT = dtUS(event.syncedTime, sclock::now());
		if (dT < -10)
		{ // Event supposedly happened in the future, time sync has gone bad
			LOG(LTimesync, LWarn, "Got bad time sync, Event is %.2fms in the future, last timestamp %.2fms in the past"
				" - changed timestamp from %u (ref %lu) to %" PRIu64 " (ref %" PRIu64 ")\n",
				-dT/1000.0f, dtMS(timeSync.lastTime, sclock::now()),
				timestamp, timeSync.lastTimestamp&0xFFFFFF, event.timestamp, timeSync.lastTimestamp);
		}
		else if (dT > 10000)
		{ // Event supposedly happened far in the past
			LOG(LTimesync, LWarn, "Got bad event time, Event is %.2fms in the past, last timestamp %.2fms in the past - maybe host lagged?\n",
				dT/1000.0f, dtMS(timeSync.lastTime, sclock::now()));
			if (dT > 50000)
			{
				break;
				error = true;
			}
		}

		event.id = (ControllerEventID)(eventCode >> 1);
		if (event.id >= CONTROLLER_EVENT_MAX)
		{
			LOG(LControllerDevice, LWarn, "Received invalid event %d with timestamp %" PRIu64 " (%" PRIu64 "us) - synced %fms ago!", 
				event.id, event.timestamp, event.timestampUS, dtMS(event.syncedTime, sclock::now()));
			error = true;
			continue;
		}
		event.isNewEvent = eventCode & 0x1;

		// That's too much events even for this light logging system
		//LOG(LControllerDevice, LTrace, "Event %d (code %d) has timestamp %lu (%.2fus) - synced %fms ago!", 
		//	event.id, eventCode, event.timestamp, event.timestampUS,
		//	timeSync.measurements < 50? 0.0f : dtMS(event.syncedTime, sclock::now()));
		controller.eventLog.push_back(event);
		lastEvent = event;
	}

	// Blocks of 4096 events each - keep only last 10
	controller.eventLog.cull_front(-100);

	if (lastEvent.timestampUS > 0)
	{ // Leave event::XXXus as marking/link to jump to that timestamp
		LOG(LControllerDevice, LTrace, "Received %d events%s, last parsed at event::%" PRIu64 "us\n", cnt, error? " with errors" : "", lastEvent.timestamp);
	}

	SignalServerEvent(EVT_UPDATE_EVENTS);
	return !error;
}

bool ReadStatusPacket(ServerState &state, TrackingControllerState &controller, uint8_t *data, int length)
{
	const int CONTROLLER_STATUS_SIZE = 8;
	const int PORT_STATUS_SIZE = 7;
	if (length < CONTROLLER_STATUS_SIZE)
	{
		LOG(LControllerDevice, LError, "Received malformed status packet of length %d < %d!\n", length, CONTROLLER_STATUS_SIZE);
		return false;
	}
	std::shared_lock device_lock(state.deviceMutex, std::chrono::milliseconds(10));
	if (!device_lock.owns_lock())
	{
		LOG(LUSB, LDarn, "Failed to lock device access mutex in status packet - likely attempting to disconnect!");
		return false;
	}

	controller.status.flags = (ControllerStatusFlags)data[0];
	controller.status.syncCfg = (ControllerSyncConfig)data[1];
	uint8_t reserved = data[2];
	uint8_t portCount = data[3] >> 4;
	controller.status.powerState = (ControllerPowerState)(data[3] & 0xF);
	controller.status.voltagePD.update((data[4] << 8 | data[5]) / 1000.0f);
	controller.status.voltageExt.update((data[6] << 8 | data[7]) / 1000.0f);

	if (length != (CONTROLLER_STATUS_SIZE + portCount*PORT_STATUS_SIZE))
	{
		LOG(LControllerDevice, LError, "Received malformed data of length %d, port count %d!\n",
			length, portCount);
		return false;
	}
	if (state.isStreaming != (bool)(controller.status.flags & CONTROLLER_COMM_CHANNELS) ||
		state.isStreaming != (bool)(controller.status.flags & CONTROLLER_TIME_SYNC) ||
		(!state.isStreaming && controller.status.syncCfg != SYNC_CFG_NONE))
	{ // TODO: Spammed when state changes, so make sure the last change is actually some time ago
		// E.g. if this is right after streaming started, but controller hasn't been fully instructed yet
		// However there is a valid use case, e.g. when host dropped out (lagged, went to sleep, etc.)
		// The controller has a timeout so it might silently stop streaming in these cases, which to the host is unexpected once it wakes up
		LOG(LControllerDevice, LDarn, "Potentially erroneous state! %sstreaming, state: comm channels %s, time sync %s, controller %ssynced!\n",
			state.isStreaming? "" : "not ", (controller.status.flags & CONTROLLER_COMM_CHANNELS)? "open" : "closed", (controller.status.flags & CONTROLLER_TIME_SYNC)? "on" : "off",
			(controller.status.syncCfg != SYNC_CFG_NONE)? "" : "not ");
	}
	// TODO: Double check sync configuration the same way?

	// Step 1: Ensure controller port count matches
	if (controller.cameras.size() != portCount)
	{ // Adopt controller port count
		std::unique_lock device_lock(state.deviceMutex); // controller.cameras, controller.ports
		if (!controller.ports.empty())
		{
			LOG(LControllerDevice, LError, "Controller status packet reports port count %d when previously %d where reported! "
				"This is not allowed!\n", portCount, (int)controller.ports.size());
			return false;
		}
		controller.cameras.resize(portCount);
		controller.ports.resize(portCount);
	}

	// Step 2: Check addition of cameras
	int camsConnected = 0, camsConnecting = 0, newCamsConnecting = 0;
	std::vector<std::pair<int32_t,int>> addedCams, removedCams;
	for (int i = 0; i < portCount; i++)
	{
		uint8_t *portState = data + CONTROLLER_STATUS_SIZE + i*PORT_STATUS_SIZE;
		ControllerCommState portComms = (ControllerCommState)portState[0];
		CameraID id = *(CameraID*)(portState+3);
		static_assert(sizeof(CameraID) == 4);

		if ((portComms&COMM_READY) != COMM_READY)
			continue;
		if (portComms == COMM_SBC_READY)
			camsConnected++;
		else if (portComms == COMM_MCU_READY)
			camsConnecting++;
		if (id == 0 && !controller.cameras[i])
			newCamsConnecting++;
		if (id == 0)
			continue;
		if (controller.cameras[i] && controller.cameras[i]->id == id)
			continue;

		std::unique_lock device_lock(state.deviceMutex); // state.cameras, controller.cameras

		if (controller.cameras[i])
		{ // Another camera was on this port, or it changed IDs
			auto camera = controller.cameras[i];
			LOG(LControllerDevice, LWarn, "Controller port %d suddenly reports ID #%u instead of #%u previously!\n", i, id, camera->id);
			/* if (!camera->state.contextualRLock()->hadPiConnected)
			{ // Perhaps MCU and SBC disagree on ID and have not properly synced. This should NOT happen.
				LOG(LControllerDevice, LWarn, "Camera on port %d changed ID from #%u to #%u!\n", i, camera->id, id);
				// UNTESTED: Accept new ID
				camera->id = id;
				camera->pipeline->id = id;
				if (camera->pipeline->calib.valid())
					camera->pipeline->calib.id = id;
				continue;
			} */
			// Disconnect other camera before adding new one with new ID
			camera->controller = nullptr;
			camera->port = -1;
			controller.cameras[i] = nullptr;
		}

		// Create camera - or, if already existant, ensure to handle any prior controller association
		std::shared_ptr<TrackingCameraState> camera = EnsureCamera(state, id);
		if (camera->controller && camera->controller.get() != &controller)
		{ // Already had this camera associated with a different controller
			if (dtMS(camera->state.contextualRLock()->lastDeviceChange, sclock::now()) < 1000)
			{ // That other controller replaced and now suppresses this one, expecting this one to time out
				continue;
			}
			LOG(LControllerDevice, LWarn, "Camera #%u appeared on different controller, suppressing old controller!\n", id);
			camera->state.contextualLock()->lastDeviceChange = sclock::now();
			camera->controller->cameras[camera->port] = nullptr;
		}
		else if (camera->controller.get() == &controller)
		{ // Already had this camera associated with a different port on this controller, so controller should have already suppressed the other port
			assert(camera->port >= 0 && camera->port != i); // If this fails, something removed the camera from the controller, but not the controller from the camera
			LOG(LControllerDevice, LWarn, "Camera #%u appeared on different port!\n", id);
			camera->state.contextualLock()->lastDeviceChange = sclock::now();
			camera->controller->cameras[camera->port] = nullptr;
		}
		camera->controller = nullptr;
		camera->port = -1;

		// Associate camera and controller port
		auto contIt = std::find_if(state.controllers.begin(), state.controllers.end(),
			[&](auto &cont){ return cont.get() == &controller; });
		if (contIt == state.controllers.end())
		{
			LOG(LDefault, LError, "Could not find controller when adding camera - was it removed already?\n");
			return false;
		}
		LOG(LDefault, LInfo, "Added Camera with ID #%u on port %d!\n", id, i);
		camera->controller = *contIt;
		camera->port = i;
		controller.cameras[i] = camera; // new shared_ptr

		// Setup default sync source to controller
		ConfigureCameraSync(state, camera);

		SignalServerEvent(EVT_UPDATE_CAMERAS);
	}

	// New here means the cameras didn't initialise and sync IDs yet, should only happen with new cameras
	controller.newCamerasConnecting = newCamsConnecting;
	if (newCamsConnecting)
	{
		LOG(LControllerDevice, LTrace, "Controller: %d/%d cameras connected, %d connecting (of those %d new). Total: %d!\n",
			camsConnected, portCount, camsConnecting, newCamsConnecting, (int)state.cameras.size());
		SignalServerEvent(EVT_UPDATE_CAMERAS);
	}

	// Step 3: Update camera states
	bool updatedCameras = false;
	for (int i = 0; i < portCount; i++)
	{
		if (!controller.cameras[i]) continue;
		uint8_t *portState = data + CONTROLLER_STATUS_SIZE + i*PORT_STATUS_SIZE;
		ControllerCommState portComms = (ControllerCommState)portState[0];
		ControllerPortStatus portStatus = (ControllerPortStatus)portState[1];
		uint8_t reserved = portState[2];

		if ((portComms&COMM_READY) != COMM_READY)
			controller.cameras[i]->storage.receivedInfo = controller.cameras[i]->storage.receivedMCUInfo = false;

		auto camState = controller.cameras[i]->state.contextualLock();
		if (portComms == COMM_SBC_READY)
		{ // Clear any possible error state
			if (camState->error.encountered && dtMS(camState->error.time, sclock::now()) > 1000)
			{ // Might need this overlap protection to prevent race-conditions
				camState->error.recoverTime = sclock::now();
				camState->error.recovered = true;
				camState->error.encountered = false;
				updatedCameras = true;
			}
		}
		if (portComms == COMM_SBC_READY) camState->hadPiConnected = true;
		else if (portComms == COMM_MCU_READY) camState->hadMCUConnected = true;
		if ((portComms&COMM_READY) == COMM_READY) camState->lastConnected = sclock::now();
		else if (portComms != COMM_NO_CONN) camState->lastConnecting = sclock::now();
		if (camState->commState != portComms)
			updatedCameras = true;
		camState->commState = portComms;
		// If this camera got removed, it'll eventually be disassociated and deleted in CameraCheckDisconnect
	}
	if (updatedCameras)
		SignalServerEvent(EVT_UPDATE_INTERFACE);
	return true;
}

bool ReadSOFPacket(TrackingControllerState &controller, uint8_t *data, int length, TimePoint_t receiveTime)
{
	if (length != SOF_PACKET_SIZE)
	{
		LOG(LSOF, LError, "Controller %d received invalid SOF of size %d (!= %d)!\n", controller.id, length, SOF_PACKET_SIZE);
		return false;
	}
	if (!controller.sync)
	{
		LOG(LSOF, LError, "Controller %d received SOF but wasn't setup for streaming!\n", controller.id);
		return false;
	}
	SOFPacket sof = parseSOFPacket(data);

	// Get estimated real-time of SOF with time sync
	TimeSync timeSync = *controller.timeSync.contextualRLock();
	//TimePoint_t timeSOF = GetTimeSynced(timeSync, sof.timeUS, 1<<24, receiveTime);
	uint64_t sofTimestampUS = RebaseSourceTimestamp(timeSync, sof.timeUS, 1<<24, receiveTime);
	TimePoint_t timeSOF = GetTimeSynced(timeSync, sofTimestampUS);
	dt_t dT = dtUS(timeSOF, sclock::now());
	if (dT < -10)
	{ // Sync supposedly happened in the future, time sync has gone bad
		LOG(LSOF, LWarn, "Controller %d: Got bad time sync, SOF is %.2fms in the future, last timestamp %.2fms in the past\n",
			controller.id, -dT/1000.0f, dtMS(timeSync.lastTime, sclock::now()));
		// NOTE: This previously happened when USB handlers took longer and longer due to logging slowing it down
		// If this happens again, check the USB handler times to make sure they don't increase to unsustainable levels where timesync becomes invalid
		// This is also partially adressed by putting USB packet parsing on a separate thread from the USB callbacks doing the timing
	}

	LOG(LSOF, LDebug, "Controller %d: SOF packet %d with timestamp %dus was %.2fms ago, with time sync delay "
		"avg %dus +- %dus (last timestamp %ldus, %.2fms ago)",
		controller.id, sof.frameID, sof.timeUS,
		dtMS(timeSOF, sclock::now()),
		(int)(timeSync.diff.avg*1000), (int)(timeSync.diff.stdDev()*1000),
		timeSync.lastTimestamp,
		dtMS(timeSync.lastTime, sclock::now()));
	LOG(LSOF, LDebug, "         Changed SOF timestamp from %u (ref %lu) to %lu (ref %lu), "
		"so SOF should be %dus after last timestamp, ""with drift %dus, timesync says %ldus (drift is %.2f%%)\n",
		sof.timeUS, timeSync.lastTimestamp&0xFFFFFF, sofTimestampUS, timeSync.lastTimestamp,
		diffUnsigned<int>(timeSync.lastTimestamp, sofTimestampUS),
		(int)(diffUnsigned<int>(timeSync.lastTimestamp, sofTimestampUS)*(1.0+timeSync.drift)), 
		dtUS(timeSync.lastTime, timeSOF), timeSync.drift*100);

	// Set estimate as SOF for frameID
	RegisterSOF(*controller.sync, *controller.sync->lock(), sof.frameID, timeSOF);
	return true;
}

CameraFrameRecord ReadStreamingPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	CameraFrameRecord frame = {};
	if (erroneous)
		return frame;

	if (length < STREAM_PACKET_HEADER_SIZE)
		return frame;

	StreamPacketType type = (StreamPacketType)data[0];
	if (type != STREAM_POINTS_PRECISE)
		return frame;

	// Determine packet structure
	int blobLength = length - STREAM_PACKET_HEADER_SIZE;
	int blobCount = blobLength / STREAM_PACKET_BLOB_SIZE;
	if (blobCount*STREAM_PACKET_BLOB_SIZE != blobLength)
	{
		LOG(LParsing, LWarn, "Invalid blob packet size of %d not divisible by %d!",
			blobLength, STREAM_PACKET_BLOB_SIZE);
		return frame;
	}

	// Parse array of blobs
	frame.rawPoints2D.reserve(blobCount);
	frame.properties.reserve(blobCount);
	const uint8_t *blobData = data+STREAM_PACKET_HEADER_SIZE;
	for (int b = 0; b < blobCount; b++)
	{ // Parse all data as blobs
		int base = b*STREAM_PACKET_BLOB_SIZE;
		static_assert(STREAM_PACKET_BLOB_SIZE == 6);

		Eigen::Vector2f pt(
			(float)*(uint16_t*)&blobData[base+0] / std::numeric_limits<uint16_t>::max(), 
			(float)*(uint16_t*)&blobData[base+2] / std::numeric_limits<uint16_t>::max());
		pt = npix2cam(camera.pipeline->mode, pt); // Convert from normalised pixel space (0-1) to our coordinate system

		uint8_t aux1 = *(uint8_t*)&blobData[base+4], aux2 = *(uint8_t*)&blobData[base+5];
		float size = (aux1 / 8.0f) * camera.pipeline->mode.PixelSize;
		float circularity = std::sqrt((aux2 & 0b11111) / 32.0f);
		ClusterMetricMethod metrics = (ClusterMetricMethod)(aux2 >> 5);

		// Correct some properties based on metrics method, done server side to allow for calibration
		// May look different or not be necessary at all with future StreamPacketTypes
		BlobProperty properties(size, circularity, metrics);
		correctBlobProperties(properties, camera.pipeline->mode);

		// Add otherwise raw record of blob and its properties
		frame.rawPoints2D.push_back(pt);
		frame.properties.push_back(properties);
	}
	frame.received = true;
	return frame;
}

bool ReadErrorPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	TrackingCameraState::Errors error = {};
	error.encountered = true;
	error.recovered = false;
	error.time = sclock::now();
	if (erroneous || length < 2)
	{
		LOG(LCameraDevice, LError, "Received invalid error packet of length %d from camera %u in port %d!\n",
			(int)length, camera.id, camera.port);
		error.code = ERROR_UNKNOWN;
		error.serious = true;
	}
	else
	{
		error.code = data[0] >= ERROR_MAX? ERROR_UNKNOWN : (ErrorTag)data[0];
		error.serious = (bool)data[1];
	}

	if (error.code < ERROR_MAX && *ErrorTag_String[error.code] != '\n')
		error.messages.push_back(ErrorTag_String[error.code]);

	if (length > 2)
	{ // Specific error message or backtrace
		std::size_t pos = 2;
		while (pos < length)
		{ // Copy line-by-line, could also directly print
			char *start = (char*)&data[pos];
			std::size_t len = strnlen(start, length-pos);
			error.messages.push_back(std::string(start, start+len));
			pos += len+1; // Include null-termination
		}
	}

	// Implicitly assume mode change
	if (error.serious)
		camera.recvModeSet(TRCAM_STANDBY);

	if (error.code == ERROR_UNKNOWN)
	{
		LOG(LCameraDevice, LError, "Received invalid error from camera %u in port %d!\n",
			camera.id, camera.port);
	}
	else
	{
		LOG(LCameraDevice, LError, "Received %s error from camera %u in port %d, code %d:\n",
			error.serious? "serious" : "regular", camera.id, camera.port, (int)error.code);
	}
	for (auto &func : error.messages)
	{
		LOG(LCameraDevice, LError, "%s", func.c_str());
	}

	// Update error state
	camera.state.contextualLock()->error = std::move(error);

	// We will keep camera, but it will be in error.encountered state until it restarts comms
	// Then it will be in error.recovered state until we tell it to start streaming again

	if (camera.controller && camera.controller->comm)
		comm_submit_control_request(camera.controller->comm, COMMAND_IN_STATUS, 0, 0);
	return true;
}

bool ReadConfigPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (length < CONFIG_REPORT_HEADER)
		return false;

	ConfigReportTag tag = (ConfigReportTag)data[0];

	if (tag == CONFIG_REPORT_INVALID_VERSION)
	{ // Resend with (older) expected version
		camera.config.expectedVersion = data[1];
		CameraUpdateConfig(GetState(), camera);
		return true;
	}

	if (tag == CONFIG_REPORT_INVALID_PACKET)
	{ // Resend with (older) expected version
		LOG(LCameraDevice, LError, "Camera #%u failed to parse the config packet with code %d!", camera.id, data[1]);
		return true;
	}

	if (tag == CONFIG_REPORT_SENSOR_MODE)
	{ // Not sensor mode we expected
		if (length < CONFIG_REPORT_HEADER + 14*2)
		{ // Smaller than anything supported
			LOG(LCameraDevice, LError, "Camera #%u sent and invalid sensor mode report of size %d!", camera.id, length);
			return false;
		}

		// Received sensor mode, generally set on streaming start before first frame

		uint16_t *modeData = (uint16_t*)(data + CONFIG_REPORT_HEADER);
		// Sensor Size, Frame Pixels Min + Max within Sensor
		Eigen::Vector2i sensor(modeData[0], modeData[1]);
		Eigen::Vector2i sensorMin(modeData[2], modeData[3]);
		Eigen::Vector2i sensorMax(modeData[4], modeData[5]);
		// Frame Size, Mask Pixels Min + Max within Frame
		Eigen::Vector2i frame(modeData[6], modeData[7]);
		Eigen::Vector2i frameMin(modeData[8], modeData[9]);
		Eigen::Vector2i frameMax(modeData[10], modeData[11]);
		// Actual frame time configured, may be larger than requested
		uint32_t frameTimeNS  = *(uint32_t*)(modeData+12);

		// Update mode
		camera.pipeline->mode = CameraMode(sensor, sensorMin, sensorMax, frame, frameMin, frameMax);
		camera.pipeline->calib.resFactor = camera.pipeline->mode.PixelFactor / PixelFactor;
		SignalCameraUpdate(camera.id, EVT_CAMERA_UPDATE_MODE);
	}

	return true;
}

bool ReadModePacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (erroneous) return false;
	if (length < 1) return false;
	camera.recvModeSet(data[0]);
	return true;
}

bool ReadFramePacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (!camera.config.imageStreaming.enabled)
	{ // TODO: This is bad if it happens, so should log, but make sure to only log it after repeated violation
		LOG(LCameraDevice, LInfo, "Camera %u is still sending frames after disabling frame streaming!", camera.id);
		return false;
	}
	const int headerSize = 22;
	if (length < headerSize)
	{ // Erroneous packet, but can't be sure it is for the current frame being received
		//camera.state.frameNext.contextualLock()->get()->erroneous = true;
		return false;
	}

	// Parse header data
	uint8_t *headerData = (uint8_t*)data;
	uint32_t imageSize = *(uint32_t*)&headerData[0];
	uint32_t blockOffset = *(uint32_t*)&headerData[4];
	uint32_t blockSize = *(uint32_t*)&headerData[8];
	uint8_t quality = *(uint8_t*)&headerData[12];
	uint8_t subsample = *(uint8_t*)&headerData[13];
	Bounds2i imageBounds(
		*(uint16_t*)&headerData[14],
		*(uint16_t*)&headerData[16],
		*(uint16_t*)&headerData[18],
		*(uint16_t*)&headerData[20]);
	uint32_t imageWidth = subsample == 0? 0 : imageBounds.extends().x()/subsample;
	uint32_t imageHeight = subsample == 0? 0 : imageBounds.extends().y()/subsample;

	// Check parsing state
	auto &parseImg = camera.receiving.parsingFrameImage;
	if ((TruncFrameID)(parseImg.frameID) != header.frameID)
	{ // Start new frame
		if (parseImg.received < parseImg.jpeg.size())
		{ // Currently only support parsing one frame at a time
			LOG(LParsing, LWarn, "Camera %u had only received %d/%d bytes for image of frame %d!",
				camera.id, parseImg.received, (int)parseImg.jpeg.size(), parseImg.frameID);
		}

		parseImg.frameID = camera.sync? EstimateFullFrameID(*camera.sync, *camera.sync->rlock(), header.frameID) : header.frameID;
		parseImg.received = 0;
		parseImg.erroneous = erroneous || imageWidth == 0 || imageHeight == 0;
		parseImg.jpeg.clear();
		if (!erroneous) // Allocated data
			parseImg.jpeg.resize(imageSize, 0);
		LOG(LParsing, LDebug, "Camera %u starts receiving new image (%d x %d, %d bytes) of frame %d",
			camera.id, imageWidth, imageHeight, imageSize, parseImg.frameID);
	}

	if (erroneous)
	{ // If a single packet is erronous (e.g. checksum failed), the image cannot be recovered currently
		LOG(LParsing, LDarn, "Camera %u received erroneous packet with block (offset %d length %d) for image (%d x %d, %d bytes) of frame %d!",
			camera.id, blockOffset, blockSize, imageWidth, imageHeight, imageSize, parseImg.frameID);
		parseImg.erroneous = true;
	}

	// Register
	parseImg.received += blockSize;
	if (parseImg.erroneous)
		return false;

	// Error-check block
	if (imageWidth > 1280 || imageHeight > 800 || imageSize != parseImg.jpeg.size())
	{
		LOG(LParsing, LWarn, "Camera %u received invalid image header (%d x %d, %d bytes) for %d bytes image of frame %d!",
			camera.id, imageWidth, imageHeight, imageSize, (int)parseImg.jpeg.size(), parseImg.frameID);
		parseImg.erroneous = true;
		return false;
	}
	if ((headerSize+blockSize) != length || (blockOffset+blockSize) > parseImg.jpeg.size())
	{
		LOG(LParsing, LWarn, "Camera %u received block (offset %d length %d) for image (%d x %d, %d bytes) of frame %d!",
			camera.id, blockOffset, blockSize, imageWidth, imageHeight, imageSize, parseImg.frameID);
		parseImg.erroneous = true;
		return false;
	}
	if (parseImg.jpeg[blockOffset] != 0)
	{
		LOG(LParsing, LWarn, "Camera %u received block (offset %d length %d) overlapping with existing data of image (%d x %d, %d bytes) of frame %d!",
			camera.id, blockOffset, blockSize, imageWidth, imageHeight, imageSize, parseImg.frameID);
		parseImg.erroneous = true;
		return false;
	}

	// Copy block of jpeg data
	memcpy(&parseImg.jpeg[blockOffset], &data[headerSize], blockSize);
	LOG(LParsing, LDebug, "Camera %u received block (offset %d length %d) in image packet of size %d with %d / %d bytes received in total!",
		camera.id, blockOffset, blockSize, (int)length, parseImg.received, (int)parseImg.jpeg.size());

	if (parseImg.received == parseImg.jpeg.size() && !parseImg.erroneous)
	{ // Got full jpeg data for frame image, store record

		// Compile image record with all info necessary to decompress and use the camera image
		auto imageRecord = std::make_shared<CameraImageRecord>();
		imageRecord->cameraID = camera.id;
		imageRecord->frameID = parseImg.frameID;
		imageRecord->boundsPx = imageBounds;
		// Record frame size because camera mode might have changed since frame was captured
		imageRecord->frameX = camera.pipeline->mode.frame.x();
		imageRecord->frameY = camera.pipeline->mode.frame.y();
		imageRecord->imageX = imageWidth;
		imageRecord->imageY = imageHeight;
		imageRecord->jpeg = std::move(parseImg.jpeg);

		// Asnynchronously decompress camera image record
		threadPool.push([&camera](int, std::shared_ptr<CameraImageRecord> &imageRecord)
		{
			auto image = decompressCameraImageRecord(imageRecord);
			if (!image) return; // Image jpeg is faulty, don't store record

			std::shared_lock device_lock(GetState().deviceMutex);
			auto camera = GetCamera(GetState(), imageRecord->cameraID);
			if (!camera) return; // Camera has been disconnected

			if (GetState().sideline.keepFrameImages)
			{ // Store compressed image record in frameRecord for later use
				auto framesRecord = GetState().pipeline.record.frames.getView<false>();
				if (framesRecord.empty()) return;
				// Search for frame with correct ID in recently recorded frames. Cannot assume ID == num, but can assume image is recent
				auto frameRecord = std::prev(framesRecord.end());
				while (frameRecord != framesRecord.begin() && (!*frameRecord || frameRecord->get()->ID > imageRecord->frameID)) frameRecord--;
				if (!*frameRecord || frameRecord->get()->ID != imageRecord->frameID)
				{ // TODO: Handle image recording when frame has not (yet) been recorded
					if (framesRecord.back() && framesRecord.back()->ID < imageRecord->frameID)
					{ // Can happen if image image was received before frame processing started (e.g. waiting for another camera)
						LOG(LParsing, LDarn, "Failed to record received camera image, frame ID %d has not yet been recorded!", imageRecord->frameID);
					}
					else
					{ // May rarely happen if a frame is dropped / stream packets are invalid so frame processing didn't (yet) happen
						LOG(LParsing, LWarn, "Failed to record received camera image for unknown frame ID %d!", imageRecord->frameID);
					}
				}
				else
				{ // Frame processing already started, can record directly
					auto &cameraRecord = frameRecord->get()->cameras[camera->pipeline->index];
					cameraRecord.image = imageRecord; // new shared_ptr
				}
			}

			// Store as most recent decompressed image
			camera->receiving.latestFrameImage.swap(image);
			camera->receiving.latestFrameImageRecord.swap(imageRecord);
			// Swap so deconstructor of last frame happens after switch

			SignalCameraUpdate(camera->id, EVT_CAMERA_UPDATE_IMAGE);
		}, std::move(imageRecord));

		return true;
	}

	return true;
}

std::shared_ptr<const CameraImage> decompressCameraImageRecord(std::shared_ptr<CameraImageRecord> &imageRecord)
{
	int width, height;
	std::vector<uint8_t> imageBuf;
	if (!decompress(imageBuf, imageRecord->jpeg.data(), imageRecord->jpeg.size(), width, height)
		|| width != imageRecord->imageX || height != imageRecord->imageY)
	{
		LOG(LParsing, LWarn, "Camera %u frame image failed to decompress image of size %dx%d from %dbytes!\n",
			imageRecord->cameraID, imageRecord->imageX, imageRecord->imageY, (int)imageRecord->jpeg.size());
		return nullptr;
	}
	LOG(LParsing, LDebug, "Camera %u received full image of size %d (decompressed %d) for imageRecord ID %d!\n",
		imageRecord->cameraID, (int)imageRecord->jpeg.size(), (int)imageBuf.size(), imageRecord->frameID);

	// No need for synchronisation (hopefully), pointer switch
	auto image = std::make_shared<CameraImage>();
	image->frameID = imageRecord->frameID;
	image->boundsPx = imageRecord->boundsPx;
	// TODO: If mode.widthPx != mode.sensorWidth, it might be wrong depending on what the camera is sending
	Bounds2f fullFrame(0, 0, imageRecord->frameX, imageRecord->frameY);
	image->boundsRel.min = (image->boundsPx.min.cast<float>() - fullFrame.min).cwiseQuotient(fullFrame.extends());
	image->boundsRel.max = (image->boundsPx.max.cast<float>() - fullFrame.min).cwiseQuotient(fullFrame.extends());
	image->image = std::move(imageBuf);
	image->width = imageRecord->imageX;
	image->height = imageRecord->imageY;
	image->jpegSize = imageRecord->jpeg.size();
	return image;
}

bool ReadStatPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (erroneous) return false;
	StatPacket s;
	if (length == STAT_PACKET_HEADER)
		s = parseStatPacketHeader(data);
	else if (length == STAT_PACKET_SIZE)
		s = parseStatPacket(data);
	else
	{
		LOG(LParsing, LWarn, "StatPacket received was of size %d != %d / %d!\n", (int)length, STAT_PACKET_HEADER, STAT_PACKET_SIZE);
		return false;
	}
	uint32_t lastStatFrame;
	{
		auto stat_lock = camera.receiving.statistics.contextualLock();
		lastStatFrame = stat_lock->header.frame;
		*stat_lock = s;
	}
	if (s.header.tempSOC/100.0f > 80.0f) // 85 is throttling limit
		camera.state.contextualLock()->overtemp = { true, sclock::now() };
	if (length == STAT_PACKET_HEADER)
		return true;
	float elapsedS = s.header.deltaUS/1000000.0f;
	LOG(LCameraDevice, LInfo, "Camera %u, Frame %d, %.2f fps, %.1f\u00B0C, %.2fV\n", camera.id, s.header.frame,
		(s.header.frame-lastStatFrame)/elapsedS, s.header.tempSOC/100.0f, s.header.voltage/1000.0f);
	LOG(LCameraDevice, LInfo, "   Latency %.2fms (qpu %.2f, find %.2f, fetch %.2f, CCL %.2f, "
		"post %.2f, TX %.2f), Vis: (%dus, %.0fHz), Stream: (%dms, %.0fHz)\n",
		s.times.latency/1000.0f, s.times.qpu/1000.0f, s.times.find/1000.0f, s.times.fetch/1000.0f,
		s.times.ccl/1000.0f, s.times.post/1000.0f, s.times.send/1000.0f,
		s.incidents.vis.avg, s.incidents.vis.occurences/elapsedS,
		(s.incidents.stream.avg<<8)/1000, s.incidents.stream.occurences/elapsedS);
	LOG(LCameraDevice, LDebug, "       Of %.2fms total post-processing, tasks took: "
		"blurring %.2fms maxima hints %.2fms (%d+%d+%d), resegmentation %.2fms, refinement %.2fms\n",
		s.times.post/1000.0f, s.times.blur/1000.0f,
		s.times.maxima/1000.0f, s.times.local, s.times.iter, s.times.check,
		s.times.reseg/1000.0f, s.times.refine/1000.0f);
	if (s.incidents.lag.occurences > 0 || s.header.skipQPU > 0 || s.header.skipCPU > 0)
	{ // To interpret: First QPU drops, then CPU drops, of the 1000 remaining # lagged
		LOG(LCameraDevice, LInfo, "   %d QPU-dropped, %d CPU-dropped, %d lagged (avg %.2fms, max %.2fms)\n",
			s.header.skipQPU, s.header.skipCPU, s.incidents.lag.occurences, s.incidents.lag.avg/1000.0f, s.incidents.lag.max/1000.0f);
	}
	{ // Log incidents in detail
		auto printIncidents = [](auto &stat, const char *label)
		{
			if (stat.occurences)
				LOG(LCameraDevice, LDebug, "    %dx %s %dus, max %dus\n", stat.occurences, label, stat.avg, stat.max);
		};
		printIncidents(s.incidents.await, "await");
		printIncidents(s.incidents.skip, "skip");
		printIncidents(s.incidents.access, "access");
		printIncidents(s.incidents.proc, "proc");
		printIncidents(s.incidents.handle, "handle");
		printIncidents(s.incidents.cpuwait, "CPUwait");
	}
	return true;
}

bool ReadWirelessPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (erroneous) return false;
	if (length < WIRELESS_PACKET_HEADER) return false;
	auto &wireless = camera.config.wireless;

	bool newlyConnected = wireless.wifiStatus != WIRELESS_STATUS_CONNECTED;
	WirelessConfig prevConfig = wireless.lastConfig;
	wireless.lastConfig = (WirelessConfig)data[0];
	wireless.wifiStatus = (WirelessStatus)(data[1] & WIRELESS_STATUS_MASK);
	wireless.sshStatus = (WirelessStatus)(data[2] & WIRELESS_STATUS_MASK);
	wireless.serverStatus = (WirelessStatus)(data[3] & WIRELESS_STATUS_MASK);
	wireless.wifiFlags = (WirelessStatus)(data[1] & WIRELESS_STATUS_FLAGS);
	wireless.sshFlags = (WirelessStatus)(data[2] & WIRELESS_STATUS_FLAGS);
	wireless.serverFlags = (WirelessStatus)(data[3] & WIRELESS_STATUS_FLAGS);
	// 1 free byte for future use
	uint8_t errorLen = data[5];
	uint8_t SSIDLen = data[6];
	uint8_t IPLen = data[7];

	if (wireless.lastConfig != prevConfig)
	{ // Config changed. Ideally, setConfig should already be lastConfig
		// But sometimes, cameras changes more configs than requested (e.g. when disabling wifi), or changes on its own
		wireless.setConfig = wireless.lastConfig;
	}

	const uint8_t *ptr = data + WIRELESS_PACKET_HEADER;
	if (errorLen > 0)
	{
		wireless.error = std::string((char*)ptr, errorLen);
		wireless.errorTime = sclock::now();
		ptr += errorLen;
	}
	if (SSIDLen > 0)
	{
		wireless.SSID = std::string((char*)ptr, SSIDLen);
		wireless.errorTime = sclock::now();
		ptr += SSIDLen;
	} else if (newlyConnected) wireless.IP.clear();
	if (IPLen > 0)
	{
		wireless.IP = std::string((char*)ptr, IPLen);
		wireless.errorTime = sclock::now();
		ptr += IPLen;
	} else if (newlyConnected) wireless.IP.clear();

	SignalServerEvent(EVT_UPDATE_INTERFACE);
	return true;
}

bool ReadBackgroundPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (erroneous) return false;
	if (length < BACKGROUND_HEADER_SIZE) return false;
	CameraBackgroundTag tag = (CameraBackgroundTag)data[0];
	uint8_t tilePx = data[1];
	if (tilePx == 0) return false;
	if (tag != CAMERA_BG_TILES_UPDATE && tag != CAMERA_BG_TILES_APPEND)
		return false; // Not currently supported

	uint32_t tileCnt = (length - BACKGROUND_HEADER_SIZE) / sizeof(uint32_t);
	const uint32_t *tileData = (uint32_t*)&data[BACKGROUND_HEADER_SIZE];

	Eigen::Vector2i mask = camera.pipeline->mode.frameMax - camera.pipeline->mode.frameMin;
	if (mask.prod() == 0)
	{
		LOG(LParsing, LWarn, "Received background tile packet with %d background tiles before config has been set!", tileCnt);
		return false;
	}
	Eigen::Vector2i tileGrid = mask / tilePx;

	LOG(LParsing, LDebug, "Received a total of %d background tiles of size %dx%d px in %dx%d total tiles!\n",
		tileCnt, tilePx, tilePx, tileGrid.x(), tileGrid.y());

	// Update background tiles
	auto bg_lock = camera.receiving.background.contextualLock();
	if (bg_lock->bgBitmask.size() != tileGrid.prod() || tag == CAMERA_BG_TILES_UPDATE)
	{
		bg_lock->bgBitmask.clear();
		bg_lock->bgBitmask.resize(tileGrid.prod(), false);
		bg_lock->tiles.clear();
	}
	bg_lock->tiles.reserve(bg_lock->tiles.size() + tileCnt);
	CameraMode &mode = camera.pipeline->mode;
	for (int i = 0; i < tileCnt; i++)
	{
		if (bg_lock->bgBitmask[tileData[i]]) continue;
		bg_lock->bgBitmask[tileData[i]] = true;
		Eigen::Vector2i tile(tileData[i] % tileGrid.x(), tileData[i] / tileGrid.x());
		Eigen::Vector2f px = (tile * tilePx + mode.frameMin).cast<float>() + Eigen::Vector2f::Constant(tilePx/2.0f);
		Eigen::Vector2f pos = pix2cam<float>(mode, px);
		bg_lock->tiles.push_back(pos);
	}
	bg_lock->tileSize = tilePx * mode.PixelSize / 2;
	return true;
}

bool ReadCameraStatePacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (erroneous) return false;
	if (length < EMBEDDED_STATE_SIZE) return false;

	CameraEmbeddedState state = parseEmbeddedState(data);
	bool updateCamera = false, updateConfig = true, interactCamera = false, interactAll = false;

	if (camera.embeddedState.filter != state.filter)
	{
		// May have been requested by server, or initiated by camera
		// CameraRequestFilterSwitch currently does not store that, so trust camera
		const char* initiator = state.changeFilter? "via buttons" : "on request";
		if (state.filter == FILTER_NONE)
			LOG(LCameraDevice, LInfo, "Camera #%u filter inactivated %s!", camera.id, initiator);
		else if (state.filter == FILTER_INFRARED)
			LOG(LCameraDevice, LInfo, "Camera #%u filter set to show infrared light %s!", camera.id, initiator);
		else if (state.filter == FILTER_VISIBLE)
			LOG(LCameraDevice, LInfo, "Camera #%u filter set to show visible light %s!", camera.id, initiator);
		else
			LOG(LCameraDevice, LWarn, "Camera #%u filter switcher set to unknown state %s!", camera.id, initiator);

		// May have masked strobe due to filter
		updateConfig = true;
	}
	else if (state.changeFilter)
	{ // May be a race condition, not problematic
		LOG(LCameraDevice, LDarn, "Camera #%u initiated a filter switch to same state %d!", camera.id, state.filter);
	}
	state.changeFilter = false;

	CameraInteractEvent event = EVT_INTERACT_NONE;
	if (state.changeInteract && camera.embeddedState.interact != state.interact)
	{ // May have a race condition of server changing one flag and camera requesting to change another, not problematic
		if ((camera.embeddedState.interact & INTERACT_SELECTED) != (state.interact & INTERACT_SELECTED))
		{
			if (state.interact & INTERACT_SELECTED)
				LOG(LCameraDevice, LInfo, "Camera #%u requested selection!", camera.id);
			else
				LOG(LCameraDevice, LInfo, "Camera #%u requested to be deselected!", camera.id);
			// Don't change other selections via camera buttons, just accept new selection state
			interactCamera = updateCamera = true;
			event = (CameraInteractEvent)(event | (state.interact & INTERACT_SELECTED? EVT_INTERACT_SELECTED : EVT_INTERACT_DESELECTED));
		}
		if ((camera.embeddedState.interact & INTERACT_FOCUSED) != (state.interact & INTERACT_FOCUSED))
		{
			if (state.interact & INTERACT_FOCUSED)
				LOG(LCameraDevice, LInfo, "Camera #%u requested focus!", camera.id);
			else
				LOG(LCameraDevice, LInfo, "Camera #%u requested to be defocused!", camera.id);
			// Only allow one focused camera even via camera buttons
			interactAll = CamerasReconcileInteractionState(GetState(), camera.id, state.interact & INTERACT_FOCUSED, false);
			interactCamera = updateCamera = true;
			event = (CameraInteractEvent)(event | (state.interact & INTERACT_FOCUSED? EVT_INTERACT_FOCUSED : EVT_INTERACT_UNFOCUSED));
		}
	}
	else if (state.changeInteract)
	{ // Not problematic
		LOG(LCameraDevice, LDarn, "Camera #%u requested existing interaction state!", camera.id);
	}
	else if (camera.embeddedState.interact != state.interact)
	{ // May be a race condition, not problematic
		LOG(LCameraDevice, LDarn, "Camera #%u had invalid interaction state %d!", camera.id, state.interact);
		state.interact = camera.embeddedState.interact;
		updateCamera = true;
	}
	else
	{ // Expected state by camera - unknown whether just changed or not
		LOG(LCameraDevice, LDebug, "Camera #%u is in expected interaction state!", camera.id);
	}
	state.changeInteract = false;

	camera.embeddedState = state;
	if (updateCamera)
		CameraUpdateEmbeddedState(camera);
	if (updateConfig)
		CameraUpdateConfig(GetState(), camera);
	if (interactCamera)
		SignalCameraInteraction(camera.id, event, interactAll);
	return true;
}

bool ReadCameraInfoPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (erroneous) return false;
	if (length < CAMERA_INFO_MIN_LENGTH) return false;

	CameraStoredInfo info = {};

	uint8_t packetVersion = data[0];
	static_assert(SBC_INFO_VERSION == 4); // Update parsing as version changes
	struct { int header, data32, strLens; } len;
	if (packetVersion == 1)
		len = { 4, 40, 8 };
	else if (packetVersion == 2)
		len = { 4, 40, 10 }; // Added sensorID
	else if (packetVersion == 3)
		len = { 4, 40, 14 }; // Added FW compat strings
	else if (packetVersion == 4)
		len = { 8, 40, 14 }; // Increased HW detection bit field size
	else
	{ // Keep support for older versions in here!
		LOG(LParsing, LInfo, "Camera #%u: Received info packet with unsupported version %d!", camera.id, packetVersion);
		camera.storage.receivedInfo = true;
		camera.state.contextualLock()->unsupported = { true, sclock::now() };
		return false;
	}
	int baseLength = len.header+len.data32+len.strLens;
	if (length < baseLength) return false;

	info.mcuOTPVersion = data[1];
	if (packetVersion < 4)
	{
		info.mcuHWDetection = (CameraMCUHardware)(data[2] ^ MCU_HW_UNRELIABLE_CLOCK);
		if (packetVersion >= 2)
			info.sbcHWDetection = (CameraSBCHardware)data[3];
	}
	else
	{
		info.mcuHWDetection = (CameraMCUHardware)((data[2] << 8) || data[3]);
		info.sbcHWDetection = (CameraSBCHardware)((data[4] << 8) || data[5]);
		// data[6] and data[7] are unused
	}
	if (info.mcuHWDetection & MCU_HW_UNRELIABLE_CLOCK)
		camera.state.contextualLock()->unreliableClock = { true, sclock::now() };
	if (info.mcuHWDetection & MCU_HW_ALT_BOOT)
		camera.state.contextualLock()->altBoot = { true, sclock::now() };
	if (info.sbcHWDetection & SBC_HW_NO_MCU)
		camera.state.contextualLock()->noMCU = { true, sclock::now() };
	if (info.sbcHWDetection & SBC_HW_NO_SENSOR)
		camera.state.contextualLock()->noSensor = { true, sclock::now() };
	if (info.sbcHWDetection & SBC_HW_UNRELIABLE_WIRED)
		camera.state.contextualLock()->unreliableWired = { true, sclock::now() };

	const uint8_t *data32 = data+len.header;
	static_assert(sizeof(VersionDesc) == 4);
	static_assert(sizeof(HardwareSerial) == 12);
	memcpy(&info.sbcFWVersion.num, data32+0, 4);
	memcpy(&info.mcuFWVersion.num, data32+4, 4);
	memcpy(&info.hardwareSerial.serial, data32+8, 12);
	memcpy(&info.mcuUniqueID, data32+20, 12);
	memcpy(&info.sbcRevisionCode, data32+32, 4);
	memcpy(&info.sbcSerialNumber, data32+36, 4);
	if (info.mcuFWVersion.num == 0 && info.mcuUniqueID[0] == 0)
		camera.state.contextualLock()->noMCU = { true, sclock::now() };

	const uint8_t *strLens = data+len.header+len.data32;
	int sbcFWDesc = (strLens[0] << 8) | strLens[1];
	int mcuFWDesc = (strLens[2] << 8) | strLens[3];
	int mcuHWDesc = (strLens[4] << 8) | strLens[5];
	int mcuSubparts = ((strLens[6] << 8) | strLens[7]);
	int sensorID = 0, sbcFWCompat = 0, mcuFWCompat = 0;
	if (packetVersion >= 2)
		sensorID = ((strLens[8] << 8) | strLens[9]);
	if (packetVersion >= 3)
	{
		sbcFWCompat = ((strLens[10] << 8) | strLens[11]);
		mcuFWCompat = ((strLens[12] << 8) | strLens[13]);
	}
	if (length < baseLength + sbcFWDesc + mcuFWDesc + mcuHWDesc + mcuSubparts + sensorID + sbcFWCompat + mcuFWCompat)
	{
		LOG(LParsing, LError, "Camera #%u: Failed to parse info packet of size %d, expected %d + %d + %d + %d + %d + %d + %d + %d!",
			camera.id, length, baseLength, sbcFWDesc, mcuFWDesc, mcuHWDesc, mcuSubparts, sensorID, sbcFWCompat, mcuFWCompat);
		return false;
	}

	const uint8_t *ptr = data + baseLength;
	info.sbcFWDescriptor.resize(sbcFWDesc);
	memcpy(info.sbcFWDescriptor.data(), ptr, sbcFWDesc);
	ptr += sbcFWDesc;
	info.mcuFWDescriptor.resize(mcuFWDesc);
	memcpy(info.mcuFWDescriptor.data(), ptr, mcuFWDesc);
	ptr += mcuFWDesc;
	info.mcuHWDescriptor.resize(mcuHWDesc);
	memcpy(info.mcuHWDescriptor.data(), ptr, mcuHWDesc);
	ptr += mcuHWDesc;
	if (mcuSubparts > 0)
	{
		info.subpartSerials.resize(mcuSubparts / sizeof(uint64_t));
		memcpy(info.subpartSerials.data(), ptr, mcuSubparts % sizeof(uint64_t));
		ptr += mcuSubparts;
	}
	if (sensorID > 0)
	{
		info.cameraSensor.resize(sensorID);
		memcpy(info.cameraSensor.data(), ptr, sensorID);
		ptr += sensorID;
	}
	else
	{
		info.cameraSensor = "Unknown";
	}
	if (sbcFWCompat > 0)
	{
		info.sbcFWCompatibility.resize(sbcFWCompat);
		memcpy(info.sbcFWCompatibility.data(), ptr, sbcFWCompat);
		ptr += sbcFWCompat;
	}
	if (mcuFWCompat > 0)
	{
		info.mcuFWCompatibility.resize(mcuFWCompat);
		memcpy(info.mcuFWCompatibility.data(), ptr, mcuFWCompat);
		ptr += mcuFWCompat;
	}

	if ((info.sbcRevisionCode >> 24) == 0xFF)
	{
		const char *modelTable[] = {
			// See https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#raspberry-pi-revision-codes
			"A",
			"B",
			"A+",
			"B+",
			"2B",
			"ALPHA",
			"CM1",
			"INVALID",
			"3B",
			"Zero",
			"CM3",
			"INVALID",
			"Zero W",
			"3B+",
			"3A+",
			"INTERNAL",
			"CM3+",
			"4B",
			"Zero 2 W",
			"400",
			"CM4",
			"CM4S",
			"INTERNAL",
			"5",
			"CM5",
			"500/500+",
			"CM5 Lite",
			"CM0",
		};
		info.sbcHWDescriptor = "Raspberry Pi ";
		if ((info.sbcRevisionCode >> 23) & 0x1)
		{ // New-Style revision
			uint16_t model = (info.sbcRevisionCode >> 4) & 0xFF;
			if (model < sizeof(modelTable)/sizeof(char*))
				info.sbcHWDescriptor += std::string(modelTable[model]);
			else
				info.sbcHWDescriptor += "INVALID MODEL";
			uint8_t rev = info.sbcRevisionCode & 0xF;
			if (rev < 9)
				info.sbcHWDescriptor += std::string(" Rev 1.") + (char)('0'+rev);
			else
				info.sbcHWDescriptor += " INVALID REV";
		}
		else
			info.sbcHWDescriptor += "OLD MODEL";
	}
	else
	{
		info.sbcHWDescriptor = asprintf_s("Unknown SBC %.2x", info.sbcRevisionCode >> 24);
	}

	if (info.mcuHWDescriptor.size() > 0)
	{
		int last = 0;
		for (int i = 0; i < info.mcuHWDescriptor.size(); i++)
		{
			if (info.mcuHWDescriptor[i] != MCU_MULTI_TEXT_SEP) continue;
			info.mcuHWDescriptorParts.emplace_back(info.mcuHWDescriptor.data()+last, info.mcuHWDescriptor.data()+i);
			last = i+1;
		}
		if (last < info.mcuHWDescriptor.size())
			info.mcuHWDescriptorParts.emplace_back(info.mcuHWDescriptor.data()+last, info.mcuHWDescriptor.data()+info.mcuHWDescriptor.size());
	}

	LOG(LParsing, LInfo, "Camera #%u sent information:", camera.id);
	for (std::string &str : describeCameraInfo(info))
		LOG(LParsing, LInfo, "    %s", str.c_str());

	camera.storage.info = std::move(info);
	camera.storage.receivedInfo = true;
	return true;
}

bool ReadCameraMCUInfoPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	if (erroneous) return false;
	if (length == 0) return false;

	CameraStoredInfo info = {};
	CameraStoredConfig config = {};
	uint32_t infoSize = parseMCUInfoPacket(info, config, data, length);
	if (!infoSize)
	{
		LOG(LParsing, LWarn, "Camera MCU #%u sent info packet but failed to parse header, length %d!", camera.id, length);
		return false;
	}
	if (config.cameraID != camera.id)
	{ // Very unusual, should not happen
		LOG(LParsing, LWarn, "Camera MCU with previously reported ID #%u sent info packet with ID #%u!", camera.id, config.cameraID);
		return false;
	}
	if (length != infoSize+info.subpartSerials.size()*sizeof(uint64_t)+info.mcuHWDescriptor.size()+info.mcuFWDescriptor.size())
	{
		LOG(LParsing, LWarn, "Camera MCU #%u sent info packet of size %d != %d + %d + %d + %d!", camera.id, length, infoSize,
			(int)(info.subpartSerials.size()*sizeof(uint64_t)), (int)info.mcuHWDescriptor.size(), (int)info.mcuFWDescriptor.size());
		return false;
	}
	if (info.mcuHWDetection & MCU_HW_UNRELIABLE_CLOCK)
		camera.state.contextualLock()->unreliableClock = { true, sclock::now() };
	if (info.mcuHWDetection & MCU_HW_ALT_BOOT)
		camera.state.contextualLock()->altBoot = { true, sclock::now() };
	const uint8_t *ptr = data + infoSize;

	memcpy(info.mcuHWDescriptor.data(), ptr, info.mcuHWDescriptor.size());
	ptr += info.mcuHWDescriptor.size();
	memcpy(info.mcuFWDescriptor.data(), ptr, info.mcuFWDescriptor.size());
	ptr += info.mcuFWDescriptor.size();
	if (info.subpartSerials.size() > 0)
	{
		memcpy(info.subpartSerials.data(), ptr, info.subpartSerials.size()*sizeof(uint64_t));
		ptr += info.subpartSerials.size()*sizeof(uint64_t);
	}
	if (info.sbcFWCompatibility.size() > 0)
	{
		memcpy(info.sbcFWCompatibility.data(), ptr, info.sbcFWCompatibility.size());
		ptr += info.sbcFWCompatibility.size();
	}
	if (info.mcuFWCompatibility.size() > 0)
	{
		memcpy(info.mcuFWCompatibility.data(), ptr, info.mcuFWCompatibility.size());
		ptr += info.mcuFWCompatibility.size();
	}

	if (info.mcuHWDescriptor.size() > 0)
	{
		int last = 0;
		for (int i = 0; i < info.mcuHWDescriptor.size(); i++)
		{
			if (!std::isalnum(info.mcuHWDescriptor[i]) && info.mcuHWDescriptor[i] != ' ' && info.mcuHWDescriptor[i] != '.')
				LOG(LParsing, LInfo, "Found char '%c' / %.2x at pos %d!", info.mcuHWDescriptor[i], info.mcuHWDescriptor[i], i);
			if (info.mcuHWDescriptor[i] != MCU_MULTI_TEXT_SEP) continue;
			info.mcuHWDescriptorParts.emplace_back(info.mcuHWDescriptor.data()+last, info.mcuHWDescriptor.data()+i);
			last = i+1;
		}
		if (last < info.mcuHWDescriptor.size())
			info.mcuHWDescriptorParts.emplace_back(info.mcuHWDescriptor.data()+last, info.mcuHWDescriptor.data()+info.mcuHWDescriptor.size());
	}

	LOG(LParsing, LInfo, "Camera MCU #%u sent information from OTP version %d:", camera.id, info.mcuOTPVersion);
	for (std::string &str : describeCameraInfo(info))
		LOG(LParsing, LInfo, "    %s", str.c_str());

	camera.storage.info = std::move(info);
	camera.storage.receivedMCUInfo = true; // Only a subset of the full info
	camera.storage.receivedInfo = false; // Ensure full info is refetched when SBC is available
	return true;
}

void ReadCameraPacket(TrackingCameraState &camera, const PacketHeader header, const uint8_t *data, int length, bool erroneous)
{
	switch (header.tag)
	{
	case PACKET_ERROR:
	{
		ReadErrorPacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_CONFIG:
	{
		ReadConfigPacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_MODE:
	{
		ReadModePacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_IMAGE:
	{
		ReadFramePacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_STATS:
	{
		ReadStatPacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_WIRELESS:
	{
		ReadWirelessPacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_BACKGROUND:
	{
		ReadBackgroundPacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_FW_STATUS:
	{
		LOG(LFirmwareUpdate, LTrace, "Camera %u received a firmware status packet!", camera.id);
		if (erroneous) break;
		if (length < FIRMWARE_PACKET_HEADER) break;
		if (!camera.firmware) break;
		auto camStatus = camera.firmware->contextualLock();
		camStatus->packets.emplace_back(data, data+length);
		break;
	}
	case PACKET_CAMERA_STATE:
	{
		ReadCameraStatePacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_CAMERA_INFO:
	{ // Received combined SBC+MCU info from SBC
		ReadCameraInfoPacket(camera, header, data, length, erroneous);
		break;
	}
	case PACKET_READ_MCU_INFO:
	{ // Received MCU info directly from MCU as requested
		ReadCameraMCUInfoPacket(camera, header, data, length, erroneous);
		break;
	}
	default:
		break;
	}
}