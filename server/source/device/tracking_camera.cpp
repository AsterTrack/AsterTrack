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

#include "server/server.hpp"
#include "tracking_camera.hpp"
#include "tracking_controller.hpp"
#include "comm/wireless_server_client.hpp"

#include "comm/usb.hpp"
#include "comm/uart.h"
#include "comm/commands.h"
#include "comm/config.inl"

#include "ui/shared.hpp" // Signals

#include "util/log.hpp"

bool TrackingCameraState::hasComms()
{
	if (client && client->ready) return true;
	if (controller && state.contextualRLock()->commState == COMM_SBC_READY) return true;
	return false;
}

bool TrackingCameraState::sendPacket(PacketTag tag, uint8_t *data, unsigned int length)
{
	auto camState = *state.contextualRLock();
	if (camState.error.encountered && tag >= PACKET_HOST_SBC)
	{
		LOG(LCameraDevice, LError, "Cannot send packets to Camera %u because it is still recovering from an error!", id);
		return false; // Cannot handle packet at this time, waiting for recovery
	}
	CommMedium medium = COMM_MEDIUM_UART;
	if (tag < PACKET_HOST_SBC)
	{ // Force UART if sending to MCU - TODO: Support nRF in the future
		if (!controller || (camState.commState & COMM_READY) != COMM_READY)
		{
			LOG(LCameraDevice, LError, "Cannot send packets to MCU of Camera %u because it is not connected yet!", id);
			return false;
		}
		medium = COMM_MEDIUM_UART;
	}
	else if (client && client->ready && length > 100)
		medium = COMM_MEDIUM_WIFI; // Prefer wireless for "larger" packets
	else if (controller && (camState.commState == COMM_SBC_READY || dtMS(camState.lastConnected, sclock::now()) < 300))
		medium = COMM_MEDIUM_UART; // Prefer UART for small packets
	else if (client && client->ready)
		medium = COMM_MEDIUM_WIFI; // Fall back to wireless for small packets
	else
	{
		LOG(LCameraDevice, LError, "Cannot send packets to Camera %u because it is not started up yet!", id);
		return false;
	}
	auto prepareBuffer = [&](uint8_t *buffer)
	{
		if (length == 0) return;
		memcpy(buffer, data, length);
		if (tag >= PACKET_HOST_SBC)
			calculateForwardPacketChecksum(buffer, length, buffer+length);
		else
			calculateDirectPacketChecksum(buffer, length, buffer+length);
		LOG(LCameraDevice, LTrace, "Sending packet to camera with checksum %.8x!\n", *(uint32_t*)(buffer+length));
	};
	thread_local std::vector<uint8_t> packetBuffer;
	int checksum = length > 0? PACKET_CHECKSUM_SIZE : 0;
	if (medium == COMM_MEDIUM_WIFI)
	{
		packetBuffer.resize(UART_PACKET_OVERHEAD_SEND + length - PACKET_CHECKSUM_SIZE + checksum);
		UARTPacketRef *packet = (UARTPacketRef*)packetBuffer.data();
		prepareBuffer(packet->data);
		writeUARTPacketHeader(packet, PacketHeader(tag, length));
		writeUARTPacketEnd(packet, length + checksum);
		return comm_client_write(*client, packetBuffer.data(), (uint16_t)packetBuffer.size());
	}
	else if (medium == COMM_MEDIUM_UART)
	{
		packetBuffer.resize(length + checksum);
		prepareBuffer(packetBuffer.data());
		return comm_submit_control_data(controller->comm, COMMAND_OUT_SEND_PACKET,
			(uint16_t)tag, (uint16_t)(1<<port), packetBuffer.data(), (uint16_t)(packetBuffer.size())) >= 0;
	}
	return false;
}

bool TrackingCameraState::sendModeSet(uint8_t setMode, bool handleIndividually)
{
	if (!hasComms())
	{
		LOG(LCameraDevice, LError, "Camera %u requesting mode failed because it has not started up yet!", id);
		return false;
	}
	/* if (mode != modeSet.mode && dtMS(modeSet.time, sclock::now()) < 500)
	{
		LOG(LCameraDevice, LWarn, "Camera %u requesting mode %x while still waiting on mode %x requested %fms ago!",
			id, setMode, modeSet.mode, dtMS(modeSet.time, sclock::now()));
		return false;
	} */
	if (modeSet.mode == setMode && dtMS(modeSet.time, sclock::now()) < 500)
	{
		LOG(LCameraDevice, LWarn, "Camera %u already requested mode %x %fms ago!",
			id, modeSet.mode, dtMS(modeSet.time, sclock::now()));
		return false;
	}
	uint8_t modePacket[1];
	modePacket[0] = setMode;
	if (!sendPacket(PACKET_MODE, modePacket, sizeof(modePacket)))
	{
		LOG(LCameraDevice, LWarn, "Camera %u failed to send packet to request mode %x!", id, setMode);
		return false;
	}
	modeSet = { (TrCamMode)setMode, sclock::now(), handleIndividually };
	return true;
}

void TrackingCameraState::recvModeSet(uint8_t recvMode)
{
	bool toggleStreaming = (mode & TRCAM_FLAG_STREAMING) != (recvMode & TRCAM_FLAG_STREAMING);
	// NOTE: recvMode might genuinely be != modeSet
	// E.g. error may force camera to change mode on its own
	// Or some modes, e.g. BGCALIB with Options ACCEPT/DISCARD, proceed to enter different modes (BLOB)
	mode = (TrCamMode)recvMode;
	modeSet.mode = (TrCamMode)recvMode;
	if (toggleStreaming && modeSet.handleIndividually)
	{ // If not handled in bulk, update camera status here
		if (controller)
			ControllerUpdateSyncMask(*controller);
	}
	LOG(LCameraDevice, LInfo, "Camera %u entered mode %x!", id, mode);
}

bool TrackingCameraState::updateBackgroundCalib(BackgroundCalibOpt opt)
{
	if (opt != BG_ACCEPT)
	{
		auto bg_lock = receiving.background.contextualLock();
		bg_lock->bgBitmask.clear();
		bg_lock->tiles.clear();
	}
	int streaming = (isStreaming() || hasSetStreaming()? TRCAM_FLAG_STREAMING : 0);
	switch (opt)
	{
		case BG_CALIB:
			return sendModeSet(streaming | TRCAM_MODE_BGCALIB);
		case BG_RESET:
			return sendModeSet(streaming | TRCAM_MODE_BGCALIB | TRCAM_OPT_BGCALIB_RESET);
		case BG_DISCARD:
			return sendModeSet(streaming | TRCAM_MODE_BGCALIB | TRCAM_OPT_BGCALIB_DISCARD);
		case BG_RETRY:
			return sendModeSet(streaming | TRCAM_MODE_BGCALIB | TRCAM_OPT_BGCALIB_RETRY);
		case BG_ACCEPT:
			return sendModeSet(streaming | TRCAM_MODE_BGCALIB | TRCAM_OPT_BGCALIB_ACCEPT);
	}
	return false;
}

static bool CameraControllerDisconnected(const ServerState &state, const TrackingCameraState &camera, const TrackingCameraState::Status &camStatus)
{
	if (!camera.controller)
		return true; // Lost all controller association
	if ((camStatus.commState&COMM_READY) == COMM_READY)
		return false; // Currently connected
	if (dtMS(camStatus.lastConnecting, sclock::now()) < 1000)
		return false; // Show camera reconnecting message (might be switching between MCU and Pi)
	if (dtMS(camStatus.lastConnected, sclock::now()) < 5000)
		return false; // Show camera lost message
	return true;
}

static bool CameraServerDisconnected(const ServerState &state, const TrackingCameraState &camera, const TrackingCameraState::Status &camStatus)
{
	if (camera.client && camera.client->ready)
		return false; // Definitely still connected
	if (camStatus.hadServerConnected && dtMS(camStatus.lastWirelessConnection, sclock::now()) < 10000)
		return false;
	return true;
}

bool CameraCheckDisconnected(ServerState &state, TrackingCameraState &camera)
{
	TrackingCameraState::Status camStatus = *camera.state.contextualRLock(); // Copy
	if (state.mode == MODE_Device)
	{ // Allow certain device states to object to removal
		if (!CameraServerDisconnected(state, camera, camStatus))
			return false;
		if (!CameraControllerDisconnected(state, camera, camStatus))
			return false;
		if (dtMS(camStatus.lastDeviceChange, sclock::now()) < 1000)
		{ // Prevent high-frequency state changes
			// Case 1: Just ran EnsureCamera but comms were not set up yet (race condition, though is has been mitigated)
			// Case 2: Camera moved between two controllers and both are still claiming it. Wait for comm timeout on old one 
			return false;
		}
		if (camStatus.error.encountered && dtMS(camStatus.error.time, sclock::now()) < 10000)
			return false; // Show camera error message
		if (camera.firmware)
		{
			auto fw = camera.firmware->contextualRLock();
			if (fw->code == FW_STATUS_REQAPPLY || fw->code == FW_STATUS_UPDATING)
			{ // Don't remove while it might still be updating
				if (dtMS(fw->lastActivity, sclock::now()) < 50000)
				{
					// TODO: Protect camera ports doing firmware update
					return false;
				}
			}
			// Even then, info might still be relevant for the UI
			if (dtMS(fw->lastActivity, sclock::now()) < 10000)
			{
				// TODO: Protect camera ports doing firmware update
				return false;
			}
			// TODO: Protect camera ports doing firmware update
			// May release protection here
		}
	}
	// Can safely remove camera

	std::unique_lock device_lock(state.deviceMutex); // cameras

	if (camera.controller)
	{ // Disassociate from controller
		camera.controller->cameras[camera.port] = nullptr;
		camera.controller = nullptr;
		camera.port = -1;
	}

	// Clean up stream state
	RemoveCameraSync(*state.stream.contextualLock(), camera);

	// Keep pipeline camera for the remainder of the session

	// Remove camera device
	auto cam = std::find_if(state.cameras.begin(), state.cameras.end(), [&camera](const auto &c) { return c->id == camera.id; });
	assert(cam != state.cameras.end());
	state.cameras.erase(cam);

	SignalServerEvent(EVT_UPDATE_CAMERAS);
	if (state.cameras.empty() && state.isStreaming)
	{
		LOG(LDefault, LWarn, "Leaving streaming mode since all cameras are disconnected after camera disconnect!");
		StopStreaming(state);
	}
	return true;
}

bool CameraRestartStreaming(ServerState &state, std::shared_ptr<TrackingCameraState> &camera)
{
	if (camera->controller && !camera->controller->comm->commStreaming)
	{
		LOG(LCameraDevice, LError, "Camera %u cannot be set to stream again because controller is not in streaming mode anymore!", camera->id);
		return false;
	}
	if (!camera->hasComms())
	{
		LOG(LCameraDevice, LError, "Camera %u cannot be set to stream again because it has not started up yet!", camera->id);
		return false;
	}

	// Send config data incase it didn't already happen
	CameraUpdateConfig(state, *camera);

	// Make sure secondary features match expected state
	CameraUpdateStream(*camera);

	if (camera->controller)
	{ // May not be configured to use it (CameraConfig::synchronised)
		ControllerUpdateSyncMask(*camera->controller);
	}

	// Give camera some time to configure itself
	std::this_thread::sleep_for(std::chrono::milliseconds(10));

	// Communicate with camera to start streaming (startup time is high)
	return camera->sendModeSet(TRCAM_FLAG_STREAMING | TRCAM_MODE_BLOB);
}

// ----------------------------------------------------------------------------
// Device Comms
// ----------------------------------------------------------------------------

void CameraUpdateConfig(ServerState &state, TrackingCameraState &device)
{
	CameraConfig &config = state.cameraConfig.getCameraConfig(device.id);
	ConfigPacket packet = {};

	{ // Prepare CONFIG_UPDATE_SENSOR
		packet.sensor.width = config.width;
		packet.sensor.height = config.height;
		if (device.sync)
		{ // Use already set-up sync groups, do not parse config again
			auto sync_lock = device.sync->rlock();
			packet.sensor.frameTimeNS = sync_lock->frameIntervalMS * 1000000;
			packet.sensor.sync = config.sync;
		}
		else
		{ // Should not happen, all cameras should have a sync group
			LOG(LCameraDevice, LError, "Sync group of camera has not been set up yet!");
			packet.sensor.frameTimeNS = 1000000000 / config.framerate;
			packet.sensor.sync = SENSOR_NO_SYNC;
		}
		packet.sensor.exposureUS = config.exposureUS;
		packet.sensor.analogGain = config.gain;
		packet.sensor.strobeOffsetUS = config.strobeOffsetUS;
		if (!config.enableStrobe || device.embeddedState.filter == FILTER_VISIBLE)
			packet.sensor.strobeLengthUS = 0; // Suppress strobe
		else
			packet.sensor.strobeLengthUS = config.strobeLengthUS;
	}

	// Prepare CONFIG_UPDATE_PROCESSING, CONFIG_UPDATE_RESEGMENTATION, CONFIG_UPDATE_REFINEMENT
	packet.blobProc = config.blobProcessing;
	packet.blobProc.thresholds = config.thresholds;
	if (device.storage.receivedInfo)
	{ // Adjust limits for performance based on SBC
		int rev = device.storage.info.sbcRevisionCode;
		uint16_t model = ((rev >> 23) & 0x1)? ((rev >> 4) & 0xFF) : 0; // RPi: New style revision, model number
		if (model == 9 || model == 12)
		{ // Zero 1, Zero 1 W
			packet.blobProc.limits = config.limitsWeak;
		}
	}

	// Pick version and blocks to send
	packet.version = std::min<uint8_t>(CONFIG_PACKET_VERSION, device.config.expectedVersion);
	packet.modifyExisting = false;
	std::vector<ConfigUpdateTag> blocks = { CONFIG_UPDATE_SENSOR, CONFIG_UPDATE_PROCESSING };
	if (config.overwriteInternals)
	{
		blocks.push_back(CONFIG_UPDATE_RESEGMENTATION);
		blocks.push_back(CONFIG_UPDATE_REFINEMENT);
	}
	std::vector<uint8_t> data = storeConfigPacket(packet, blocks);
	device.sendPacket(PACKET_CONFIG, data.data(), data.size());
}

bool CameraUpdateWireless(ServerState &state, TrackingCameraState &device, const std::string &credentials, WirelessAction action)
{
	// Send wireless config to Tracking Camera
	auto &wireless = device.config.wireless;

	std::vector<WirelessAction> actions;
	if (action != WIRELESS_ACTION_NONE)
		actions.push_back(action);

	bool sendCreds = wireless.setConfig & WIRELESS_CONFIG_WIFI;
	std::size_t credSize = sendCreds? credentials.size() : 0;
	if (credSize > 2000)
	{ // TODO: wpa_supplicant limited by CTRL_TRANSFER_SIZE and USBD_CTRL_MAX_PACKET_SIZE
		LOG(LGUI, LWarn, "wpa_supplicant is too long to send over control transfers!");
		credSize = 0;
		return false;
	}
	bool serverEnabled = wireless.setConfig & WIRELESS_CONFIG_SERVER;
	assert(!state.server.host.empty());
	assert(!state.server.portUsed.empty());
	std::string hostStr = state.server.host + ":" + state.server.portUsed;
	uint8_t hostSize = serverEnabled? hostStr.size() : 0;
	std::vector<uint8_t> packet(WIRELESS_PACKET_HEADER + credSize + hostSize + actions.size());
	packet[0] = wireless.setConfig;
	packet[1] = actions.size();
	packet[2] = credSize >> 8;
	packet[3] = credSize & 0xFF;
	packet[4] = hostSize;
	// 3 free byte for future use
	for (int i = 0; i < actions.size(); i++)
		packet[WIRELESS_PACKET_HEADER+i] = actions[i];
	if (credSize > 0)
		memcpy(packet.data()+WIRELESS_PACKET_HEADER+actions.size(), credentials.data(), credSize);
	if (hostSize > 0)
		memcpy(packet.data()+WIRELESS_PACKET_HEADER+actions.size()+credSize, hostStr.data(), hostSize);

	wireless.sendTime = sclock::now();
	wireless.error.clear(); // Clear past failure
	device.sendPacket(PACKET_WIRELESS, packet.data(), packet.size());
	return true;
}

/**
 * Mode 0: Image Stream off
 * Mode 1: Image Stream every X frames
 * Mode 2: Single Image Request of frame X (tbd)
 */
static void CameraSendImageRequest(TrackingCameraState &device, uint8_t mode, ImageRequest &request)
{
	// Send image request to Tracking Camera
	std::vector<uint8_t> stream(mode > 0? 12 : 1);
	stream[0] = mode;
	if (mode > 0)
	{
		*((uint16_t *)&stream[1]) = request.bounds.min.x();
		*((uint16_t *)&stream[3]) = request.bounds.min.y();
		*((uint16_t *)&stream[5]) = request.bounds.max.x();
		*((uint16_t *)&stream[7]) = request.bounds.max.y();
		stream[9] = request.subsampling;
		stream[10] = request.jpegQuality;
		stream[11] = request.frame;
	}
	device.sendPacket(PACKET_IMAGE, stream.data(), stream.size());
}

void CameraUpdateStream(TrackingCameraState &device)
{
	CameraSendImageRequest(device, device.config.imageStreaming.enabled, device.config.imageStreaming.request);
}

void CameraRequestMCUInfo(TrackingCameraState &device)
{
	std::vector<uint8_t> request(1);
	request[0] = MCU_INFO_VERSION; // Requested version of leading MCU_FETCH_INFO packet
	device.sendPacket(PACKET_READ_MCU_INFO, request.data(), request.size());
}

void CameraUpdateEmbeddedState(TrackingCameraState &camera)
{
	std::vector<uint8_t> request(EMBEDDED_STATE_SIZE);
	camera.embeddedState.changeFilter = false; // Should never be set server-side
	storeEmbeddedState(camera.embeddedState, request.data());
	camera.embeddedState.changeInteract = false; // Will be set on authoritative change
	camera.sendPacket(PACKET_CAMERA_STATE, request.data(), request.size());
}

void CameraRequestFilterSwitch(TrackingCameraState &camera, CameraFilterState filter)
{
	auto embeddedState = camera.embeddedState;
	embeddedState.filter = filter;
	embeddedState.changeFilter = true;
	std::vector<uint8_t> request(EMBEDDED_STATE_SIZE);
	storeEmbeddedState(embeddedState, request.data());
	camera.sendPacket(PACKET_CAMERA_STATE, request.data(), request.size());
}

bool CameraToggleSelectionState(TrackingCameraState &camera, bool append, bool single)
{
	if (!append && !single)
	{ // Contextual toggle without explicit modifiers
		if (CamerasReconcileInteractionState(GetState(), camera.id, false, true))
		{ // Other cameras got deselected, only allow this to be selected
			append = true;
		}
		else
		{ // There was no other selection, toggle this cameras selection
			single = true;
		}
	}

	if (single)
	{ // Toggle selection of just this camera
		if (camera.embeddedState.interact & INTERACT_SELECTED)
			camera.embeddedState.interact = (CameraInteractState)(camera.embeddedState.interact & ~INTERACT_SELECTED);
		else
			camera.embeddedState.interact = (CameraInteractState)(camera.embeddedState.interact | INTERACT_SELECTED);
		camera.embeddedState.changeInteract = true;
		CameraUpdateEmbeddedState(camera);
		return true;
	}
	else if (append)
	{ // Append to set of cameras, no deselect
		if (!(camera.embeddedState.interact & INTERACT_SELECTED))
		{ // Not already selected
			camera.embeddedState.interact = (CameraInteractState)(camera.embeddedState.interact | INTERACT_SELECTED);
			camera.embeddedState.changeInteract = true;
			CameraUpdateEmbeddedState(camera);
			return true;
		}
	}
	return false;
}

void CameraUpdateFocusState(TrackingCameraState &camera, bool focus)
{
	CameraInteractState focusState = focus? INTERACT_FOCUSED : INTERACT_NONE;
	if ((camera.embeddedState.interact & INTERACT_FOCUSED) != focusState)
	{
		camera.embeddedState.interact = (CameraInteractState)((camera.embeddedState.interact & ~INTERACT_FOCUSED) | focusState);
		camera.embeddedState.changeInteract = true;
		CamerasReconcileInteractionState(GetState(), camera.id, focus, false);
		CameraUpdateEmbeddedState(camera);
	}
}

bool CamerasReconcileInteractionState(ServerState &state, int cameraID, bool uniqueFocus, bool clearSelection)
{
	if (!uniqueFocus && !clearSelection)
		return false;

	std::shared_lock device_lock(state.deviceMutex); // cameras
	bool reconciled = false;
	for (auto &camera : state.cameras)
	{
		if (camera->id == cameraID)
			continue;
		if (clearSelection && (camera->embeddedState.interact & INTERACT_SELECTED))
		{
			camera->embeddedState.interact = (CameraInteractState)(camera->embeddedState.interact & ~INTERACT_SELECTED);
			camera->embeddedState.changeInteract = true;
			reconciled = true;
		}
		if (uniqueFocus && (camera->embeddedState.interact & INTERACT_FOCUSED))
		{
			camera->embeddedState.interact = (CameraInteractState)(camera->embeddedState.interact & ~INTERACT_FOCUSED);
			camera->embeddedState.changeInteract = true;
			reconciled = true;
		}
		if (camera->embeddedState.changeInteract)
			CameraUpdateEmbeddedState(*camera);
	}
	return reconciled;
}