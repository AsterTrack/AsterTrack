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

#ifndef TRACKING_CAMERA_H
#define TRACKING_CAMERA_H

#include "comm/streaming.hpp" // SyncGroup, FrameID, TruncFrameID
#include "comm/packet.hpp" // StatPacket, TrCamMode, ...
#include "comm/controller.h" // ControllerCommState
#include "comm/serial.hpp"
#include "pipeline/record.hpp"
#include "camera_firmware.hpp"

#include "util/eigendef.hpp"
#include "util/synchronised.hpp"
#include "util/util.hpp" // TimePoint_t

#include <vector>

// Forward-declared opaque structs
struct ServerState; // server.hpp
struct TrackingControllerState; // device/tracking_controller.hpp
struct CameraPipeline; // pipeline/pipeline.hpp
struct ClientCommState; // comm/wireless_server_client.hpp

struct ImageRequest
{
	Bounds2i bounds;
	uint8_t subsampling;
	uint8_t jpegQuality;
	uint16_t frame;				// Either interval, or 8bits of past frameID to send (tbd)
};

struct TrackingCameraState
{
	const CameraID id;
	std::string label;

	// Pipeline State
	std::shared_ptr<CameraPipeline> pipeline;

	// Indirect communication channel over controller
	std::shared_ptr<TrackingControllerState> controller;
	int port = -1;
	// Direct communication channel over TCP
	ClientCommState *client = NULL;

	// Realtime streaming state
	std::shared_ptr<SyncSource> sync;
	int syncIndex = -1;

	// Device mode
	TrCamMode mode = TRCAM_STANDBY;
	struct {
		TrCamMode mode;
		TimePoint_t time;
		bool handleIndividually = true;
	} modeSet = {};
	inline bool hasSetMode(TrCamMode Mode) const { return (modeSet.mode&TRCAM_MODE_MASK) & Mode; }
	inline bool isMode(TrCamMode Mode) const { return (mode&TRCAM_MODE_MASK) & Mode; }
	inline bool hasSetStreaming() const { return (modeSet.mode&TRCAM_FLAG_STREAMING) == TRCAM_FLAG_STREAMING; }
	inline bool isStreaming() const { return (mode&TRCAM_FLAG_STREAMING) == TRCAM_FLAG_STREAMING; }

	bool hasComms();
	bool sendPacket(PacketTag tag, uint8_t *data, unsigned int length);
	bool sendModeSet(uint8_t mode, bool handleIndividually = true);
	void recvModeSet(uint8_t mode);

	enum BackgroundCalibOpt { BG_CALIB, BG_RESET, BG_DISCARD, BG_RETRY, BG_ACCEPT };
	bool updateBackgroundCalib(BackgroundCalibOpt opt);

	/**
	* Device configuration
	*/

	struct ImageStreaming
	{ // Camera image streaming configuration
		bool enabled;
		bool adaptive = true;		// Adapt to zoomed view instead of always sending full screen
		int resolutionScale = 3;	// Preference for resolution scaling (depending frame or view resolution)
		bool focusQuality;			// Whether to prefer image quality instead of framerate

		// Current settings requested for camera image - set based on above settings
		ImageRequest request;
	};

	struct Wireless
	{ // Wireless configuration
		WirelessConfig lastConfig, setConfig;
		// Actual reported state:
		WirelessStatus wifiStatus, sshStatus, serverStatus;
		WirelessStatus wifiFlags, sshFlags, serverFlags;
		std::string SSID, IP, error;
		TimePoint_t sendTime;
		TimePoint_t errorTime;
	};

	struct 
	{
		ImageStreaming imageStreaming = {};
		Wireless wireless = {};
		uint8_t expectedVersion = CONFIG_PACKET_VERSION; // For streaming config

		inline void reset()
		{
			expectedVersion = CONFIG_PACKET_VERSION;
		}
	} config = {};

	struct
	{
		TimePoint_t lastFetchTime;
		bool receivedInfo, receivedMCUInfo;
		CameraStoredInfo info = {};
		CameraStoredConfig config = {};

		inline void reset()
		{
			receivedInfo = receivedMCUInfo = false;
			lastFetchTime = sclock::now();
		}
	} storage = {};

	bool selectedForFirmware;
	CameraFirmwareUpdateRef firmware;

	// Physical hardware state
	CameraEmbeddedState embeddedState;

	/**
	* Receiving state
	*/

	struct BackgroundCalib
	{ // Background calibration data sent by the TrackingCamera
		std::vector<bool> bgBitmask;
		std::vector<Eigen::Vector2f> tiles;
		float tileSize;
	};

	struct ImageReceiving
	{ // Camera image currently being received from the TrackingCamera
		FrameID frameID;
		std::vector<uint8_t> jpeg;
		int received;
		bool erroneous;
	};

	struct
	{
		Synchronised<BackgroundCalib> background = {};
		std::shared_ptr<CameraImageRecord> latestFrameImageRecord = nullptr;
		std::shared_ptr<const CameraImage> latestFrameImage = nullptr;
		ImageReceiving parsingFrameImage = {};
		Synchronised<StatPacket> statistics = {};
	} receiving = {};


	/**
	* Camera Comm & Error Status
	*/

	struct Errors
	{ // Camera error data sent by the TrackingCamera
		bool encountered, recovered;
		ErrorTag code;
		std::vector<std::string> messages;
		bool serious;
		TimePoint_t time, recoverTime;
		operator bool() { return encountered && !recovered; }
	};
	struct Status
	{
		TimePoint_t lastDeviceChange;
		bool hadPiConnected, hadMCUConnected, hadServerConnected;
		TimePoint_t lastConnected, lastConnecting;
		TimePoint_t lastWirelessConnection;
		ControllerCommState commState;
		Errors error;
		struct { bool triggered; TimePoint_t time; }
			unsupported, overtemp,
			noSensor, unreliableWired,
			noMCU, unreliableClock, altBoot;
	};
	Synchronised<Status> state = {};
};

bool CameraCheckDisconnected(ServerState &state, TrackingCameraState &camera);

/**
 * Attempt to re-start streaming after failure
 */
bool CameraRestartStreaming(ServerState &state, std::shared_ptr<TrackingCameraState> &camera);

void CameraUpdateConfig(ServerState &state, TrackingCameraState &device);
bool CameraUpdateWireless(ServerState &state, TrackingCameraState &device, const std::string &credentials, WirelessAction action = WIRELESS_ACTION_NONE);
void CameraUpdateStream(TrackingCameraState &device);
void CameraRequestMCUInfo(TrackingCameraState &device);

/**
 * Sync embedded state with camera device.
 * If change flags of any authoritative states are set, camera is expected to change state and respond accordingly.
 */
void CameraUpdateEmbeddedState(TrackingCameraState &camera);

/**
 * Request camera to switch to given filter state if it has a filter switcher.
 * Server-side state is non-authoritative and will only be updated when camera responds.
 */
void CameraRequestFilterSwitch(TrackingCameraState &camera, CameraFilterState filter);

/**
 * Toggle camera selection with given modifiers and update camera device.
 * If neither modifier is set, other cameras may loose their selection.
 * If return value is true, this cameras selection has changed.
 */
bool CameraToggleSelectionState(TrackingCameraState &camera, bool append = false, bool single = false);

/**
 * Set camera focus state and update camera device.
 */
void CameraUpdateFocusState(TrackingCameraState &camera, bool focus);

/**
 * Update selection state of all cameras except the given one (may be None).
 * uniqueFocus: Remove any existing focus. Set if given camera gained focus.
 * clearSelection: Clear any existing selections.
 */
bool CamerasReconcileInteractionState(ServerState &state, int cameraID = CAMERA_ID_NONE, bool uniqueFocus = false, bool clearSelection = false);

#endif // TRACKING_CAMERA_H
