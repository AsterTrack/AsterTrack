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

#include "camera_firmware.hpp"
#include "tracking_camera.hpp"
#include "tracking_controller.hpp"
#include "comm/wireless_server_client.hpp"
#include "comm/packet.hpp"
#include "comm/usb.hpp"
#include "comm/firmware.inl"
#include "ui/shared.hpp" // Signals
#include "util/log.hpp"

#include "hash/sha256.hpp"
#include "miniz/miniz.h"

#include <fstream>
#include <filesystem>

#include "ctpl/ctpl.hpp"
extern ctpl::thread_pool threadPool;


/**
 * Firmware update structures
 */

struct FirmwareTransferStatus
{
	std::shared_ptr<TrackingCameraState> camera;
	struct BlockStatus
	{
		TimePoint_t sentTime;
		FirmwareTXStatus result = FW_TX_QUEUED;
	};
	std::vector<BlockStatus> blocks;
	int progress;
	FirmwareTXStatus code;
	TimePoint_t lastRequest;

	FirmwareTransferStatus(std::shared_ptr<TrackingCameraState> &camera)
		: camera(camera), code(FW_TX_QUEUED) {}
};

struct FirmwareTransferHeader
{
	FirmwareTransferType type;
	struct {
		std::string path;
	} file = {};
	struct {
		VersionDesc since;
		std::string deps;
	} package = {};

	FirmwareTransferHeader(FirmwareTransferType type) : type(type) {}
	FirmwareTransferHeader(std::string filePath) : type(FW_TX_TYPE_FILE), file{filePath} {}
};

struct FirmwareTransfer
{
	std::vector<uint8_t> data;
	uint8_t sha256[SHA256::HashBytes];
	std::vector<uint8_t> sign;

	FirmwareTag tag;

	// Each camera may reinterpret header as an older, compatible type
	FirmwareTransferHeader header;

	uint8_t index;
	uint16_t blockCount;
	std::vector<FirmwareTransferStatus> cameras;

	FirmwareTransfer(FirmwareTransferType type) : tag(), header(type) {}
	FirmwareTransfer(std::string filePath) : tag(), header{filePath} {}
};

struct CameraFirmwareUpdate
{
	std::shared_ptr<TrackingCameraState> camera;
	std::map<int,FirmwareTransferHeader> transfers;
	FirmwareStatus status;
	bool concluded;
	TimePoint_t lastRequest;
	TimePoint_t setupTime;
	TimePoint_t applyTime;

	CameraFirmwareUpdate(std::shared_ptr<TrackingCameraState> &camera)
		: camera(camera), status(FW_STATUS_NONE), concluded(false) {}
};

struct FirmwareUpdatePlan
{
	VersionDesc version;
	std::string system;
	uint8_t signMethod;
	uint16_t signSize;
	FirmwareUpdateFlags flags;
	std::vector<FirmwareTransfer> transfers;

	uint16_t ID;
	std::stop_token abort;
	FirmwareUpdateRef status;
	std::vector<CameraFirmwareUpdate> cameras;
	int transferIndex, blockStart;
};


/**
 * Firmware update configuration
 */

const uint16_t BLOCK_SIZE = 1000; // Limited by CTRL_TRANSFER_SIZE = 2045
const uint16_t SEND_INTERVAL_MS = 5;
const uint16_t MAX_SEND_AT_ONCE = 2;
const uint16_t MAX_WAITING_COUNT = 10;


/**
 * Camera firmware update packets
 */

static int CameraValidState(std::shared_ptr<TrackingCameraState> &camera)
{
	auto state = camera->state.contextualRLock();
	if (state->error.encountered)
	{
		LOG(LFirmwareUpdate, LError, "Camera %u updating firmware failed because it is still recovering from an error!", camera->id);
		return false; // Cannot handle packet at this time, waiting for recovery
	}
	if (camera->isStreaming() || camera->hasSetStreaming())
	{
		LOG(LFirmwareUpdate, LError, "Camera %u updating firmware failed because it is currently streaming!", camera->id);
		return false;
	}
	int comms = 0;
	if (camera->controller && state->commState == COMM_SBC_READY)
		comms |= 0b01;
	if (camera->client && camera->client->ready)
		comms |= 0b10;
	if (!comms)
		LOG(LFirmwareUpdate, LError, "Camera %u updating firmware failed because it has not started up yet!", camera->id);
	return comms;
}

static void CameraShowTransferStatus(CameraFirmwareUpdateStatus &status, FirmwareTransferStatus &camTXStatus, FirmwareTransfer &transfer)
{
	if (camTXStatus.code == FW_TX_QUEUED)
	{
		status.text = asprintf_s("Transfer %d not started!", transfer.index+1);
	}
	else if (camTXStatus.code == FW_TX_TRANSFERRING)
	{
		status.text = asprintf_s("%dKB / %dKB", camTXStatus.progress*BLOCK_SIZE/1000, (int)camTXStatus.blocks.size()*BLOCK_SIZE/1000);
	}
	else if (camTXStatus.code == FW_TX_VERIFYING)
	{
		status.text = asprintf_s("Verifying transfer %d...", transfer.index+1);
	}
	else if (camTXStatus.code == FW_TX_TRANSFERRED)
	{
		status.text = asprintf_s("Transfer %d succeeded!", transfer.index+1);
	}
	else if (camTXStatus.code == FW_TX_ERROR)
	{
		status.text = asprintf_s("Transfer %d failed!", transfer.index+1);
	}
}

static bool CameraInitiateFirmwareUpdate(FirmwareUpdatePlan &update, CameraFirmwareUpdate &camState)
{
	if (camState.transfers.empty())
	{
		auto status = camState.camera->firmware->contextualLock();
		status->code = FW_STATUS_INVALID;
		return false;
	}

	// Send update plan to camera (specific to camera)
	int size = FIRMWARE_PACKET_HEADER;
	for (auto &fw : camState.transfers)
	{
		auto &header = fw.second;
		size += FIRMWARE_FILE_HEADER + SHA256::HashBytes + update.signSize;
		if (header.type == FW_TX_TYPE_FILE)
			size += 2 + header.file.path.size();
		else if (header.type == FW_TX_TYPE_PACKAGE)
			size += 2 + header.package.deps.size();
	}

	std::vector<uint8_t> FWPacket(size);
	uint8_t *ptr = FWPacket.data();
	*(uint16_t*)(ptr+0) = update.ID;
	*(uint8_t*)(ptr+2) = (uint8_t)update.flags;
	*(uint8_t*)(ptr+3) = camState.transfers.size();
	*(uint16_t*)(ptr+4) = BLOCK_SIZE;
	*(uint8_t*)(ptr+6) = update.signMethod;
	*(uint8_t*)(ptr+7) = update.signSize;
	// 2 free bytes for future use
	ptr += FIRMWARE_PACKET_HEADER;

	for (auto &fw : camState.transfers)
	{
		auto &header = fw.second;
		auto &transfer = update.transfers[fw.first];
		*(uint8_t*)(ptr+0) = transfer.index;
		*(uint8_t*)(ptr+1) = (uint8_t)header.type;
		*(uint32_t*)(ptr+2) = transfer.data.size();
		ptr += FIRMWARE_FILE_HEADER;
		memcpy(ptr, transfer.sha256, SHA256::HashBytes);
		ptr += SHA256::HashBytes;
		if (header.type == FW_TX_TYPE_UPDATE)
		{ // Only a packaged update with update plan makes sense to be signed in the first place
			if (!transfer.sign.empty())
				memcpy(ptr, transfer.sign.data(), transfer.sign.size());
			ptr += transfer.sign.size();
		}
		if (header.type == FW_TX_TYPE_FILE)
		{
			*(uint16_t*)ptr = header.file.path.size();
			ptr += 2;
			if (!header.file.path.empty())
				memcpy(ptr, header.file.path.data(), header.file.path.size());
			ptr += header.file.path.size();
		}
		else if (header.type == FW_TX_TYPE_PACKAGE)
		{
			*(uint16_t*)ptr = header.package.deps.size();
			ptr += 2;
			if (!header.package.deps.empty())
				memcpy(ptr, header.package.deps.data(), header.package.deps.size());
			ptr += header.package.deps.size();
		}
	}

	camState.setupTime = sclock::now();
	bool success = camState.camera->sendPacket(PACKET_FW_PREPARE, FWPacket.data(), FWPacket.size());
	auto status = camState.camera->firmware->contextualLock();
	if (success)
	{
		LOG(LFirmwareUpdate, LInfo, "Requesting firmware update from camera %u...", camState.camera->id);
		status->text = asprintf_s("Requesting firmware update...");
		status->code = FW_STATUS_INITIATING;
	}
	else
	{
		LOG(LFirmwareUpdate, LWarn, "Failed to send firmware update request to camera %u!", camState.camera->id);
		status->text = asprintf_s("Failed to send firmware update request!");
		status->code = FW_STATUS_ERROR;
	}
	return success;
}

static void CamerasSendFirmwareBlock(FirmwareUpdatePlan &update, FirmwareTransfer &transfer, std::vector<int> cameras, uint16_t block)
{
	uint32_t offset = block*BLOCK_SIZE;
	uint16_t size = std::min<std::size_t>(BLOCK_SIZE, transfer.data.size()-offset);
	LOG(LFirmwareUpdate, LDebug, "Sending firmware transfer %d block %d of size %d to %d cameras\n", transfer.index, block, size, (int)cameras.size());

	std::vector<uint8_t> FWPacket(FIRMWARE_PACKET_HEADER+size+PACKET_CHECKSUM_SIZE);
	*(uint16_t*)(FWPacket.data()+0) = update.ID;
	// 1 free byte for future use
	*(uint8_t*)(FWPacket.data()+3) = transfer.index;
	*(uint16_t*)(FWPacket.data()+4) = block;
	*(uint16_t*)(FWPacket.data()+6) = size;
	// 2 free bytes for future use
	memcpy(FWPacket.data()+FIRMWARE_PACKET_HEADER, transfer.data.data()+offset, size);
	// Ignore checksum for now
	FWPacket.resize(FIRMWARE_PACKET_HEADER+size);

	// USB bandwidth is currently the limiting factor since we use control transfers
	// So sending blocks to multiple cameras at once
	std::map<std::shared_ptr<TrackingControllerState>, int> mapping;
	for (int c : cameras)
	{ // Accumulate cameras by controller
		auto &camera = transfer.cameras[c].camera;
		int comms = CameraValidState(camera);
		if (comms & 0b10)
		{
			if (!camera->sendPacket(PACKET_FW_BLOCK, FWPacket.data(), FWPacket.size()))
				LOG(LFirmwareUpdate, LWarn, "Failed to send firmware block with offset %d to camera #%u!", offset, camera->id);
			else
				comms = 0;
		}
		if (comms & 0b01)
			mapping[camera->controller] |= 1<<camera->port;
	}

	if (mapping.empty())
		return;

	// Add checksum for direct-to-controller packets
	FWPacket.resize(FIRMWARE_PACKET_HEADER+size+PACKET_CHECKSUM_SIZE);
	calculateForwardPacketChecksum(FWPacket.data(), FIRMWARE_PACKET_HEADER+size, FWPacket.data()+FIRMWARE_PACKET_HEADER+size);

	for (auto &cont : mapping)
	{ // Send packet to all cameras connected to a controller at once
		bool success = comm_submit_control_data(cont.first->comm, COMMAND_OUT_SEND_PACKET,
			(uint16_t)PACKET_FW_BLOCK, (uint16_t)cont.second, FWPacket.data(), (uint16_t)FWPacket.size()) >= 0;
		if (!success)
			LOG(LFirmwareUpdate, LWarn, "Failed to send firmware block with offset %d to controller %d!", offset, cont.first->id);
	}
}

static bool CameraApplyFirmwareUpdate(FirmwareUpdatePlan &update, CameraFirmwareUpdate &camState)
{
	std::vector<uint8_t> FWPacket(FIRMWARE_PACKET_HEADER);
	*(uint16_t*)(FWPacket.data()+0) = update.ID;
	// 8 free bytes for future use

	camState.applyTime = sclock::now();
	camState.lastRequest = sclock::now();
	bool success = camState.camera->sendPacket(PACKET_FW_APPLY, FWPacket.data(), FWPacket.size());
	auto status = camState.camera->firmware->contextualLock();
	if (success)
	{
		status->text = "Applying firmware update...!";
		status->code = FW_STATUS_REQAPPLY;
	}
	else
	{
		LOG(LFirmwareUpdate, LWarn, "Camera %u failed to send firmware apply packet!", camState.camera->id);
		status->text = "Failed to send packet to apply firmware update!";
		status->code = FW_STATUS_ERROR;
	}
	return success;
}

static bool CameraSendFirmwareStatus(FirmwareUpdatePlan &update, TrackingCameraState &camera, FirmwareStatusType type, uint8_t status = 0, uint8_t transfer = 0)
{
	std::vector<uint8_t> FWPacket(FIRMWARE_PACKET_HEADER);
	*(uint16_t*)(FWPacket.data()+0) = update.ID;
	// 1 free bytes for future use
	*(uint8_t*)(FWPacket.data()+3) = (uint8_t)type;
	*(uint8_t*)(FWPacket.data()+4) = status;
	*(uint8_t*)(FWPacket.data()+5) = transfer;
	// 4 free bytes for future use

	bool success = camera.sendPacket(PACKET_FW_STATUS, FWPacket.data(), FWPacket.size());
	if (!success)
		LOG(LFirmwareUpdate, LWarn, "Camera #%u failed to send firmware status packet!", camera.id);
	else
		LOG(LFirmwareUpdate, LDebug, "Camera #%u sending firmware status packet: Type %d, status %d (transfer %d)!", camera.id, type, status, transfer);
	return success;
}

static bool CameraSendFirmwareStatus(FirmwareUpdatePlan &update, CameraFirmwareUpdate &camState, FirmwareStatusType type, uint8_t status = 0, uint8_t transfer = 0)
{
	camState.lastRequest = sclock::now();
	return CameraSendFirmwareStatus(update, *camState.camera, type, status, transfer);
}

static bool CameraSendFirmwareStatus(FirmwareUpdatePlan &update, FirmwareTransferStatus &camTXState, uint8_t transfer = 0)
{
	camTXState.lastRequest = sclock::now();
	return CameraSendFirmwareStatus(update, *camTXState.camera, FW_INQUIRE_TRANSFER, 0, transfer);
}

static bool CameraReceiveFirmwareStatus(FirmwareUpdatePlan &update, CameraFirmwareUpdate &camState, CameraFirmwareUpdateStatus &camStatus, std::vector<uint8_t> &packet)
{
	uint16_t ID = *(uint16_t*)(packet.data()+0);
	uint8_t messageLen = *(uint8_t*)(packet.data()+2);
	FirmwareStatusType type = *(FirmwareStatusType*)(packet.data()+3);
	uint8_t status = *(uint8_t*)(packet.data()+4);
	uint8_t index = *(uint8_t*)(packet.data()+5);
	uint16_t block = *(uint16_t*)(packet.data()+6);
	// 2 free bytes for future use

	if (ID != update.ID)
	{
		LOG(LFirmwareUpdate, LWarn, "Received status packet with invalid firmware ID %d != %d!", ID, update.ID);
		camStatus.text = asprintf_s("Invalid firmware status!");
		camStatus.code = FW_STATUS_ERROR;
		return true;
	}

	std::string message = "";
	if (messageLen > 0 && packet.size() >= FIRMWARE_PACKET_HEADER+messageLen)
		message = std::string(packet.data()+FIRMWARE_PACKET_HEADER, packet.data()+FIRMWARE_PACKET_HEADER+messageLen);

	auto concludeFWUpdate = [&]()
	{
		if (camState.concluded)
			LOG(LFirmwareUpdate, LWarn, "Camera %u will be send another packet to conclude its firmware update!", camState.camera->id);
		// Send acknowledgement back so it can safely clear data and restart
		if (CameraSendFirmwareStatus(update, camState, FW_STATUS_UPDATE, (int)FW_STATUS_CONCLUDED))
			camState.concluded = true;
		else
			LOG(LFirmwareUpdate, LWarn, "Camera %u could not be notified of concluded firmware update!", camState.camera->id);
	};

	if (type == FW_STATUS_UPDATE)
	{
		switch ((FirmwareStatus)status)
		{
		case FW_STATUS_INITIATED:
		{ // Camera accepted firmware update request and is ready to receive transfers
			LOG(LFirmwareUpdate, LInfo, "Camera %u accepted firmware update request, ready to transfer!", camState.camera->id);
			camStatus.text = asprintf_s("Transferring firmware update...");
			camStatus.code = FW_STATUS_INITIATED;
			return true;
		}
		case FW_STATUS_TRANSFERRING:
		{ // Camera sent status (on request) that some transfers are not complete yet
			LOG(LFirmwareUpdate, LInfo, "Camera %u sent status that some transfers are still requiring blocks!", camState.camera->id);
			camStatus.code = FW_STATUS_TRANSFERRING;
			return true;
		}
		case FW_STATUS_TRANSFERRED:
		{ // Camera acknowledged it received all transfers successfully
			LOG(LFirmwareUpdate, LInfo, "Camera %u finished all firmware transfers!", camState.camera->id);
			camStatus.text = asprintf_s("Firmware update transfer finished!");
			camStatus.code = FW_STATUS_TRANSFERRED;
			return true;
		}
		case FW_STATUS_ABORT:
		{ // Camera acknowledged a successful firmware update abort request
			concludeFWUpdate();
			camStatus.text = "Successfully aborted update!";
			camStatus.code = FW_STATUS_ABORT;
			return false;
		}
		case FW_STATUS_ERROR:
		case FW_STATUS_ISSUE:
		{ // Camera encountered an error during transfer (perhaps wrong transfer SHA256 despite correct blocks)
			concludeFWUpdate();
			if (camStatus.code == FW_STATUS_INITIATING)
				camStatus.text = "Failed to initiate update!";
			else if (camStatus.code == FW_STATUS_TRANSFERRING)
				camStatus.text = "Failed transferring update!";
			else if (camStatus.code == FW_STATUS_UPDATING && status == FW_STATUS_ERROR)
				camStatus.text = "Failed to apply update: " + message;
			else if (camStatus.code == FW_STATUS_UPDATING && status == FW_STATUS_ISSUE)
				camStatus.text = "Issue applying update: " + message;
			else // Shouldn't happen, but perhaps we got a message
				camStatus.text = asprintf_s("Unexpected error during stage %d: '%s'", camStatus.code, message.c_str());
			camStatus.code = FW_STATUS_ERROR;
			return false;
		}
		case FW_STATUS_UPDATING:
		{ // Camera confirms it is currently applying the update
			LOG(LFirmwareUpdate, LInfo, "Camera %u is applying the firmware update...", camState.camera->id);
			camStatus.text = "Update is being applied...";
			camStatus.code = FW_STATUS_UPDATING;
			// Reset here just in case camera can't send updated 
			camState.camera->storage.reset();
			camState.camera->config.reset();
			return true;
		}
		case FW_STATUS_UPDATED:
		{ // Camera confirms it has applied the update to disk (but may still be flashing the MCU or rebooting)
			LOG(LFirmwareUpdate, LInfo, "Camera %u successfully applied firmware update!", camState.camera->id);
			concludeFWUpdate();
			camState.camera->storage.reset();
			camState.camera->config.reset();
			if (message.empty()) camStatus.text = "Update applied!";
			else camStatus.text = "Update applied: " + message;
			camStatus.code = FW_STATUS_UPDATED;
			return true;
		}
		default:
			concludeFWUpdate();
			camStatus.text = asprintf_s("Received unknown status %d: '%s'", status, message.c_str());
			camStatus.code = FW_STATUS_ERROR;
			return false;
		}
	}

	if (index < 0 || index >= update.transfers.size())
	{
		LOG(LFirmwareUpdate, LWarn, "Received status packet for invalid transfer!");
		return true;
	}
	auto &transfer = update.transfers[index];
	int c;
	for (c = 0; c < transfer.cameras.size(); c++)
		if (transfer.cameras[c].camera == camState.camera) break;
	if (c >= transfer.cameras.size())
	{
		LOG(LFirmwareUpdate, LWarn, "Received status packet for transfer that has not been set up!");
		return true;
	}
	auto &camTXStatus = transfer.cameras[c];
	FirmwareTXStatus txStatus = (FirmwareTXStatus)status;

	if (type == FW_STATUS_TRANSFER)
	{ // Transfer
		if (txStatus == FW_TX_ERROR)
		{
			LOG(LFirmwareUpdate, LError, "Failed transfer %d!", index);
			camTXStatus.code = txStatus;
			camStatus.code = FW_STATUS_FAILEDTRANSFER;
			camStatus.text = asprintf_s("Firmware update transfer %d failed!", index+1);
			return false;
		}
		else if (txStatus == FW_TX_TRANSFERRED)
		{
			LOG(LFirmwareUpdate, LInfo, "Confirmed successful transfer %d!", index);
			camTXStatus.code = txStatus;
			camStatus.text = asprintf_s("Firmware update transfer %d succeeded!", transfer.index+1);
			return true;
		}
		else if (txStatus == FW_TX_TRANSFERRING)
		{ // Still just transferring
			camTXStatus.code = FW_TX_TRANSFERRING;
			return true;
		}
		else if (txStatus == FW_TX_VERIFYING)
		{ // Verifying completed transfer
			camTXStatus.code = FW_TX_VERIFYING;
			return true;
		}
		LOG(LFirmwareUpdate, LWarn, "Received unknown status %d for transfer %d!!", status, index);
		return true;
	}

	if (type == FW_STATUS_BLOCK)
	{ // Transfer block
		if (block < 0 || block >= transfer.blockCount)
		{
			LOG(LFirmwareUpdate, LWarn, "Received status packet for invalid block!");
			return true;
		}
		if (camTXStatus.blocks[block].result != FW_TX_TRANSFERRED)
		{
			if (txStatus == FW_TX_TRANSFERRED)
				LOG(LFirmwareUpdate, LTrace, "Confirmed successful transfer of block %d for transfer %d! aftter %.1fms!",
					block, index,  dtMS(camTXStatus.blocks[block].sentTime, sclock::now()));
			else if (txStatus == FW_TX_ERROR)
				LOG(LFirmwareUpdate, LDarn, "Failed to transfer block %d for transfer %d, need to retransmit!", block, index);
			else
				LOG(LFirmwareUpdate, LWarn, "Received unknown status %d for block %d of transfer %d!!", status, block, index);
			camTXStatus.blocks[block].result = txStatus; 
			if (txStatus == FW_TX_TRANSFERRED)
				camTXStatus.progress++;
			CameraShowTransferStatus(camStatus, camTXStatus, transfer);
		}
		else
		{ // Status packet might have gotten extremely delayed
			LOG(LFirmwareUpdate, LDarn, "Received redundant status %d for block %d of transfer %d!!", status, block, index);
		}
		return true;
	}

	LOG(LFirmwareUpdate, LWarn, "Received invalid status type %d with status %d, block %d, transfer %d!!", type, status, block, index);
	return true;
}

static void UpdateCameraStatus(FirmwareUpdatePlan &update, CameraFirmwareUpdate &camState)
{
	bool camHasComms = camState.camera->hasComms();
	auto camStatus = camState.camera->firmware->contextualLock();
	if (camState.concluded && !camStatus->packets.empty())
		LOG(LFirmwareUpdate, LWarn, "Received firmware update packet from camera after it has already concluded!");
	if (!camHasComms && !camStatus->packets.empty())
	{ // Controller has not sent status-packet yet that camera is connected
		// Can either upend the "don't send packets when camera is not connected" protection or just delay parsing until it is connected
		LOG(LFirmwareUpdate, LDarn, "Received firmware update packet from camera without active comms! Response might not arrive!");
	}
	
	bool abort = false;
	for (auto &packet : camStatus->packets)
	{ // Read and apply status messages from camera
		if (!CameraReceiveFirmwareStatus(update, camState, *camStatus, packet))
		{
			abort = true;
			break;
		}
		camStatus->lastActivity = sclock::now();
		camState.lastRequest = sclock::now();
	}
	camStatus->packets.clear();
	if (!abort)
	{ // Check for activity timeout
		abort = true;
		if (camStatus->code == FW_STATUS_INITIATING && dtMS(camStatus->lastActivity, sclock::now()) > 1000)
			camStatus->text = asprintf_s("Firmware update request timed out!");
		else if (camStatus->code == FW_STATUS_TRANSFERRING && dtMS(camStatus->lastActivity, sclock::now()) > 1000)
			camStatus->text = asprintf_s("Firmware update timed out during transfer!");
		else if (camStatus->code == FW_STATUS_REQAPPLY && dtMS(camStatus->lastActivity, sclock::now()) > 1000)
			camStatus->text = asprintf_s("Firmware update timed out requesting to apply the update!");
		else if (camStatus->code == FW_STATUS_UPDATING && dtMS(camStatus->lastActivity, sclock::now()) > 30000)
			camStatus->text = asprintf_s("Firmware update timed out applying the update!");
		else
			abort = false;
		if (abort) camStatus->code = FW_STATUS_ERROR;
	}
	if (!abort)
	{ // Re-send messages in case a status packet from camera got dropped
		camState.status = camStatus->code;
		auto unlock = camStatus.scopedUnlock();
		if (camState.status == FW_STATUS_INITIATING && dtMS(camState.setupTime, sclock::now()) > 100)
			abort = !CameraInitiateFirmwareUpdate(update, camState);
		else if (camState.status == FW_STATUS_TRANSFERRING && dtMS(camState.lastRequest, sclock::now()) > 200)
			abort = !CameraSendFirmwareStatus(update, camState, FW_INQUIRE_UPDATE);
		else if (camState.status == FW_STATUS_REQAPPLY && dtMS(camState.applyTime, sclock::now()) > 100)
			abort = !CameraApplyFirmwareUpdate(update, camState);
		else if (camState.status == FW_STATUS_UPDATING && dtMS(camState.lastRequest, sclock::now()) > 100)
		{ // Send a lot of inquiries to allow it to verify comms work if MCU got updated
			CameraSendFirmwareStatus(update, camState, FW_INQUIRE_UPDATE);
		}
		else if (camState.status != FW_STATUS_NONE && camState.status != FW_STATUS_INITIATING && dtMS(camState.lastRequest, sclock::now()) > 2000)
		{ // This one is not required, just to prevent a timeout in cameras that are waiting to apply the update if some cameras take significantly longer
			CameraSendFirmwareStatus(update, camState, FW_INQUIRE_UPDATE);
		}
	}
	if (abort)
	{
		LOG(LFirmwareUpdate, LWarn, "Camera %u: %s", camState.camera->id, camStatus->text.c_str());
		for (int i = 0; i < update.transfers.size(); i++)
			std::erase_if(update.transfers[i].cameras, [&](auto&camStat){ return camStat.camera == camState.camera; });
	}
	camState.status = camStatus->code;
}


/**
 * General firmware update process
 */

static void ReportFirmwareUpdateError(FirmwareUpdateRef &updateRef, std::string error)
{
	LOG(LFirmwareUpdate, LError, "Firmware Update failed: %s", error.c_str());
	auto status = updateRef->contextualLock();
	status->text = error;
	status->code = FW_STATUS_ERROR;
	status->concluded = true;
}

static void SwitchToTransfer(FirmwareUpdatePlan &update, FirmwareTransfer &transfer)
{
	if (transfer.cameras.empty()) return;
	for (auto &camTXStatus : transfer.cameras)
	{
		auto camStatus = camTXStatus.camera->firmware->contextualLock();
		CameraShowTransferStatus(*camStatus, camTXStatus, transfer);
	}
	auto status = update.status->contextualLock();
	LOG(LFirmwareUpdate, LInfo, "Starting firmware transfer %d/%d", transfer.index+1, (int)update.transfers.size());
	status->text = asprintf_s("Firmware transfer %d/%d", transfer.index+1, (int)update.transfers.size());
	status->code = FW_STATUS_TRANSFERRING;
}

static bool UpdateTransferStatus(FirmwareUpdatePlan &update, FirmwareTransfer &transfer)
{
	bool needsTransferring = false;
	for (auto &camTXStatus : transfer.cameras)
	{ // Restart failed transfers incase we ever allow revisiting them
		if (camTXStatus.code == FW_TX_TRANSFERRING)
		{ // Waiting for camera to finish a firmware transfer
			if (dtMS(camTXStatus.lastRequest, sclock::now()) > 100)
				CameraSendFirmwareStatus(update, camTXStatus, transfer.index);
			needsTransferring = true;
		}
		if (camTXStatus.code == FW_TX_QUEUED)
		{ // May have been an error before (once we allow restarting from erroneous transfers), so clear everything
			LOG(LFirmwareUpdate, LInfo, "Starting to transmit transfer %d with %d blocks to camera %u!", transfer.index, transfer.blockCount, camTXStatus.camera->id);
			camTXStatus.code = FW_TX_TRANSFERRING;
			camTXStatus.progress = 0;
			camTXStatus.blocks.clear();
			camTXStatus.blocks.resize(transfer.blockCount);
			needsTransferring = true;
		}
	}
	return needsTransferring;
}

static bool InitFirmwareUpdatePlan(FirmwareUpdatePlan &update)
{
	if (!update.status) return false;

	update.ID = std::max(1, rand()%(256*256));

	if (update.transfers.empty())
	{
		ReportFirmwareUpdateError(update.status, asprintf_s("Nothing to apply in firmware file!"));
		return false;
	}
	for (int i = 0; i < update.transfers.size(); i++)
	{
		auto &transfer = update.transfers[i];
		transfer.index = i;
		transfer.blockCount = (transfer.data.size()+BLOCK_SIZE-1)/BLOCK_SIZE;
		if (transfer.data.size() > FIRMWARE_MAX_TRANSFER_SIZE)
		{
			ReportFirmwareUpdateError(update.status, asprintf_s("Firmware file %d of size %dB exceeds limit!", i+1, (int)transfer.data.size()));
			return false;
		}
		if (transfer.sign.size() != update.signSize)
		{
			ReportFirmwareUpdateError(update.status, asprintf_s("Firmware file %d has invalid signature size of %d (expected %d)!", i+1, (int)transfer.sign.size(), update.signSize));
			return false;
		}
		// TODO: Verify SHA256
	}
	return true;
}

static void HandleFirmwareTransfer(FirmwareUpdatePlan &update, FirmwareTransfer &transfer)
{
	thread_local std::vector<int> camerasSendTX;
	camerasSendTX.clear();
	int sentCount = 0, waitingCount = 0;
	int earliestBlock = transfer.blockCount;
	for (int b = update.blockStart; b < transfer.blockCount; b++)
	{
		bool awaitingBlockStatus = false; // At least one camera has not sent a status for block yet
		for (int i = 0; i < transfer.cameras.size(); i++)
		{
			auto &camTXStatus = transfer.cameras[i];
			if (camTXStatus.code != FW_TX_TRANSFERRING) continue;
			auto &block = camTXStatus.blocks[b];
			if (block.result == FW_TX_TRANSFERRED) continue;
			earliestBlock = std::min(earliestBlock, b);
			if (block.result == FW_TX_TRANSFERRING && dtMS(block.sentTime, sclock::now()) < 200)
			{ // Still waiting for block status
				awaitingBlockStatus = true;
				continue;
			}
			if (block.result == FW_TX_TRANSFERRING)
				LOG(LFirmwareUpdate, LDarn, "Re-transmiting transfer %d's block %d to camera %u after no response for %.2fms!", transfer.index, b, camTXStatus.camera->id, dtMS(block.sentTime, sclock::now()));
			else
			 	LOG(LFirmwareUpdate, LTrace, "Transmiting transfer %d's block %d to camera %u!", transfer.index, b, camTXStatus.camera->id);
			// Send block to camera
			camerasSendTX.push_back(i);
			camTXStatus.lastRequest = sclock::now();
			block.sentTime = sclock::now();
			block.result = FW_TX_TRANSFERRING;
		}
		if (awaitingBlockStatus)
			waitingCount++;
		if (!camerasSendTX.empty())
		{ // Send block to one or more cameras
			CamerasSendFirmwareBlock(update, transfer, camerasSendTX, b);
			camerasSendTX.clear();
			sentCount++;
		}
		if (sentCount >= MAX_SEND_AT_ONCE) break;
		if (waitingCount >= MAX_WAITING_COUNT) break;
	}
	update.blockStart = earliestBlock;
}

static void ExecuteFirmwareUpdatePlan(FirmwareUpdatePlan &update)
{
	LOG(LFirmwareUpdate, LInfo, "Updating firmware of %d cameras!", (int)update.cameras.size());

	while (!update.abort.stop_requested())
	{
		// Update camera transfer status with newest communication status
		// Will read camera status packets and handle timeouts
		std::array<int, FW_STATUS_MAX> cameraStatus{};
		for (auto &camState : update.cameras)
		{
			UpdateCameraStatus(update, camState);
			cameraStatus[camState.status]++;
		}

		if (cameraStatus[FW_STATUS_NONE])
		{ // Initiate firmware update by sending setup packet to cameras
			for (auto &camState : update.cameras)
			{
				if (camState.status == FW_STATUS_NONE)
					CameraInitiateFirmwareUpdate(update, camState);
			}
			auto status = update.status->contextualLock();
			status->text = "Setting up cameras...";
			status->code = FW_STATUS_INITIATING;
		}
		else if (cameraStatus[FW_STATUS_INITIATING])
		{ // Waiting for all cameras to initiate the firmware update
		}
		else if (cameraStatus[FW_STATUS_INITIATED])
		{ // Start transferring data to all cameras (that initiated the firmware update) at once
			for (auto &camState : update.cameras)
			{
				auto status = camState.camera->firmware->contextualLock();
				if (camState.status != FW_STATUS_INITIATED) continue;
				LOG(LFirmwareUpdate, LInfo, "Setting up firmware transfers for camera %u!", camState.camera->id);
				status->code = FW_STATUS_TRANSFERRING;
				status->lastActivity = sclock::now();
				// Enter transfers that camera needs
				for (auto &fw : camState.transfers)
					update.transfers[fw.first].cameras.emplace_back(camState.camera);
			}
			update.transferIndex = 0;
			update.blockStart = 0;
			SwitchToTransfer(update, update.transfers[update.transferIndex]);
		}
		else if (cameraStatus[FW_STATUS_TRANSFERRING])
		{ // Transfer data to all cameras in lockstep (to optimise data transfer through controller)
			if (!UpdateTransferStatus(update, update.transfers[update.transferIndex]))
			{ // Transfer is done
				update.transferIndex = (update.transferIndex + 1) % update.transfers.size();
				update.blockStart = 0;
				if (!UpdateTransferStatus(update, update.transfers[update.transferIndex]))
				{ // May be waiting only for update status packet, with all individual transfers done
					std::this_thread::sleep_for(std::chrono::milliseconds(50));
					continue;
				}
				SwitchToTransfer(update, update.transfers[update.transferIndex]);
			}
			HandleFirmwareTransfer(update, update.transfers[update.transferIndex]);
		}
		else if (cameraStatus[FW_STATUS_TRANSFERRED])
		{ // No camera is transferring anymore, tell cameras that finished their transfers to apply the firmware update
			// NOTE: May still have individual transfers whose transferred status packets got lost, but this is not a problem in practice
			for (auto &camState : update.cameras)
			{
				if (camState.status == FW_STATUS_TRANSFERRED)
				{
					LOG(LFirmwareUpdate, LDebug, "Camera %u has completed all transfers, applying firmware update!\n", camState.camera->id);
					CameraApplyFirmwareUpdate(update, camState);
				}
			}
			LOG(LFirmwareUpdate, LInfo, "Applying firmware update...");
			auto status = update.status->contextualLock();
			status->text = "Applying firmware update...";
			status->code = FW_STATUS_UPDATING;
		}
		else if (cameraStatus[FW_STATUS_REQAPPLY])
		{ // Wait for all cameras to respond to the firmware application request
		}
		else if (cameraStatus[FW_STATUS_UPDATING])
		{ // Wait for all cameras to finish applying the firmware update
		}
		else if (cameraStatus[FW_STATUS_UPDATED])
		{ // At least some cameras succeeded updating
			auto status = update.status->contextualLock();
			status->text = "Firmware update finished!";
			status->code = FW_STATUS_UPDATED;
			break;
		}
		else
		{ // Every camera has either updated, or failed (error, abort, invalid, failedtransfer, etc.)
			auto status = update.status->contextualLock();
			status->text = "Firmware update concluded.";
			status->code = FW_STATUS_ERROR;
			break;
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(SEND_INTERVAL_MS));
	}

	if (update.abort.stop_requested())
	{
		LOG(LFirmwareUpdate, LWarn, "Firmware Update aborted by the user!");
		update.status->contextualLock()->text = "Aborting Firmware Update...";

		TimePoint_t sendTime, abortTime = sclock::now();
		int waiting = 0;
		do
		{
			if (waiting == 0 || dtMS(sendTime, sclock::now()) > 2000)
			{ // Tell cameras that haven't concluded already about the abort
				sendTime = sclock::now();
				for (auto &camState : update.cameras)
				{
					if (camState.status == FW_STATUS_NONE || camState.status == FW_STATUS_INITIATING)
						camState.concluded = true;
					if (camState.concluded) continue;
					CameraSendFirmwareStatus(update, camState, FW_STATUS_UPDATE, (uint8_t)FW_STATUS_ABORT);
				}
			}

			// Wait for cameras to respond to abort request
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
			waiting = 0;
			for (auto &camState : update.cameras)
			{
				UpdateCameraStatus(update, camState);
				if (!camState.concluded) waiting++;
			}
		}
		while (waiting && dtMS(abortTime, sclock::now()) < 10000);

		for (auto &camState : update.cameras)
		{
			if (camState.concluded) continue;
			auto camStatus = camState.camera->firmware->contextualLock();
			camStatus->text = asprintf_s("Failed to properly abort firmware update!");
			camStatus->code = FW_STATUS_ERROR;
		}

		auto status = update.status->contextualLock();
		status->text = "Firmware Update has been aborted!";
		status->code = FW_STATUS_ABORT;
		status->concluded = true;
	}
	else
	{ // Ensure status reflects that we're exiting
		auto status = update.status->contextualLock();
		assert(status->code == FW_STATUS_UPDATED || status->code == FW_STATUS_ERROR || status->code == FW_STATUS_ABORT);
		status->concluded = true;
	}

	// Notify cameras that firmware update is ending so they may clean up
	for (auto &camState : update.cameras)
	{
		if (camState.concluded) continue;
		LOG(LFirmwareUpdate, LWarn, "Camera %s (#%u) was not cleaned up automatically!", camState.camera->label.c_str(), camState.camera->id);
		CameraSendFirmwareStatus(update, camState, FW_STATUS_UPDATE, (uint8_t)FW_STATUS_CONCLUDED);
	}

	LOG(LFirmwareUpdate, LInfo, "Exited firmware update thread!");
}


/**
 * Different firmware update plans
 */

static FirmwareTransferType GetFirmwareType(const std::string &firmware, const FirmwareTag &tag)
{
	if (firmware.ends_with(".tgz") || firmware.ends_with(".tar.gz"))
	{
		if (tag.valid && tag.type != FW_TAG_CAM_SBC_PKG)
			return FW_TX_TYPE_UNKNOWN; // Tagged but unexpected type;
		return FW_TX_TYPE_SBC_PKG;
	}
	else if (firmware.ends_with(".bin"))
	{
		if (tag.valid && tag.type != FW_TAG_CAM_MCU_BIN)
			return FW_TX_TYPE_UNKNOWN; // Tagged but unexpected type;
		return FW_TX_TYPE_MCU_BIN;
	}
	else if (firmware.ends_with(".tcz"))
	{
		return FW_TX_TYPE_PACKAGE;
	}
	else if (firmware.ends_with(".img") || firmware.ends_with(".img.gz"))
	{
		return FW_TX_TYPE_OSIMAGE;
	}
	else if (firmware.ends_with(".zip"))
	{
		if (tag.valid && tag.type == FW_TAG_CAM_UPDATE)
			return FW_TX_TYPE_UPDATE;
		if (tag.valid && tag.type == FW_TAG_CAM_ARCHIVE)
			return FW_TX_TYPE_ARCHIVE;
		return FW_TX_TYPE_ARCHIVE;
	}
	return FW_TX_TYPE_UNKNOWN;
}

FirmwareUpdateRef PrepareFirmwareUpdate(std::string firmwareFile)
{
	FirmwareUpdateRef updateStatus = std::make_shared<Synchronised<FirmwareUpdateStatus>>();

	std::filesystem::path firmware(firmwareFile);
	if (!std::filesystem::exists(firmware))
	{
		ReportFirmwareUpdateError(updateStatus, asprintf_s("Firmware file '%s' not found!", firmwareFile.c_str()));
		return updateStatus;
	}

	std::ifstream fs(firmware, std::ios::binary);
	if (!fs.is_open())
	{
		ReportFirmwareUpdateError(updateStatus, asprintf_s("Cannot read firmware file '%s'!", firmwareFile.c_str()));
		return updateStatus;
	}
	fs.seekg(0, std::ios::end);
	std::size_t fwSize = fs.tellg();
	if (fwSize > 1000000000)
	{
		ReportFirmwareUpdateError(updateStatus, asprintf_s("Firmware file '%s' of size %dMB exceeds limit of 1GB!", firmwareFile.c_str(), (int)(fwSize/1000000)));
		return updateStatus;
	}
	// Read file data, including any tag
	std::vector<uint8_t> firmwareData(fwSize);
	fs.seekg(0);
	fs.read((char*)firmwareData.data(), firmwareData.size());
	if (fs.fail())
	{
		ReportFirmwareUpdateError(updateStatus, asprintf_s("Failed to read full data of firmware file: %s (%d)!", strerror(errno), errno));
		return updateStatus;
	}

	// Begin to build update plan
	std::unique_ptr<FirmwareUpdatePlan> update = std::make_unique<FirmwareUpdatePlan>();
	update->status = updateStatus;
	update->abort = updateStatus->contextualLock()->abort.get_token();
	update->flags = FW_FLAGS_NONE;

	auto handleFirmwareFile = [&](const std::string &firmwareFile, std::vector<uint8_t> &data)
	{
		auto handleFirmwareFile_impl = [&](const std::string &firmwareFile, std::vector<uint8_t> &data, auto &handleFile) -> bool
		{
			// Some firmware files may be tagged. Not required, but provides meta info
			FirmwareTag tag = ReadFirmwareTag(data.data(), data.size());

			// Determine transfer type from file name and, if available, tag
			FirmwareTransferType type = GetFirmwareType(firmwareFile, tag);
			switch (type)
			{
			case FW_TX_TYPE_SBC_PKG:
				update->flags = (FirmwareUpdateFlags)(update->flags | FW_REQUIRE_REBOOT);
				update->transfers.emplace_back(FW_TX_TYPE_SBC_PKG);
				break;
			case FW_TX_TYPE_MCU_BIN:
				update->flags = (FirmwareUpdateFlags)(update->flags | FW_FLASH_MCU);
				update->transfers.emplace_back(FW_TX_TYPE_MCU_BIN);
				break;
			case FW_TX_TYPE_PACKAGE:
				ReportFirmwareUpdateError(updateStatus, asprintf_s("Uploading system packages is not yet supported!"));
				return false;
			case FW_TX_TYPE_OSIMAGE:
				ReportFirmwareUpdateError(updateStatus, asprintf_s("Uploading OS image is not yet supported!"));
				return false;
			case FW_TX_TYPE_ARCHIVE:
			{
				mz_zip_archive zip_archive = {};
				if (!mz_zip_reader_init_mem(&zip_archive, data.data(), data.size(), 0))
				{
					ReportFirmwareUpdateError(updateStatus, asprintf_s("Failed to initialise ZIP reader!"));
					return false;
				}
				for (int i = 0; i < mz_zip_reader_get_num_files(&zip_archive); i++)
				{
					mz_zip_archive_file_stat file_stat = {};
					if (!mz_zip_reader_file_stat(&zip_archive, i, &file_stat))
					{
						ReportFirmwareUpdateError(updateStatus, asprintf_s("Failed to parse ZIP file #%d!", i+1));
						mz_zip_reader_end(&zip_archive);
						return false;
					}

					bool isDir = mz_zip_reader_is_file_a_directory(&zip_archive, i);
					LOG(LFirmwareUpdate, LInfo, "FW File: \"%s\", Comment: \"%s\", Uncompressed size: %u, Compressed size: %u, Is Dir: %u",
						file_stat.m_filename, file_stat.m_comment, (unsigned int)file_stat.m_uncomp_size, (unsigned int)file_stat.m_comp_size, isDir);
					if (isDir) continue;

					if (!file_stat.m_is_supported)
					{
						ReportFirmwareUpdateError(updateStatus, asprintf_s("ZIP file includes unsupported file #%d: %s!", i+1, file_stat.m_filename));
						mz_zip_reader_end(&zip_archive);
						return false;
					}

					std::vector<uint8_t> fileData(file_stat.m_uncomp_size);
					if (!mz_zip_reader_extract_to_mem(&zip_archive, i, fileData.data(), fileData.size(), 0))
					{
						ReportFirmwareUpdateError(updateStatus, asprintf_s("Failed to extract ZIP file #%d: %s!", i+1, file_stat.m_filename));
						mz_zip_reader_end(&zip_archive);
						return false;
					}

					if (!handleFile(file_stat.m_filename, fileData, handleFile))
						return false;
				}
				mz_zip_reader_end(&zip_archive);
				return true;
			}
			case FW_TX_TYPE_UPDATE:
				// TODO: Read zipped folder with json describing full update plan
				// Keep as one transfer for cameras that support it, but split it for those that don't
				// Intended to support signed firmware, etc., moving all this logic to the camera
				ReportFirmwareUpdateError(updateStatus, asprintf_s("Uploading update packages is not yet supported!"));
				return false;
			case FW_TX_TYPE_FILE:
			case FW_TX_TYPE_UNKNOWN:
				if (firmwareFile.ends_with(".lst") && firmwareFile.find('/') == std::string::npos)
				{ // Package list file, for system changes / maintenance
					update->transfers.emplace_back("/mnt/mmcblk0p2/tce/" + firmwareFile);
					break;
				}
				ReportFirmwareUpdateError(updateStatus, asprintf_s("Cannot upload unidentified file!"));
				return false;
			}

			// Finish setting up file transfer
			FirmwareTransfer &transfer = update->transfers.back();
			transfer.data = std::move(data);
			transfer.tag = std::move(tag);

			// Calculate SHA256 of file
			SHA256 sha;
			sha.add(transfer.data.data(), transfer.data.size());
			sha.getHash(transfer.sha256);
			LOG(LFirmwareUpdate, LDebug, "Calculated SHA256 for firmware file as %s", sha.getHash().c_str());

			return true;
		};
		return handleFirmwareFile_impl(firmwareFile, data, handleFirmwareFile_impl);
	};

	if (!handleFirmwareFile(firmwareFile, firmwareData))
		return updateStatus;

	// Check and init update plan
	if (!InitFirmwareUpdatePlan(*update))
		return updateStatus;

	{
		auto status = updateStatus->contextualLock();
		status->text = "Preparing firmware update...";
		status->code = FW_STATUS_NONE;
		status->update = std::move(update);
	}

	return updateStatus;
}

bool FindUpdateConflicts(const FirmwareUpdateRef &updateRef, const TrackingCameraState &camera, std::vector<std::string> &conflicts)
{
	auto updateStatus = updateRef->contextualRLock();
	if (!updateStatus->update) return true;

	struct
	{
		int options, match, compat;
		std::string compatStr, descStr;
	} sbc = {}, mcu = {};
	auto match = [](auto &opt, const FirmwareTag &tag, bool verify, const std::string &compatStr, const std::string &descStr)
	{
		if (verify && tag.compatStr == compatStr && tag.descStr == descStr)
		{ // Perfect match
			opt.match++;
			opt.compatStr = tag.compatStr;
			opt.descStr = tag.descStr;
		}
		else if (verify && tag.compatStr == compatStr && opt.match == 0)
		{ // At least compatible
			opt.compat++;
			opt.compatStr = tag.compatStr;
			opt.descStr = tag.descStr;
		}
		else if (opt.options == 1)
		{ // Completely unverified, only of interest if this is the only option
			opt.compatStr = tag.compatStr;
			opt.descStr = tag.descStr;
		}
	};

	const CameraStoredInfo &info = camera.storage.info;
	bool verifySBC = camera.storage.receivedInfo;
	bool verifyMCU = (camera.storage.receivedInfo || camera.storage.receivedMCUInfo) && info.mcuFWVersion.num != 0;
	for (auto &transfer : updateStatus->update->transfers)
	{
		if (transfer.header.type == FW_TX_TYPE_SBC_PKG)
		{
			sbc.options++;
			if (transfer.tag.valid)
				match(sbc, transfer.tag, verifySBC, info.sbcFWCompatibility, info.sbcFWDescriptor);
		}
		if (transfer.header.type == FW_TX_TYPE_MCU_BIN)
		{
			mcu.options++;
			if (transfer.tag.valid)
				match(mcu, transfer.tag, verifyMCU, info.mcuFWCompatibility, info.mcuFWDescriptor);
		}
	}

	if (!camera.storage.receivedInfo)
	{
		conflicts.push_back(asprintf_s("Camera #%u received no info packet to validate compatibility!", camera.id));
		return sbc.options > 1 || mcu.options > 1;
	}

	if (mcu.options > 0 && !verifyMCU)
	{ // May be bricked or not installed at all
		conflicts.push_back(asprintf_s("Camera #%u could not connect to MCU, cannot validate compatibility!", camera.id));
		if (mcu.options > 1)
		{
			conflicts.push_back(asprintf_s("Cannot automatically select firmware update from %d options!", mcu.options));
			conflicts.push_back("You may be able to manually select the correct firmware from the archive.");
			return true;
		}
	}

	bool blocking = false;
	auto judge = [&conflicts, &blocking](auto &opt, const char *str, const std::string &compatStr, const std::string &descStr)
	{
		if (opt.match == 0 && opt.compat == 1)
		{
			conflicts.push_back(asprintf_s("%s Firmware Descriptor '%s' differs from '%s' on camera!", str, opt.descStr.c_str(), descStr.c_str()));
		}
		if (opt.match == 0 && opt.compat == 0 && opt.options == 1)
		{
			if (opt.descStr.empty() && opt.compatStr.empty())
				conflicts.push_back(asprintf_s("Untagged %s Update may not be compatible with '%s'!", str, compatStr.c_str()));
			else
			{
				conflicts.push_back(asprintf_s("%s Update for '%s' may not be compatible with '%s'!", str, opt.compatStr.c_str(), compatStr.c_str()));
				if (opt.descStr != descStr)
					conflicts.push_back(asprintf_s("%s Firmware Descriptor '%s' also differs from '%s' on camera!", str, opt.descStr.c_str(), descStr.c_str()));
			}
		}
		if (opt.match == 0 && opt.compat == 0 && opt.options > 1)
		{
			conflicts.push_back(asprintf_s("Found no compatible %s Update among %d options, cannot automatically select!", str, opt.options));
			blocking = true;
		}
		if (opt.compat > 1)
		{
			conflicts.push_back(asprintf_s("Found %d compatible %s Firmware options, should not happen!", opt.compat, str));
			blocking = true;
		}
		if (opt.match > 1)
		{
			conflicts.push_back(asprintf_s("Found %d matching %s Firmware options, should not happen!", opt.match, str));
			blocking = true;
		}
	};
	if (sbc.options > 0 && sbc.match != 1)
		judge(sbc, "SBC", info.sbcFWCompatibility, info.sbcFWDescriptor);
	if (mcu.options > 0 && mcu.match != 1)
		judge(mcu, "MCU", info.mcuFWCompatibility, info.mcuFWDescriptor);
	return blocking;
}

static void CameraSelectFirmwareTransfers(const FirmwareUpdatePlan &update, CameraFirmwareUpdate &camState)
{
	const CameraStoredInfo &info = camState.camera->storage.info;
	struct { int matching = -1, compat = -1, any = -1; } sbc = {}, mcu = {};
	auto match = [](auto &opt, const FirmwareTag &tag, int i, const std::string &compatStr, const std::string &descStr)
	{
		if (tag.compatStr == compatStr && tag.descStr == descStr)
			opt.matching = i; // Perfect match
		else if (tag.compatStr == compatStr)
			opt.compat = i; // At least compatible
		else
			opt.any = i; // Completely unverified, only of interest if this is the only option
	};
	auto select = [](auto &opt)
	{
		if (opt.matching >= 0) return opt.matching;
		else if (opt.compat >= 0) return opt.compat;
		else if (opt.any >= 0) return opt.any;
	};
	for (int i = 0; i < update.transfers.size(); i++)
	{
		auto &transfer = update.transfers[i];
		// May choose to not send this transfer to camera
		if (transfer.header.type == FW_TX_TYPE_SBC_PKG)
			match(sbc, transfer.tag, i, info.sbcFWCompatibility, info.sbcFWDescriptor);
		else if (transfer.header.type == FW_TX_TYPE_MCU_BIN)
			match(mcu, transfer.tag, i, info.mcuFWCompatibility, info.mcuFWDescriptor);
		else // Accept all others as-is (though camera might not support them)
			camState.transfers.insert_or_assign(i, update.transfers[i].header);
	}
	// Append selected SBC & MCU firmwares
	int sbcFW = select(sbc);
	int mcuFW = select(mcu);
	if (info.fwUpdateCaps >= FW_CAPS_BASIC_TYPES)
	{ // Camera supports SBC_PKG and MCU_BIN transfer types, send as-is
		camState.transfers.insert_or_assign(sbcFW, update.transfers[sbcFW].header);
		camState.transfers.insert_or_assign(mcuFW, update.transfers[mcuFW].header);
	}
	else
	{ // Camera only supports FILE transfers, convert to legacy paths
		camState.transfers.insert_or_assign(sbcFW, FirmwareTransferHeader("/mnt/mmcblk0p2/tce/mydata.tgz"));
		camState.transfers.insert_or_assign(mcuFW, FirmwareTransferHeader("/mnt/mmcblk0p2/tce/TrackingCameraMCU.bin"));
	}
}

bool CamerasUpdateFirmware(std::vector<std::shared_ptr<TrackingCameraState>> &cameras, FirmwareUpdateRef &updateRef)
{
	std::unique_ptr<FirmwareUpdatePlan> update = std::move(updateRef->contextualLock()->update);

	// Add cameras to update plan
	for (int i = 0; i < cameras.size(); i++)
	{
		if (!CameraValidState(cameras[i])) continue;
		if (cameras[i]->firmware) continue;
		cameras[i]->firmware = std::make_shared<Synchronised<CameraFirmwareUpdateStatus>>();
		auto camStatus = cameras[i]->firmware->contextualLock();
		camStatus->ID = update->ID;
		camStatus->lastActivity = sclock::now();
		update->cameras.push_back(cameras[i]);
		CameraSelectFirmwareTransfers(*update, update->cameras.back());
	}

	if (update->cameras.empty())
	{
		ReportFirmwareUpdateError(updateRef, asprintf_s("No camera was ready to receive a firmware update!"));
		return false;
	}

	{
		auto status = updateRef->contextualLock();
		status->text = "Starting firmware update...";
		status->code = FW_STATUS_INVALID;
	}

	threadPool.push([](int id, std::unique_ptr<FirmwareUpdatePlan> &update)
	{
		ExecuteFirmwareUpdatePlan(*update);
	}, std::move(update));

	return true;
}

bool CameraCheckFirmwareFile(const std::string &firmwareFile, std::string &firmwareDescriptor)
{
	std::filesystem::path firmware(firmwareFile);
	if (!std::filesystem::exists(firmware))
	{
		firmwareDescriptor = "Missing Firmware File";
		return false;
	}

	std::ifstream fs(firmware, std::ios::binary);
	if (!fs.is_open())
	{
		firmwareDescriptor = "Inaccessible Firmware File";
		return false;
	}

	// Some firmware files may be tagged. Not required, but provides meta info
	FirmwareTag tag = ReadFirmwareTag(fs);

	// Determine transfer type from file name and, if available, tag
	FirmwareTransferType type = GetFirmwareType(firmwareFile, tag);
	std::string tagStr = "";
	if (tag.valid)
	{
		tagStr = asprintf_s("v%d.%d.%d (Build %.2x, %s, %s)",
			tag.version.major, tag.version.minor, tag.version.patch,
			tag.version.build, tag.descStr.c_str(), tag.compatStr.c_str());
	}
	switch (type)
	{
	case FW_TX_TYPE_SBC_PKG:
		if (tag.valid)
			firmwareDescriptor = asprintf_s("Camera SBC %s", tagStr.c_str());
		else
		 	firmwareDescriptor = asprintf_s("Untagged Package '%s'", firmware.filename().generic_string().c_str());
		return true;
	case FW_TX_TYPE_MCU_BIN:
		if (tag.valid)
			firmwareDescriptor = asprintf_s("Camera MCU %s", tagStr.c_str());
		else if (tag.tagVersion != 0)
		 	firmwareDescriptor = asprintf_s("Unreadable Tag (%d): '%s'", tag.tagVersion, firmware.filename().generic_string().c_str());
		else
		 	firmwareDescriptor = asprintf_s("Untagged Binary '%s'", firmware.filename().generic_string().c_str());
		return true;
	case FW_TX_TYPE_PACKAGE:
		firmwareDescriptor = asprintf_s("PiCore Package %s", firmware.filename().generic_string().c_str());
		return false;
	case FW_TX_TYPE_OSIMAGE:
		firmwareDescriptor = asprintf_s("OS Image %s", firmware.filename().generic_string().c_str());
		return false;
	case FW_TX_TYPE_ARCHIVE:
	case FW_TX_TYPE_UPDATE:
		if (tag.valid)
			firmwareDescriptor = asprintf_s("Camera Update v%d.%d.%d (%s)",
				tag.version.major, tag.version.minor, tag.version.patch, tag.descStr.c_str());
		else
		 	firmwareDescriptor = asprintf_s("Untagged Update '%s'", firmware.filename().generic_string().c_str());
		return type == FW_TX_TYPE_ARCHIVE;
	case FW_TX_TYPE_FILE:
	case FW_TX_TYPE_UNKNOWN:
	default:
		if (tag.valid && tag.type == FW_TAG_CONT_MCU_BIN)
			firmwareDescriptor = "Invalid Binary (Controller FW)";
		firmwareDescriptor = asprintf_s("Invalid file '%s'", firmware.filename().generic_string().c_str());
		return false;
	}
}