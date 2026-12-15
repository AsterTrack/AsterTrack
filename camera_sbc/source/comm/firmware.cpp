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

#include "firmware.hpp"
#include "state.hpp"
#include "comm.hpp"
#include "mcu/mcu.hpp"

#include "hash/sha256.hpp"
#include "ctpl/ctpl.hpp"

#include <fstream>
#include <filesystem>
#include <thread>
#include <unistd.h>

extern ctpl::thread_pool threadPool;

const FirmwareUpdateCapabilities fwUpdateCapabilities = FW_CAPS_BASIC_TYPES;

static void SendFirmwareStatusPacket(TrackingCameraState &state, CommState &comm, uint8_t type, uint8_t status, uint8_t transfer = 0, uint16_t block = 0, std::string message = "")
{
	std::vector<uint8_t> FWPacket(FIRMWARE_PACKET_HEADER + message.size());
	*(uint16_t*)(FWPacket.data()+0) = state.firmware.ID;
	*(uint8_t*)(FWPacket.data()+2) = message.size();
	*(uint8_t*)(FWPacket.data()+3) = type;
	*(uint8_t*)(FWPacket.data()+4) = status;
	*(uint8_t*)(FWPacket.data()+5) = transfer;
	*(uint16_t*)(FWPacket.data()+6) = block;
	// 2 free bytes for future use
	if (message.size() > 0)
		memcpy(FWPacket.data()+FIRMWARE_PACKET_HEADER, message.data(), message.size());

	if (!comm_send(&comm, PacketHeader(PACKET_FW_STATUS, FWPacket.size()), std::move(FWPacket), true))
		printf("Failed to send firmware status packet!\n");
}

static void SendUpdateStatus(TrackingCameraState &state, CommState &comm, FirmwareStatus status, std::string message = "")
{
	SendFirmwareStatusPacket(state, comm, (uint8_t)FW_STATUS_UPDATE, (uint8_t)status, 0, 0, message);
}
static void SendTransferStatus(TrackingCameraState &state, CommState &comm, FirmwareTXStatus status, uint8_t transfer)
{
	SendFirmwareStatusPacket(state, comm, (uint8_t)FW_STATUS_TRANSFER, (uint8_t)status, transfer);
}
static void SendBlockStatus(TrackingCameraState &state, CommState &comm, FirmwareTXStatus status, uint8_t transfer, uint16_t block)
{
	SendFirmwareStatusPacket(state, comm, (uint8_t)FW_STATUS_BLOCK, (uint8_t)status, transfer, block);
}

static bool validateFirmwarePacket(TrackingCameraState &state, const uint8_t *data, uint16_t length, bool allowNew = false)
{
	if (length < FIRMWARE_PACKET_HEADER)
	{
		printf("Invalid firmware packet length of %d!\n", length);
		return false;
	}
	if (state.curMode.streaming)
	{
		printf("Received firmware packet while streaming!\n");
		return false;
	}
	if (!state.firmware && !allowNew)
	{
		printf("Received firmware packet without firmware update!\n");
		return false;
	}
	return true;
}

static bool validateID(TrackingCameraState &state, uint16_t ID)
{
	if (!state.firmware) return false;
	if (ID == 0 || state.firmware.ID != ID)
	{
		printf("Received firmware packet with invalid firmware ID!\n");
		return false;
	}
	return true;
}

static FirmwareTXStatus CheckFirmwareTransfer(FirmwareTransferState &transfer)
{
	if (transfer.verifying)
		return FW_TX_VERIFYING;
	if (transfer.verified && !transfer.valid)
		return FW_TX_ERROR;
	if (transfer.verified && transfer.valid)
		return FW_TX_TRANSFERRED;

	uint32_t transferredSize = 0;
	for (int i = 0; i < transfer.blockMap.size(); i++)
		if (!transfer.blockMap[i])
			return FW_TX_TRANSFERRING;

	transfer.verifying = true;
	threadPool.push([](int, FirmwareTransferState* transfer){
		uint8_t sha256[SHA256::HashBytes];
		SHA256 sha;
		sha.add(transfer->data.data(), transfer->data.size());
		sha.getHash(sha256);

		bool valid = true;
		for (int i = 0; i < SHA256::HashBytes; i++)
		{
			if (transfer->sha256[i] != sha256[i])
			{
				printf("Firmware Update: Transfer %d has mismatched SHA256!\n", transfer->index);
				valid = false;
			}
		}
		printf("Firmware Update: Transfer %d finished %s!\n", transfer->index, valid? "successfully" : "with invalid checksum");
		transfer->valid = valid;
		transfer->verified = true;
		transfer->verifying = false;
	}, &transfer);
	return FW_TX_VERIFYING;
}


static FirmwareStatus CheckFirmwareUpdate(FirmwareUpdateState &firmware)
{
	if (firmware.appliedUpdate)
		return FW_STATUS_UPDATED;

	if (firmware.issueApplyingUpdate)
		return FW_STATUS_ISSUE;

	if (firmware.applyingUpdate)
		return FW_STATUS_UPDATING;

	for (auto &transferIt : firmware.transfers)
	{
		if (!transferIt.second.valid)
			return FW_STATUS_TRANSFERRING;
	}

	return FW_STATUS_TRANSFERRED;
}

bool SetupFirmwareUpdate(TrackingCameraState &state, CommState &comm, const uint8_t *data, uint16_t length)
{
	if (!validateFirmwarePacket(state, data, length, true)) return false;
	if (state.firmware)
	{
		float deltaMS = dtMS(state.firmware.lastActivity, sclock::now());
		if (deltaMS > 5000)
			printf("Received firmware packet to replace firmware update abandoned %.1fms ago!\n", deltaMS);
		else
			return false;
	}

	uint16_t ID = *(uint16_t*)(data+0);
	uint8_t flags = *(uint8_t*)(data+2);
	uint8_t transferCount = *(uint8_t*)(data+3);
	uint16_t blockSize = *(uint16_t*)(data+4);
	uint8_t signMethod = *(uint8_t*)(data+6);
	uint8_t signSize = *(uint8_t*)(data+7);
	// 2 free bytes for future use
	data += FIRMWARE_PACKET_HEADER;

	printf("Received Firmware Update Request %d with %d transfers!\n", ID, transferCount);
	if (signMethod > 0 && signSize > 0)
		printf("    Package is signed with method %d, sign size %d!\n", signMethod, signSize);
	state.firmware = {};
	state.firmware.ID = ID;
	state.firmware.flags = (FirmwareUpdateFlags)flags;
	state.firmware.blockSize = blockSize;
	state.firmware.startTime = sclock::now();
	state.firmware.lastActivity = sclock::now();
	state.firmware.transfers.clear();
	state.firmware.mainComm = &comm;

	for (int i = 0; i < transferCount; i++)
	{
		uint8_t index = *(uint8_t*)(data+0);
		uint8_t type = *(uint8_t*)(data+1);
		uint32_t size = *(uint32_t*)(data+2);
		data += FIRMWARE_FILE_HEADER;
		if (size > FIRMWARE_MAX_TRANSFER_SIZE)
		{
			printf("    Transfer %d of type %d, size %dMB is over size limit!\n", index, type, size/1000000);
			return false;
		}
		printf("    Announced transfer %d of type %d with size %.2fMB!\n", index, type, size/1000000.0f);

		auto &transfer = state.firmware.transfers[index];
		transfer.type = (FirmwareTransferType)type;
		transfer.index = index;
		transfer.data.resize(size);
		transfer.blockMap.resize((size+blockSize-1)/blockSize);

		memcpy(transfer.sha256, data, SHA256::HashBytes);
		data += SHA256::HashBytes;

		transfer.signMethod = signMethod;
		transfer.sign.resize(signSize);
		if (signSize) memcpy(transfer.sign.data(), data, signSize);
		data += signSize;

		if (transfer.type == FW_TX_TYPE_FILE)
		{
			uint16_t pathSize = *(uint16_t*)data;
			data += 2;
			if (pathSize > 0)
				transfer.file.path = std::string((char*)data, pathSize);
			data += pathSize;
		}
		else if (transfer.type == FW_TX_TYPE_PACKAGE)
		{
			uint16_t depsSize = *(uint16_t*)data;
			data += 2;
			if (depsSize > 0)
				transfer.package.deps = std::string((char*)data, depsSize);
			data += depsSize;
		}
	}
	SendUpdateStatus(state, comm, FW_STATUS_INITIATED);
	return true;
}

bool ReceiveFirmwareBlock(TrackingCameraState &state, CommState &comm, const uint8_t *data, uint16_t length, bool erroneous)
{
	if (!validateFirmwarePacket(state, data, length)) return false;

	uint16_t ID = *(uint16_t*)(data+0);
	// 1 free byte for future use
	uint8_t index = *(uint8_t*)(data+3);
	uint16_t block = *(uint16_t*)(data+4);
	uint16_t size = *(uint16_t*)(data+6);
	// 2 free bytes for future use

	if (state.firmware.applyingUpdate)
	{
		printf("Received firmware block while applying update - ignoring!\n");
		return false;
	}

	// First find faults that would prevent sending even a FW_TX_ERROR status
	auto transferIt = state.firmware.transfers.find(index);
	if (transferIt == state.firmware.transfers.end())
	{
		printf("Received firmware block for invalid transfer %d!\n", index);
		return false; // Ignore - can't send status for proper transfer
	}
	auto &transfer = transferIt->second;
	if (block >= transfer.blockMap.size())
	{
		printf("Received firmware block for invalid block %d >= %d!\n", block, (int)transfer.blockMap.size());
		return false; // Ignore - can't send status for proper block
	}

	// Then find additional faults just in case they weren't caught by checksum
	if (!erroneous && !validateID(state, ID))
	{
		printf("Received firmware packet with invalid firmware ID %d!\n", ID);
		erroneous = true; // Can send packet since we have our own firmware ID
	}
	if (!erroneous && FIRMWARE_PACKET_HEADER+size != length)
	{
		printf("Received firmware block with invalid size %d, expected %d+%d!\n", length, FIRMWARE_PACKET_HEADER, size);
		erroneous = true;
	}
	if (!erroneous && size != state.firmware.blockSize && block != transfer.blockMap.size()-1)
	{
		printf("Received firmware block with size %d != blockSize before transfer end in packet of length %d!\n", size, length);
		erroneous = true;
	}

	if (erroneous)
	{ // Then send error packet for block - though we can't assume it's actually correct, so check existing block status
		SendBlockStatus(state, comm, transfer.blockMap[block]? FW_TX_TRANSFERRED : FW_TX_ERROR, index, block);
		return false;
	}

	uint32_t offset = block*state.firmware.blockSize;
	printf("Successfully received firmware block %d (offset %d, size %d) for transfer %d in packet of length %d!\n", block, offset, size, index, length);
	if (transfer.blockMap[block])
		printf(" ==> DUPLICATE\n");
	else
	 	memcpy(transfer.data.data()+offset, data+FIRMWARE_PACKET_HEADER, size);
	transfer.blockMap[block] = true;
	SendBlockStatus(state, comm, FW_TX_TRANSFERRED, index, block);
	state.firmware.lastActivity = sclock::now();

	FirmwareTXStatus status = CheckFirmwareTransfer(transfer);
	if (status == FW_TX_TRANSFERRED)
	{ // Transfer complete and has valid SHA256
		SendTransferStatus(state, comm, FW_TX_TRANSFERRED, index);

		FirmwareStatus status = CheckFirmwareUpdate(state.firmware);
		if (status != FW_STATUS_TRANSFERRING)
			SendUpdateStatus(state, comm, status);
	}
	else if (status == FW_TX_ERROR)
	{ // Thought we were complete (with CRC32) but SHA256 was not valid
		SendTransferStatus(state, comm, FW_TX_ERROR, index);
	}
	return true;
}

bool ReceiveFirmwareApplyRequest(TrackingCameraState &state, CommState &comm, const uint8_t *data, uint16_t length)
{
	if (!validateFirmwarePacket(state, data, length)) return false;

	uint16_t ID = *(uint16_t*)(data+0);
	if (!validateID(state, ID)) return false;
	// 8 free bytes for future use

	for (auto &transferIt : state.firmware.transfers)
	{
		if (transferIt.second.valid) continue;
		SendUpdateStatus(state, comm, FW_STATUS_FAILEDTRANSFER);
		return false;
	}
	printf("Received all transfers - requested to apply firmware update...\n");

	// This will signal main thread to apply to ensure it doesn't do anything that might disturb this
	// In the meantime, no firmware comms may edit anything while applyingUpdate
	state.firmware.applyingUpdate = true;
	state.firmware.appliedUpdate = false;
	state.firmware.issueApplyingUpdate = false;
	state.firmware.applyTime = sclock::now();
	return true;
}

static std::optional<ErrorMessage> AttemptUpgradeMCU(std::string updated, std::string backup)
{
	std::unique_lock mcu_lock(mcu_mutex);

	// Check if we're currently connected via UART and to MCU
	CommState *uart = comms.medium[COMM_MEDIUM_UART];
	if (uart && !uart->ready) uart = nullptr;
	bool preMCU = mcu_active;
	bool preFWD = preMCU && uart && uart->relyOnExternal;

	std::optional<ErrorMessage> error = std::nullopt;
	// Making heavy use of error->code to signify state of MCU:
	//  < 0: error, needs recovery. -1 is normal, -2 is worse than before
	// == 0: Failed to flash but in safe state, either recovered or never managed to flash
	// == 1: Updated with issues, but want to proceed with update anyway
	// == 2: Same image, didn't need flashing, can proceed with update

	if (mcu_switch_bootloader())
	{
		if (!mcu_verify_program(updated))
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
			if (!mcu_flash_program(updated))
			{
				printf("Failed to flash MCU with new firmware, trying again!\n");
				if (!mcu_flash_program(updated))
					error = "FailFlashNew";
			}
			if (error)
				printf("Failed to flash MCU with the firmware!\n");
			else
				printf("Successfully flashed MCU with new firmware!\n");
		}
		else
		{
			printf("Will not flash MCU, already flashed with firmware!\n");
			error = "Same MCU FW"; // The only message most users will ideally ever see
			error->code = 2; // Proceed with upgrade, no issues at all, just a message
		}
	}
	else
	{
		printf("Cannot flash MCU, failed to switch to the bootloader!\n");
		error = "FailBootloader";
		error->code = 0; // Recovered by default
	}

	if (uart && uart->ready)
	{ // Not observed, but be sure anyway
		printf("UART was still ready after flashing, that can't be right!\n");
		uart->ready = false;
	}

	if (!mcu_reconnect() && !(error && error->code < 0))
	{ // Reset and probe, whether flashing was successful or not
		if (!error) error = "FailReconnect";
		else error->msg += "+FailReconnect";
		error->code = -1; // Need recovery
	}

	if (!(error && error->code < 0))
	{ // Verify stability after flash
		mcu_error_count = 0;
		mcu_lock.unlock();
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		mcu_lock.lock();
		if (mcu_error_count > 0)
		{
			printf("Encountered %d errors with connection to MCU after 50ms!\n", mcu_error_count.load());
			error = "FailVerify";
		}
	}

	if (error && error->code < 0)
	{
		if (preMCU && std::filesystem::exists(backup))
		{ // Worked previously, now doesn't, and we have a prior known-good firmware
			printf("Reverting to old firmware!\n");
			if (mcu_switch_bootloader())
			{
				if (mcu_flash_program(backup))
				{
					printf("Successfully flashed MCU with old firmware! Reverting firmware update!\n");
					error->code = 0; // Recovered, in theory
				}
				else
				{
					printf("Failed to flash MCU with the old firmware!\n");
					error->msg += "+FailRecoverFlash";
				}
			}
			else
			{
				printf("Cannot flash MCU, failed to switch to the bootloader!\n");
				error->msg += "+FailRecoverBootloader";
			}

			if (!mcu_reconnect())
			{ // Just disable MCU for now to allow for communication
				printf("Disabling MCU to ensure communication channel to controller!\n");
				mcu_disable();
				error->msg += "+Disable";
				error->code = -2; // Worse than before
			}
			else
				error->msg += "+Recovered";
		}
		else
		{ // Just disable MCU for now to allow for communication
			printf("Disabling MCU to ensure communication channel to controller!\n");
			mcu_disable();
			error->msg += "+NoRecoverDisable";
			error->code = 0; // Same as before as far as we can tell
		}
	}

	if (error && mcu_active && !preMCU)
	{ // MCU works when it didn't before - but maybe it was disabled, so check for UART regression
		error->msg += "+MCUworks";
		if (error->code < 0) // If not already recovered:
			error->code = 1; // Proceed with upgrade despite error - unless we lost UART
	}

	mcu_lock.unlock();

	// TODO: Ensure MCU itself can connect to controller?
	// If it can't, controller may not even allow Pi to boot automatically
	// So would need user intervention to fix later

	if (uart && !(error && error->code < 0))
	{ // If we previously had a UART connection, wait for it now
		int ms;
		for (ms = 0; ms < 500 && !uart->ready; ms += 10)
			std::this_thread::sleep_for(std::chrono::milliseconds(10));

		if (uart->ready)
		{ // Reconnected UART, either after upgrade or recovery
			printf("Reconnected to UART after %dms!\n", ms);
			if (mcu_disabled)
			{ // No forwarding needed when MCU is disabled
				printf("Since MCU is disabled, that is sufficient.\n");
				return error;
			}

			for (ms = 0; ms < 500 && uart->receivedInternal < 5; ms += 10)
				std::this_thread::sleep_for(std::chrono::milliseconds(10));

			if (uart->receivedInternal >= 4 && uart->receivedExternal+1 >= uart->receivedInternal)
			{ // Received forwarded packets
				printf("Verified %d/%d packets got forwarded via MCU after %dms, UART works!\n", uart->receivedExternal, uart->receivedInternal, ms);
				return error;
			}
			
			printf("Waited %dms and only %d/%d packets got forwarded via MCU, suspected regression!\n", ms, uart->receivedExternal, uart->receivedInternal);
			if (!error) error = "NoForwarding";
			else error->msg += "+NoForwarding";
			if (preFWD) error->msg += "(Lost)";
			// Only try to recover old FW if forwarding worked with it
			if (!preFWD) error->code = 1; // Proceed with upgrade despite error
			// If we already recovered ( == 0), gained MCU ( == 1), or never flashed ( == 2), just disable forwarding
			uart->relyOnExternal = false;
			// If we successfully recover later, we may revert it

			// On the off-chance MCU had issues while checking UART:
			if (!mcu_active)
			{ // Not active, it should have been disabled before, indicates trouble
				if (error->code == 1)
				{ // Previously decided to go ahead with update despite issues, not anymore
					error->msg += "+MCUerror";
					error->code = -1; // Need recovery
				}
				else if (!preMCU)
				{ // Same image, wasn't magically fixed after all
					error->msg += "+MCUdisable";
					mcu_disable();
				}
			}
		}
		else
		{ // Regression? Can't connect via UART anymore
			printf("Failed to reconnect to UART after MCU upgrade!\n");
			if (!error) error = "UARTRegression";
			else error->msg += "+UARTRegression";
			// Recover if not already done so
			if (error->code != 0) error->code = -1;
		}

		if (mcu_active && !preMCU)
		{ // TODO: Whats worse? Regression on UART or no MCU connection previously?
			printf("Update DID allow connection with MCU, keeping it!\n");
			error->msg += "+MCUworks";
			error->code = 1; // Proceed with upgrade despite error
		}
		if ((state.firmware.flags & FW_REQUIRE_REBOOT))
		{ // TODO: Might have desired different MCU behaviour, allow?
			printf("Update required reboot, trust UART will work again after!\n");
			error->msg += "+TryReboot";
			error->code = 1; // Proceed with upgrade despite error
		}

		if (error->code < 0)
		{ // Try to recover from possible regression
			mcu_lock.lock();

			if (mcu_switch_bootloader())
			{
				if (mcu_flash_program(backup))
				{
					printf("Successfully flashed MCU with old firmware! Reverting firmware update!\n");
					error->code = 0; // Recovered, in theory
					uart->relyOnExternal = preFWD;
				}
				else
				{
					printf("Failed to flash MCU with the old firmware!\n");
					error->msg += "+FailRecoverFlash";
				}
			}
			else
			{
				printf("Cannot flash MCU, failed to switch to the bootloader!\n");
				error->msg += "+FailRecoverBootloader";
			}

			if (!mcu_reconnect())
			{ // Just disable MCU for now to allow for communication
				printf("Disabling MCU to ensure communication channel to controller!\n");
				mcu_disable();
				error->msg += "+Disable";
				if (preMCU)
					error->code = -2; // Worse than befors
			}
			else
				error->msg += "+Recovered";
		}
	}

	return error;
}

bool ApplyFirmwareUpdate(TrackingCameraState &state)
{
	if (!state.firmware.mainComm) return false;
	CommState &comm = *state.firmware.mainComm;

	float applyDelayMS = dtMS(state.firmware.applyTime, sclock::now());
	if (applyDelayMS > 100)
	{ // Maybe main thread was not in a state to receive a firmware update, in which case, glad we didn't do it
		printf("Main thread initiated applying firmware update only after %.2fms!\n", applyDelayMS);
		SendUpdateStatus(state, comm, FW_STATUS_ISSUE, "DelayedMainThread");
		return false;
	}
	if (!state.firmware.applyingUpdate)
		return false;

	SendUpdateStatus(state, comm, FW_STATUS_UPDATING);
	printf("Applying firmware update...\n");

	// Should be protected by applyingUpdate, but copy anyway to be safe
	auto transfers = state.firmware.transfers;

	// Mount firmware partition (TCE) if not already
	std::system(asprintf_s("mount %s", firmwareMount.c_str()).c_str());

	struct FileSwap
	{
		std::filesystem::path target;
		std::filesystem::path updated;
		std::filesystem::path backup;
	};
	std::vector<FileSwap> files;

	bool aborted = false;
	for (auto &t : transfers)
	{
		auto &transfer = t.second;
		std::string target;
		if (transfer.type == FW_TX_TYPE_FILE)
			target = transfer.file.path;
		else if (transfer.type == FW_TX_TYPE_SBC_PKG)
			target = sbc_firmware_path;
		else if (transfer.type == FW_TX_TYPE_MCU_BIN)
			target = mcu_firmware_path;
		else continue;
		files.emplace_back(FileSwap{
			target,
			target + ".updated",
			target + ".backup"
		});
		std::ofstream out(target + ".updated", std::ios::binary);
		if (!out.is_open())
		{
			aborted = true;
			break;
		}
		// TODO: Check for disk space before continuing to write
		out.write((const char*)transfer.data.data(), transfer.data.size());
		out.close();
		if (out.fail())
		{
			aborted = true;
			break;
		}
	}
	if (aborted || state.firmware.abortedUpdate)
	{
		printf("Applying firmware update was (safely) aborted due to I/O error!\n");
		for (auto file : files)
			std::filesystem::remove(file.updated);
		std::system(asprintf_s("umount %s", firmwareMount.c_str()).c_str());
		state.firmware.applyingUpdate = false;
		SendUpdateStatus(state, comm,
			state.firmware.abortedUpdate? FW_STATUS_ABORT : FW_STATUS_ERROR,
			state.firmware.abortedUpdate? "" : "FailedWrite");
		return false;
	}

	// Sync to ensure files are written to disk before renaming them.
	sync();
	printf("Written all firmware update files!\n");

	std::optional<ErrorMessage> postApplyError = std::nullopt;
	if (state.firmware.flags & FW_FLASH_MCU)
	{
		// Copy updated firmware file into RAM for use during update
		std::string mcu_firmware_updated = mcu_firmware_copy + ".updated";
		if (std::filesystem::exists(mcu_firmware_path + ".updated"))
			std::filesystem::copy(mcu_firmware_path + ".updated", mcu_firmware_updated, std::filesystem::copy_options::overwrite_existing);
		else // Received no updated MCU firmware, just reflash command
			std::filesystem::copy(mcu_firmware_copy, mcu_firmware_updated, std::filesystem::copy_options::overwrite_existing);

		// Unmount firmware partition while flashing MCU, just in case a malfunction cuts power
		std::system(asprintf_s("umount %s", firmwareMount.c_str()).c_str());

		// Update current firmware tag
		mcu_read_firmware_tag(mcu_firmware_updated, mcu_firmware_tag);

		postApplyError = AttemptUpgradeMCU(mcu_firmware_updated, mcu_firmware_copy);
		if (postApplyError)
			printf("Post-Apply Error String: %s\n", postApplyError->c_str());
		if (postApplyError && postApplyError->code <= 0)
		{ // Abort, hopefully recovered MCU
			if (postApplyError->code == 0)
				printf("Applying firmware update was safely aborted after flashing error!\n");
			else
			 	printf("Applying firmware update was aborted after flashing error, may be bricked!\n");
			// Clean up after failed MCU upgrade
			mcu_read_firmware_tag(mcu_firmware_copy, mcu_firmware_tag);
			std::filesystem::remove(mcu_firmware_updated);
			// Revert remaining firmware update
			for (auto file : files)
				std::filesystem::remove(file.updated);
			state.firmware.applyingUpdate = false;
			state.firmware.issueApplyingUpdate = true;
			SendUpdateStatus(state, comm, postApplyError->code == 0? FW_STATUS_ISSUE : FW_STATUS_ERROR, postApplyError->msg);
			return false;
		}

		// Update RAM-copy of MCU firmware if flashing succeeded
		std::filesystem::copy(mcu_firmware_updated, mcu_firmware_copy, std::filesystem::copy_options::overwrite_existing);
		std::filesystem::remove(mcu_firmware_updated);

		// Mount firmware partition again to finalise update after flashing MCU
		std::system(asprintf_s("mount %s", firmwareMount.c_str()).c_str());
	}

	printf("Swapping all firmware files to apply update!\n");
	std::error_code err;
	int f;
	for (f = 0; f < files.size(); f++)
	{
		std::filesystem::rename(files[f].target, files[f].backup, err);
		if (err)
		{ // Should always have an existing file, but also not critical
			printf("Encountered error backing up file %s: %s (%d)\n", files[f].target.c_str(), strerror(err.value()), err.value());
		}
		std::filesystem::rename(files[f].updated, files[f].target, err);
		if (err)
		{ // Try our best to recover...
			printf("Encountered error updating file %s: %s (%d)\n", files[f].target.c_str(), strerror(err.value()), err.value());
			std::filesystem::rename(files[f].backup, files[f].target, err);
			if (err)
				printf("Encountered error restoring file %s: %s (%d)\n", files[f].target.c_str(), strerror(err.value()), err.value());
			aborted = true;
			break;
		}
	}
	if (aborted)
	{ // Failure during renaming - highly unlikely, but try to recover
		for (int b = 0; b < f; b++)
		{
			std::filesystem::rename(files[b].target, files[b].updated, err);
			if (err) printf("Encountered error moving out updated file %s: %s (%d)\n", files[b].target.c_str(), strerror(err.value()), err.value());
			std::filesystem::rename(files[b].backup, files[b].target, err);
			if (err) printf("Encountered error restoring previous file %s: %s (%d)\n", files[b].backup.c_str(), strerror(err.value()), err.value());
		}
		printf("Recovered from update failure (hopefully safely)!\n");
		for (auto file : files)
			std::filesystem::remove(file.updated);
		std::system(asprintf_s("umount %s", firmwareMount.c_str()).c_str());
		state.firmware.applyingUpdate = false;
		SendUpdateStatus(state, comm, FW_STATUS_ERROR, (postApplyError? (postApplyError->msg + "+") : "") + "FailedSwap");
		return false;
	}

	// Sync to ensure renames are written to disk.
	sync();
	printf("Successfully updated files (hopefully)!\n");

	// Remove backup and updated copy
	for (auto file : files)
	{
		if (std::filesystem::exists(file.backup))
			std::filesystem::remove(file.backup);
		if (std::filesystem::exists(file.updated))
			std::filesystem::remove(file.updated);
	}

	// Sync to ensure no IO operations after this (umount would also make sure of that).
	sync();
	printf("Finished applying firmware update successfully!\n");

	// Unmount firmware partition again, not used
	std::system(asprintf_s("umount %s", firmwareMount.c_str()).c_str());

	state.firmware.applyingUpdate = false;
	state.firmware.appliedUpdate = true;
	state.firmware.issueApplyingUpdate = false;
	SendUpdateStatus(state, comm, FW_STATUS_UPDATED, postApplyError? postApplyError->msg : "");
	return true;
}

bool ReceiveFirmwareStatus(TrackingCameraState &state, CommState &comm, const uint8_t *data, uint16_t length)
{
	if (!validateFirmwarePacket(state, data, length)) return false;

	uint16_t ID = *(uint16_t*)(data+0);
	if (!validateID(state, ID)) return false;
	// 1 free byte for future use
	FirmwareStatusType type = (FirmwareStatusType)*(uint8_t*)(data+3);
	uint8_t status = *(uint8_t*)(data+4);
	uint8_t index = *(uint8_t*)(data+5);
	// 4 free bytes for future use

	if (type == FW_STATUS_UPDATE)
	{
		if (status == (uint8_t)FW_STATUS_ABORT)
		{
			printf("Received Firmware packet aborting the firmware update!\n");
			state.firmware.abortedUpdate = true;
			if (!state.firmware.applyingUpdate)
				SendUpdateStatus(state, comm, FW_STATUS_ABORT);
			return true;
		}
		else if (status == (uint8_t)FW_STATUS_CONCLUDED)
		{
			if (state.firmware.appliedUpdate)
				printf("Received Firmware packet acknowledging completed firmware update!\n");
			else
				printf("Received Firmware packet to finalise incomplete firmware update!\n");

			if (state.firmware.appliedUpdate && state.firmware.flags & FW_REQUIRE_REBOOT)
			{
				printf("Rebooting Pi!\n");
				std::system("reboot");
			}

			// Clean up state
			state.firmware = {};
			return true;
		}
		return false;
	}

	if (type == FW_INQUIRE_UPDATE)
	{
		for (auto &transferIt : state.firmware.transfers)
			CheckFirmwareTransfer(transferIt.second);
		SendUpdateStatus(state, comm, CheckFirmwareUpdate(state.firmware));
		return true;
	}

	if (type == FW_INQUIRE_TRANSFER)
	{
		auto transferIt = state.firmware.transfers.find(index);
		if (transferIt == state.firmware.transfers.end())
		{
			printf("Received firmware status inquiry for invalid transfer %d!\n", index);
			return false; // Ignore - can't send status for proper transfer
		}
		SendTransferStatus(state, comm, CheckFirmwareTransfer(transferIt->second), index);
		return true;
	}

	return false;
}
