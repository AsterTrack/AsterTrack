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

#pragma once

#include "packet.hpp"

#include <vector>


static inline bool parseConfig_Sensor(const uint8_t *data, int length, ConfigPacket &config)
{
	if (length < 16) // DO NOT update this unless config.version changed
		return false; // Shorter than the minimum size ever used
	auto &sensor = config.sensor;
	int base = 0;

	{
		sensor.width = *(uint16_t*)&data[base+0];
		sensor.height = *(uint16_t*)&data[base+2];
		memcpy(&sensor.frameTimeNS, &data[base+4], 4);
		sensor.exposureUS = *(uint16_t*)&data[base+8];
		sensor.analogGain = *(uint8_t*)&data[base+10];
		sensor.sync = (SensorSyncMode)*(uint8_t*)&data[base+11];
		sensor.strobeOffsetUS = *(int16_t*)&data[base+12];
		sensor.strobeLengthUS = *(uint16_t*)&data[base+14];
		base += 16;
	}

	// Note: Respect config.version, and keep compatible!
	// May add bytes at the end, may NOT change existing ones without a version bump

	/* if (length > base+XX)
	{
		// Parse next newly added block...
		base += XX;
	} */

	return true;
}

static inline uint8_t storeConfig_Sensor(uint8_t *data, const ConfigPacket &config)
{
	// Note: May return completely different format depending on config.version
	// May add new parameters at the end without a version bump

	auto &sensor = config.sensor;
	int base = 0;

	{
		*(uint16_t*)&data[base+0] = sensor.width;
		*(uint16_t*)&data[base+2] = sensor.height;
		memcpy(&data[base+4], &sensor.frameTimeNS, 4);
		*(uint16_t*)&data[base+8] = sensor.exposureUS;
		*(uint8_t*)&data[base+10] = sensor.analogGain;
		*(uint8_t*)&data[base+11] = sensor.sync;
		*(int16_t*)&data[base+12] = sensor.strobeOffsetUS;
		*(uint16_t*)&data[base+14] = sensor.strobeLengthUS;
		base += 16;
	}

	assert(base < 256);
	return base;
}

static inline uint8_t parseConfig_Processing(const uint8_t *data, int length, ConfigPacket &config)
{
	if (length < 17) // DO NOT update this unless config.version changed
		return false; // Shorter than the minimum size ever used
	auto &proc = config.blobProc;
	int base = 0;

	{
		proc.thresholds.absolute = *(uint8_t*)&data[base+0];
		proc.thresholds.edge = *(uint8_t*)&data[base+1];
		base += 2;
	}

	{
		proc.schedule = (BlobProcessingSchedule)*(uint8_t*)&data[base+0];
		// Unused
		base += 2;
	}

	{
		proc.limits.maxTileCount = *(uint16_t*)&data[base+0];
		proc.limits.mediumThreshold = *(uint16_t*)&data[base+2];
		proc.limits.largeThreshold = *(uint16_t*)&data[base+4];
		base += 6;
	}

	{
		proc.limits.resegment.lower = *(uint16_t*)&data[base+0];
		proc.limits.resegment.upper = *(uint16_t*)&data[base+2];
		memcpy(&proc.limits.resegment.maxCircularity, &data[base+4], 4);
		proc.limits.resegment.alwaysBelow = *(uint8_t*)&data[base+8];
		proc.limits.resegment.alsoSingle = *(bool*)&data[base+9];
		base += 10;
	}

	{
		proc.limits.refine.lower = *(uint16_t*)&data[base+0];
		proc.limits.refine.upper = *(uint16_t*)&data[base+2];
		memcpy(&proc.limits.refine.maxCircularity, &data[base+4], 4);
		memcpy(&proc.limits.refine.minCircularity, &data[base+8], 4);
		base += 12;
	}

	{
		proc.preproc.satellites.handle = *(uint8_t*)&data[base+0];
		proc.preproc.satellites.minPointsMain = *(uint8_t*)&data[base+1];
		proc.preproc.satellites.maxPointsSatellite = *(uint8_t*)&data[base+2];
		proc.preproc.satellites.minAdvantage = *(uint8_t*)&data[base+3];
		memcpy(&proc.preproc.satellites.extendFactor, &data[base+4], 4);
		base += 8;
	}

	{
		proc.preproc.filter.minClusterPixels = *(uint8_t*)&data[base+0];
		proc.preproc.filter.minCertainPixels = *(uint8_t*)&data[base+1];
		memcpy(&proc.preproc.filter.minContrastValue, &data[base+2], 4);
		base += 6;
	}

	{
		memcpy(&proc.preproc.metrics.resegCenterCertainMix, &data[base+0], 4);
		memcpy(&proc.preproc.metrics.resegShapeCertainMix, &data[base+4], 4);
		proc.preproc.metrics.weightFloor = *(uint8_t*)&data[base+8];
		base += 9;
	}

	// Note: Respect config.version, and keep compatible!
	// May add bytes at the end, may NOT change existing ones without a version bump

	/* if (length > base+XX)
	{
		// Parse next newly added block...
		base += XX;
	} */

	return true;
}

static inline uint8_t storeConfig_Processing(uint8_t *data, const ConfigPacket &config)
{
	// Note: May return completely different format depending on config.version
	// May add new parameters at the end without a version bump

	auto &proc = config.blobProc;
	int base = 0;

	{
		*(uint8_t*)&data[base+0] = proc.thresholds.absolute;
		*(uint8_t*)&data[base+1] = proc.thresholds.edge;
		base += 2;
	}

	{
		*(uint8_t*)&data[base+0] = proc.schedule;
		// Unused
		base += 2;
	}

	{
		*(uint16_t*)&data[base+0] = proc.limits.maxTileCount;
		*(uint16_t*)&data[base+2] = proc.limits.mediumThreshold;
		*(uint16_t*)&data[base+4] = proc.limits.largeThreshold;
		base += 6;
	}

	{
		*(uint16_t*)&data[base+0] = proc.limits.resegment.lower;
		*(uint16_t*)&data[base+2] = proc.limits.resegment.upper;
		memcpy(&data[base+4], &proc.limits.resegment.maxCircularity, 4);
		*(uint8_t*)&data[base+8] = proc.limits.resegment.alwaysBelow;
		*(bool*)&data[base+9] = proc.limits.resegment.alsoSingle;
		base += 10;
	}

	{
		*(uint16_t*)&data[base+0] = proc.limits.refine.lower;
		*(uint16_t*)&data[base+2] = proc.limits.refine.upper;
		memcpy(&data[base+4], &proc.limits.refine.maxCircularity, 4);
		memcpy(&data[base+8], &proc.limits.refine.minCircularity, 4);
		base += 12;
	}

	{
		*(uint8_t*)&data[base+0] = proc.preproc.satellites.handle;
		*(uint8_t*)&data[base+1] = proc.preproc.satellites.minPointsMain;
		*(uint8_t*)&data[base+2] = proc.preproc.satellites.maxPointsSatellite;
		*(uint8_t*)&data[base+3] = proc.preproc.satellites.minAdvantage;
		memcpy(&data[base+4], &proc.preproc.satellites.extendFactor, 4);
		base += 8;
	}

	{
		*(uint8_t*)&data[base+0] = proc.preproc.filter.minClusterPixels;
		*(uint8_t*)&data[base+1] = proc.preproc.filter.minCertainPixels;
		memcpy(&data[base+2], &proc.preproc.filter.minContrastValue, 4);
		base += 6;
	}

	{
		memcpy(&data[base+0], &proc.preproc.metrics.resegCenterCertainMix, 4);
		memcpy(&data[base+4], &proc.preproc.metrics.resegShapeCertainMix, 4);
		*(uint8_t*)&data[base+8] = proc.preproc.metrics.weightFloor;
		base += 9;
	}

	assert(base < 256);
	return base;
}

static inline uint8_t parseConfig_Resegmentation(const uint8_t *data, int length, ConfigPacket &config)
{
	if (length < 32) // DO NOT update this unless config.version changed
		return false; // Shorter than the minimum size ever used
	auto &peaks = config.blobProc.peakDetect;
	auto &filling = config.blobProc.floodfilling;
	int base = 0;

	{
		peaks.base.blur = *(bool*)&data[base+0];
		peaks.base.radius = *(uint8_t*)&data[base+1];
		memcpy(&peaks.base.sigma, &data[base+2], 4);
		base += 6;
	}

	{
		peaks.ssr.sigmaSteps = *(uint8_t*)&data[base+0];
		peaks.ssr.sigmaMin = *(uint8_t*)&data[base+1];
		peaks.ssr.sigmaMax = *(uint8_t*)&data[base+2];
		peaks.ssr.sigmaCurve = *(uint8_t*)&data[base+3];
		peaks.ssr.sigmaTrunc = *(uint8_t*)&data[base+4];
		base += 5;
	}

	{
		peaks.maximaHints.plateauThreshold = *(uint8_t*)&data[base+0];
		peaks.maximaHints.plateauFillOffset = *(uint8_t*)&data[base+1];
		peaks.maximaHints.minStable = *(uint8_t*)&data[base+2];
		peaks.maximaHints.minScale = *(uint8_t*)&data[base+3];
		base += 4;
	}

	{
		filling.threshold.min = *(uint8_t*)&data[base+0];
		filling.threshold.step = *(uint8_t*)&data[base+1];
		filling.threshold.minSubStep = *(uint8_t*)&data[base+2];
		filling.threshold.acceptableLoss = *(uint8_t*)&data[base+3];
		base += 4;
	}

	{
		memcpy(&filling.blob.peakMinimumRatio, &data[base+0], 4);
		memcpy(&filling.blob.limitExpansionFactor, &data[base+4], 4);
		memcpy(&filling.blob.limitExpansionBase, &data[base+8], 4);
		filling.blob.allowBoundsExpansion = *(uint8_t*)&data[base+12];
		base += 13;
	}

	{
		filling.pedantic = *(bool*)&data[base+0];
		base += 1;
	}

	// Note: Respect config.version, and keep compatible!
	// May add bytes at the end, may NOT change existing ones without a version bump

	/* if (length > base+XX)
	{
		// Parse next newly added block...
		base += XX;
	} */

	return true;
}

static inline uint8_t storeConfig_Resegmentation(uint8_t *data, const ConfigPacket &config)
{
	// Note: May return completely different format depending on config.version
	// May add new parameters at the end without a version bump

	auto &peaks = config.blobProc.peakDetect;
	auto &filling = config.blobProc.floodfilling;
	int base = 0;

	{
		*(bool*)&data[base+0] = peaks.base.blur;
		*(uint8_t*)&data[base+1] = peaks.base.radius;
		memcpy(&data[base+2], &peaks.base.sigma, 4);
		base += 6;
	}

	{
		*(uint8_t*)&data[base+0] = peaks.ssr.sigmaSteps;
		*(uint8_t*)&data[base+1] = peaks.ssr.sigmaMin;
		*(uint8_t*)&data[base+2] = peaks.ssr.sigmaMax;
		*(uint8_t*)&data[base+3] = peaks.ssr.sigmaCurve;
		*(uint8_t*)&data[base+4] = peaks.ssr.sigmaTrunc;
		base += 5;
	}

	{
		*(uint8_t*)&data[base+0] = peaks.maximaHints.plateauThreshold;
		*(uint8_t*)&data[base+1] = peaks.maximaHints.plateauFillOffset;
		*(uint8_t*)&data[base+2] = peaks.maximaHints.minStable;
		*(uint8_t*)&data[base+3] = peaks.maximaHints.minScale;
		base += 4;
	}

	{
		*(uint8_t*)&data[base+0] = filling.threshold.min;
		*(uint8_t*)&data[base+1] = filling.threshold.step;
		*(uint8_t*)&data[base+2] = filling.threshold.minSubStep;
		*(uint8_t*)&data[base+3] = filling.threshold.acceptableLoss;
		base += 4;
	}

	{
		memcpy(&data[base+0], &filling.blob.peakMinimumRatio, 4);
		memcpy(&data[base+4], &filling.blob.limitExpansionFactor, 4);
		memcpy(&data[base+8], &filling.blob.limitExpansionBase, 4);
		*(uint8_t*)&data[base+12] = filling.blob.allowBoundsExpansion;
		base += 13;
	}

	{
		*(bool*)&data[base+0] = filling.pedantic;
		base += 1;
	}

	assert(base < 256);
	return base;
}

static inline bool parseConfig_Refinement(const uint8_t *data, int length, ConfigPacket &config)
{
	if (length < 5) // DO NOT update this unless config.version changed
		return false; // Shorter than the minimum size ever used
	auto &proc = config.blobProc;
	int base = 0;

	{
		proc.refinement.targetEdgeVal = *(uint8_t*)&data[base+0];
		memcpy(&proc.refinement.maxEdgeOffsetPX, &data[base+1], 4);
		proc.refinement.iterations = *(uint8_t*)&data[base+5];
		base += 6;
	}

	// Note: Respect config.version, and keep compatible!
	// May add bytes at the end, may NOT change existing ones without a version bump

	/* if (length > base+XX)
	{
		// Parse next newly added block...
		base += XX;
	} */

	return true;
}

static inline uint8_t storeConfig_Refinement(uint8_t *data, const ConfigPacket &config)
{
	// Note: May return completely different format depending on config.version
	// May add new parameters at the end without a version bump

	auto &proc = config.blobProc;
	int base = 0;

	{
		*(uint8_t*)&data[base+0] = proc.refinement.targetEdgeVal;
		memcpy(&data[base+1], &proc.refinement.maxEdgeOffsetPX, 4);
		*(uint8_t*)&data[base+5] = proc.refinement.iterations;
		base += 6;
	}

	assert(base < 256);
	return base;
}

static inline int parseConfigPacket(const uint8_t *data, int length, ConfigPacket &config)
{
    config.version = 0;
	if (length <= CONFIG_PACKET_HEADER)
		return 1;
	config.version = data[0];
	if (config.version == 0 || config.version > CONFIG_PACKET_VERSION)
		return -1; // Invalid version
	int blocks = data[1];
	int header = CONFIG_PACKET_HEADER + blocks*CONFIG_BLOCK_HEADER;
	if (blocks == 0 || length <= header)
		return 2;
	config.modifyExisting = data[2] & 1;
	if (!config.modifyExisting)
	{
		config.sensor = {};
		config.blobProc = {};
	}

    int index = header;
	for (int b = 0; b < blocks; b++)
	{
        int base = CONFIG_PACKET_HEADER + b*CONFIG_BLOCK_HEADER;
		ConfigUpdateTag blockTag = (ConfigUpdateTag)data[base + 0];
		uint8_t blockLen = data[base + 1];
		if (index + blockLen > length)
            return 3;
        bool valid;
		switch (blockTag)
		{
			case CONFIG_UPDATE_SENSOR:
				valid = parseConfig_Sensor(data+index, blockLen, config);
				break;
			case CONFIG_UPDATE_PROCESSING:
				valid = parseConfig_Processing(data+index, blockLen, config);
				break;
			case CONFIG_UPDATE_RESEGMENTATION:
				valid = parseConfig_Resegmentation(data+index, blockLen, config);
				break;
			case CONFIG_UPDATE_REFINEMENT:
				valid = parseConfig_Refinement(data+index, blockLen, config);
				break;
			default:
				valid = true; // Unsupported config block is fine
				break;
		}
        if (!valid) return 4 + blockTag;
		index += blockLen;
	}
	return 0;
}

static inline std::vector<uint8_t> storeConfigPacket(const ConfigPacket &config, const std::vector<ConfigUpdateTag> &tags)
{
	if (config.version == 0 || config.version > CONFIG_PACKET_VERSION || tags.size() > 255)
		return {};

	// Preallocate maximum
	int headerSize = CONFIG_PACKET_HEADER + tags.size()*CONFIG_BLOCK_HEADER;
	std::vector<uint8_t> data(headerSize + tags.size()*255);
	data[0] = config.version;
	data[1] = tags.size();
    data[2] = config.modifyExisting? 1 : 0; // Bitmask
    data[3] = 0; // Unused

	uint8_t *header = data.data() + CONFIG_PACKET_HEADER;
	uint8_t *blockData = data.data() + headerSize;
	for (ConfigUpdateTag blockTag : tags)
	{
		uint8_t blockSize = 0;
		switch (blockTag)
		{
			case CONFIG_UPDATE_SENSOR:
				blockSize = storeConfig_Sensor(blockData, config);
				break;
			case CONFIG_UPDATE_PROCESSING:
				blockSize = storeConfig_Processing(blockData, config);
				break;
			case CONFIG_UPDATE_RESEGMENTATION:
				blockSize = storeConfig_Resegmentation(blockData, config);
				break;
			case CONFIG_UPDATE_REFINEMENT:
				blockSize = storeConfig_Refinement(blockData, config);
				break;
			default:
				break;
		}
		if (blockSize == 0)
			blockTag = CONFIG_UPDATE_INVALID;
		header[0] = blockTag;
		header[1] = blockSize;
		header += CONFIG_BLOCK_HEADER;
		blockData += blockSize;
	}
	assert(header-data.data() == headerSize);

	// Resize to actual value
	data.resize(blockData - data.data());
	return data;
}