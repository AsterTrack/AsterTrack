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

#include "util/eigendef.hpp"

#include <cmath>
#include <cstdint>

#define STREAM_PACKET_HEADER_SIZE		1
#define STREAM_PACKET_BLOB_SIZE			6

enum StreamPacketType
{
	STREAM_POINTS_PRECISE,      // Default format optimised for smaller, circular, accurate point blobs
	STREAM_PACKET_MAX
};

enum ClusterMetricMethod : uint8_t
{
	METRICS_NONE = 0,
	METRICS_DENSE = 1,
	METRICS_INTEGER = 2,
	METRICS_SPARSE = 3,
	METRICS_RESEGMENTED_DENSE = 4,
	METRICS_RESEGMENTED_UNCERTAIN = 5,
	METRICS_REFINED_EDGE_FIT = 6,
	METRICS_UNUSED = 7,
	METRICS_MAX = 7,
};

static const char* ClusterMetricsLabel[METRICS_MAX+1] =
{
	"None",
	"Small",
	"Medium",
	"Large",
	"Segment",
	"Segment (Discarded)",
	"Refined",
	"Unknown"
};

// Forward-declared opaque structs
struct BlobProperty;
struct PreprocessingParameters;

void correctBlobProperties(BlobProperty &blob, const CameraMode &mode);
void evaluateBlobProperties(BlobProperty &blob, const PreprocessingParameters &params);
