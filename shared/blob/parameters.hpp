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

#ifndef PARAMETERS_H
#define PARAMETERS_H

#include <stdint.h>

struct ThresholdingParameters
{
	int absolute = 100;
	int edge = 10;
};

struct BlobProcessingLimits
{
	// Mask Fetching Limit
	int maxTileCount = 384;

	// Classification 1: Preprocessing with basic metrics
	int mediumThreshold = 200;
	int largeThreshold = 600;

	// Classification 2: Conditions to resegment merged clusters to separate them
	struct
	{
		int lower = 1;
		int upper = 200;
		float maxCircularity = 0.6f;
		int alwaysBelow = 5;
		bool alsoSingle = false;
	} resegment;

	// Classification 3: Conditions to refine accuracy of large blobs in face of occlusions
	struct
	{
		int lower = 400;
		int upper = 0; // Effectively disabled
		float maxCircularity = 0.95f;
		float minCircularity = 0.6f;
	} refine;
};

struct BlobPreprocessingParameters
{
	struct Satellites
	{
		int handle = 1; // Leave, Discard, Merge
		int minPointsMain = 5;
		int maxPointsSatellite = 5;
		int minAdvantage = 5;
		float extendFactor = 1.2f;
	} satellites;

	struct Filtering
	{
		int minClusterPixels = 1;
		int minCertainPixels = 5;
		float minContrastValue = 5;
	} filter;

	struct Metrics
	{
		float resegCenterCertainMix = 0.6f;
		float resegShapeCertainMix = 0.2f;
		int weightFloor = 15;
	} metrics;
};

struct ClusterPeakParameters 
{
	struct Base
	{
		bool blur = true;
		int radius = 1;
		float sigma = 0.5f;
	} base;

	struct SSR
	{
		int sigmaSteps = 4;
		float sigmaMin = 0.4f;
		float sigmaMax = 1.0f;
		float sigmaCurve = 0.8f;
		float sigmaTrunc = 2.5f;
	} ssr;

	struct MaximaHint
	{
		int plateauThreshold = 245;
		int plateauFillOffset = 20;
		int minStable = 2;
		int minScale = 1;
	} maximaHints;
};

struct FloodfillingParameters 
{
	bool pedantic = true;

	struct
	{
		int min = 15;
		int step = 40, minSubStep = 5;
		int acceptableLoss = 5;
	} threshold;

	struct
	{
		float peakMinimumRatio = 8.0f;
		float limitExpansionFactor = 1.2f;
		float limitExpansionBase = 0.3f;
		int allowBoundsExpansion = 1;
	} blob;
};

struct RefinementParameters 
{
	int targetEdgeVal = 100;
	float maxEdgeOffsetPX = 2.0f;
	int iterations = 10;
};

enum BlobProcessingSchedule : uint8_t
{
	SCHEDULE_CIRCULAR		= 1, // Handle all blobs equally, send a single STREAM_POINTS_PRECISE packet
	// Future plans:
	//SCHEDULE_POINT_ONLY	= 2, // Handle small blobs only and send a siingle STREAM_POINTS_PRECISE packet
	//SCHEDULE_POINT_PRIO	= 3, // Handle small blobs first and send a STREAM_POINTS_PRECISE packet, with a followup for larger blobs as processing time allows

	// Future flags
	SCHEDULE_FLAG_MASK		= 0xE0,
	//SCHEDULE_DROP_BLOBS		= 0x80, // Prefer dropping blobs instead of frames, prioritising frame pacing over all blobs (maxTileCount is always a limit)
};

struct BlobProcessingParameters 
{
	BlobProcessingSchedule schedule;
	// Blob Detection
	ThresholdingParameters thresholds;
	BlobPreprocessingParameters preproc;
	BlobProcessingLimits limits;
	// Resegmentation
	ClusterPeakParameters peakDetect;
	FloodfillingParameters floodfilling;
	// Refinement
	RefinementParameters refinement;
};

#endif // PARAMETERS_H