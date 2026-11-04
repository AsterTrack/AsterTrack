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

struct CCLParameters
{
	struct
	{
		int handle = 1; // Leave, Discard, Merge
		int minPointsMain = 5;
		int maxPointsSatellite = 5;
		int minAdvantage = 5;
		float extendFactor = 1.2f;
	} satellites;
};

struct ClassificationParameters
{
	int maxTileCount = 384;

	int smallThreshold = 200;
	int mediumThreshold = 600;

	// Classification 1: Whether to resegment first, or just accept cluster as-is
	// Goal: Smaller clusters that might have multiple merged blobs should be resegmented
	//       Larger ones likely to only contain one blob should not
	bool resegmentSingleClusters = false;
	int alwaysResegmentBelow = 5;
	int resegmentationLower = 1;
	int resegmentationUpper = 200;
	float resegmentMaxCircularity = 0.6f;

	// Classification 2: Whether to refine the cluster or not
	int refinementLower = 400;
	int refinementUpper = 0; // Effectively disabled
	float refinementMaxCircularity = 0.9f;
};

struct BlobFilteringParameters 
{
	int blobTinyThreshold = 1;
	int minContributingPixels = 5;
	float minContrastValue = 5;
};

struct BlobMetricsParameters 
{
	int weightFloor = 15;
	float resegCenterCertainMix = 0.6f;
	float resegShapeCertainMix = 0.2f;
};

struct BaseParameters
{
	bool blur = true;
	int radius = 1;
	float sigma = 0.5f;
	// TODO: Add box blur? Doesn't seem to perform any better at these low radii though
};

struct SSRParameters 
{
	int sigmaSteps = 4;
	float sigmaMin = 0.4f;
	float sigmaMax = 1.0f;
	float sigmaCurve = 0.8f;
	float sigmaTrunc = 2.5f;
};

struct MaximaHintParameters 
{
	int plateauThreshold = 245;
	int plateauFillOffset = 20;
	int minStable = 2;
	int minScale = 1;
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

struct BlobProcessingParameters 
{
	// Blob Detection
	ThresholdingParameters thresholds;
	CCLParameters ccl;
	// Preprocessing
	ClassificationParameters classification;
	BlobFilteringParameters filtering;
	BlobMetricsParameters metrics;
	// Resegmentation
	BaseParameters base;
	SSRParameters ssr;
	MaximaHintParameters maximaHints;
	FloodfillingParameters floodfilling;
	// Refinement
	RefinementParameters refinement;
};

#endif // PARAMETERS_H