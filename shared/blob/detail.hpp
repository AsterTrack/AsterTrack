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

// Parameters to find initial cluster to refine
struct HoughParameters
{
	Vector2<int> boundsPX;
	Vector2<float> boundsMid;

	float radiusMin, radiusStep;
	int radiusRange;

	float circleWidth;
	float positionStep;
};

// A stable peak found in image
struct ClusterPeakHint
{
	Eigen::Vector2i peak;
	int scale;
	int certainty;
	int area;
};

// Exclusively used for debug output
struct ScaleCenter
{
	Eigen::Vector2f center;
	int scale;
};
// Exclusively used for debug output
struct BlobEmulImage
{
	std::vector<uint8_t> image;
	std::string label;
};

struct Cluster;
struct BlobProcessingParameters;
struct RefinementParameters;
struct HoughParameters;

bool handleClusterSingle(Cluster &blob, const uint8_t *frame, uint32_t stride, const BlobProcessingParameters &params);

HoughParameters estimateHoughParameters1(Cluster &blob);
HoughParameters estimateHoughParameters2(Cluster &blob);

bool refineCluster(Cluster &blob, const uint8_t *frame, uint32_t stride,
	const RefinementParameters params, const HoughParameters &hough,
	std::vector<Vector2<float>> &edgeRefined, std::vector<bool> &edgeOutliers);
