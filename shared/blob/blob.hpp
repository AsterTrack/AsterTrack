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

#ifndef BLOB_H
#define BLOB_H

#include "parameters.hpp"

#include "report.hpp"

#include "util/eigendef.hpp"

// Cluster of pixel dots with bounds that define a point (centroid)
struct Cluster
{
	uint32_t ptCnt = 0;
	Bounds2<uint16_t> bounds = Bounds2<uint16_t>();
	Vector2<float> centroid = Vector2<float>::Zero();
	std::vector<Vector2<uint16_t>> dots;
	std::vector<Vector2<uint16_t>> edge;
	Vector2<float> axis;		// Eigenvalues estimated from dots or edge (varying accuracy)
	float radius;				// Estimate of the radius in pixels, doesn't scale well with small blobs
	float circularity;			// Measure of how circular the cluster is
	ClusterMetricMethod method;

	Cluster() {}
	Cluster(float x, float y, Bounds2<uint16_t> b, uint32_t cnt) : ptCnt(cnt), bounds(b), centroid(x,y) {}
};

struct PrecomputedKernels
{
    std::vector<float> base;
	std::vector<float> sigmas;
    std::vector<std::vector<float>> ssr;
};

struct BlobProcessingTimes
{
	int blurTimeUS, maximaTimeUS, localMaxTimeUS, maxIterTimeUS;
	int finalCheckTimeUS, resegTimeUS, refineTimeUS;
};

PrecomputedKernels precomputeKernels(const BlobProcessingParameters &params);

std::vector<Cluster> handleCluster(Cluster &&cluster, const uint8_t *frame, uint32_t stride, uint32_t width, uint32_t height,
	const BlobProcessingParameters &params, const PrecomputedKernels &kernels, BlobProcessingTimes &times);

#endif // BLOB_H