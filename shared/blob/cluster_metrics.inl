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

#include "blob.hpp"

struct ClusterMetrics
{
	Vector2<uint64_t> moment = Vector2<uint64_t>::Zero();
	Vector2<uint64_t> momentVar = Vector2<uint64_t>::Zero();
	uint64_t momentCov = 0;
	uint32_t weight = 0;
	uint32_t number = 0;
	uint8_t minValue = 255, maxValue = 0;

	inline void add(Vector2<uint16_t> dot, uint8_t value, uint8_t weightFloor)
	{
		minValue = std::min(minValue, value);
		maxValue = std::max(maxValue, value);

		auto pt = dot.cast<uint64_t>();
		uint32_t w = std::max<int>(0, (int)value-weightFloor);
		moment += pt * w;
		momentVar += pt.cwiseSquare() * w;
		momentCov += pt.prod() * w;
		weight += w;
		number++;
	}
};

static inline Vector2<float> getCovarianceEVs(Vector2<float> variance, float covariance)
{ // Apply jacobi algorithm to get eigenvalues of covariance matrix
	float varMean = (variance.x() + variance.y()) / 2;
	float varDiff = (variance.x() - variance.y()) / 2;
	varDiff = std::sqrt(covariance*covariance + varDiff*varDiff);
	Vector2<float> eigenvalues(varMean-varDiff, varMean+varDiff);
	return eigenvalues;
}

static inline void deriveClusterShape(const ClusterMetrics &metrics, Vector2<float> &center, Vector2<float> &eigenvalues)
{
	center = (metrics.moment.cast<double>() / metrics.weight).cast<float>();

	// Calculate variances from weighted moments
	Vector2<float> varianceOrigin = metrics.momentVar.cast<float>() / metrics.weight;
	Vector2<float> variance = (varianceOrigin - center.cwiseSquare());
	float covariance = (float)metrics.momentCov / metrics.weight - center.prod();
	eigenvalues = getCovarianceEVs(variance, covariance);
}

template<typename Scalar>
static inline void estimateShapeFromPoints(std::vector<Vector2<Scalar>> points, Vector2<float> &center, Vector2<float> &eigenvalues)
{ // Supports cluster dots as well as original and refined edge points
	typedef typename std::conditional<std::numeric_limits<Scalar>::is_integer, uint32_t, float>::type accum_t;

	// Unbiased moments
	Vector2<accum_t> moment = Vector2<accum_t>::Zero();
	Vector2<accum_t> momentVar = Vector2<accum_t>::Zero();
	accum_t momentCov = 0;
	for (auto &point : points)
	{
		Vector2<accum_t> pt = point.template cast<accum_t>();
		moment += pt;
		momentVar += pt.cwiseSquare();
		momentCov += pt.prod();
	}
	center = (moment.template cast<double>() / points.size()).template cast<float>();

	// Calculate variances from moments
	Vector2<float> varianceOrigin = momentVar.template cast<float>() / points.size();
	Vector2<float> variance = (varianceOrigin - center.cwiseSquare());
	float covariance = (float)momentCov / points.size() - center.prod();
	eigenvalues = getCovarianceEVs(variance, covariance);
}

static inline float estimateClusterCircularity(const Cluster &cluster)
{
	// TODO: Account for smaller blobs becoming increasingly inaccurate
	float areaMatch = 4 * PI * cluster.dots.size() / (cluster.edge.size() * cluster.edge.size());
	return std::min(1.0f, areaMatch);
}

static inline float mergeCircularityIndicators(const Cluster &cluster, Vector2<float> center, Vector2<float> eigenvalues)
{
	// Can assume blobs of a significant size, but may still want to account for it
	int clusterSize = cluster.dots.size();
	float areaMatch = estimateClusterCircularity(cluster);
	float circularity = eigenvalues(0) / eigenvalues(1);
	float offPenalty = (center - cluster.centroid).squaredNorm();
	return circularity;
}

// Calibrated to match small clusters on well-focused OV9281 /w HSW9D4024 Lens, using only distrib (eigenvalues)
// But may depend on specific focus, lens and sensor used, as well lighting condition (e.g. halo)
const float sizeMediumFactor = 0.9685f, sizeLargeFactor = 0.9727f;
const float sizeMediumOffset = 1.135f, sizeLargeOffset = 0.725f;

static inline float mergeSizeIndicators(const Cluster &cluster, Vector2<float> eigenvalues)
{
	float sizeNaiveCircleSq = cluster.dots.size() / PI;
	float sizeDistribSq = 4 * eigenvalues(1);
	// Both overestimate a bit, use only one and calibrate for it
	return std::sqrt(sizeDistribSq);
}

static bool handleClusterResegmented(Cluster &cluster, const ClusterMetrics &all, const ClusterMetrics &certain, const BlobProcessingParameters &params)
{
	{ // Mixed metrics for centroid
		float a = (1-params.metrics.resegCenterCertainMix), c = params.metrics.resegCenterCertainMix;
		float mixedWeight = all.weight * a + certain.weight * c;
		Vector2<float> mixedMoment = all.moment.cast<float>() * a + certain.moment.cast<float>() * c;
		cluster.centroid = mixedMoment / mixedWeight;
	}

	Vector2<float> center;
	Vector2<float> eigenvalues;
	{ // Mixed metrics for shape
		ClusterMetrics mixed;
		float a = (1-params.metrics.resegShapeCertainMix), c = params.metrics.resegShapeCertainMix;
		mixed.weight = all.weight * a + certain.weight * c;
		mixed.moment = (all.moment.cast<float>() * a + certain.moment.cast<float>() * c).cast<uint64_t>();
		mixed.momentVar = (all.momentVar.cast<float>() * a + certain.momentVar.cast<float>() * c).cast<uint64_t>();
		mixed.momentCov = all.momentCov * a + certain.momentCov * c;
		deriveClusterShape(mixed, center, eigenvalues);
	}

	// Derive stats from major and minor axis (Eigenvalues)
	cluster.size = std::sqrt(4 * eigenvalues(1));
	cluster.circularity = eigenvalues(0) / eigenvalues(1); // square ratio
	cluster.reliability = certain.number;
	cluster.weight = all.weight;
	cluster.value = cluster.contrast + cluster.weight/20;
	return true;
}

static bool handleClusterSmall(Cluster &cluster, const uint8_t *frame, uint32_t stride, const BlobProcessingParameters &params)
{
	// Gather full metrics (dense weighted moments), and check contrast
	ClusterMetrics metrics = {};
	for (auto &dot : cluster.dots)
	{
		int value = frame[dot.y()*stride + dot.x()];
		metrics.add(dot, value, params.metrics.weightFloor);
	}
	float contrast = metrics.maxValue - metrics.minValue;
	if (contrast < params.filtering.minContrastValue)
		return false; // Probably just insignificant peak in bright area - ignore

	Vector2<float> eigenvalues;
	deriveClusterShape(metrics, cluster.centroid, eigenvalues);

	// Derive size and circularity from dense metrics (eigenvalues)
	cluster.size = std::sqrt(4 * eigenvalues(1));
	cluster.circularity = eigenvalues(0) / eigenvalues(1); // square ratio
	cluster.reliability = metrics.number;
	cluster.weight = metrics.weight;
	cluster.value = cluster.contrast + cluster.weight/20;
	return true;
}

static bool handleClusterMedium(Cluster &cluster, const uint8_t *frame, uint32_t stride, const BlobProcessingParameters &params)
{
	// Estimate shape from integer dense moments
	Vector2<float> center, eigenvalues;
	estimateShapeFromPoints(cluster.dots, center, eigenvalues);

	// Use centroid from accumulated integer dots, no contrast check
	//assert((center - cluster.centroid).norm() < 0.001); // They are exactly the same

	// Approximate size and circularity from rough metrics
	cluster.circularity = mergeCircularityIndicators(cluster, center, eigenvalues);
	cluster.size = mergeSizeIndicators(cluster, eigenvalues) * sizeMediumFactor - sizeMediumOffset;
	cluster.reliability = (float)cluster.dots.size() / 2;
	cluster.weight = weight - cluster.dots.size()*params.metrics.weightFloor;
	cluster.value = cluster.weight/20;
	return true;
}

static bool handleClusterLarge(Cluster &cluster, const uint8_t *frame, uint32_t stride, const BlobProcessingParameters &params)
{
	// Estimate shape from integer edge moments
	Vector2<float> center, eigenvalues;
	estimateShapeFromPoints(cluster.edge, center, eigenvalues);
	eigenvalues /= 2; // Correct for edge vs dense circle
	// This is NOT entirely accurate, needs edge to be sampled uniformly by angle
	// This is approximately true for circles, less so for eccentric ellipses

	// Use centroid from accumulated integer dots, no contrast check

	// Approximate size and circularity from rough metrics
	cluster.circularity = mergeCircularityIndicators(cluster, center, eigenvalues);
	cluster.size = mergeSizeIndicators(cluster, eigenvalues) * sizeLargeFactor - sizeLargeOffset;
	cluster.reliability = (float)cluster.edge.size();
	cluster.weight = cluster.dots.size()*(100 - params.metrics.weightFloor);
	cluster.value = cluster.weight/20;
	return true;
}