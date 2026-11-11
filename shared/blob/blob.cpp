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

//#define LOG_MAX_LEVEL LDebug

#include "blob.hpp"
#include "detail.hpp"
#include "blur_kernels.inl"
#include "resegmentation.inl"
#include "refinement.inl"
#include "cluster_metrics.inl"

#include "util/log.hpp"
#include "util/util.hpp"

#include <cmath>


static HoughParameters estimateHoughParameters1(Cluster &blob);
static HoughParameters estimateHoughParameters2(Cluster &blob);

template<bool DEBUG>
static bool tryResegmentation(Cluster &&cluster, const uint8_t *frame, uint32_t stride, uint32_t width, uint32_t height,
	const BlobProcessingParameters &params, const PrecomputedKernels &kernels, BlobProcessingTimes &times, InternalBlobProcessingData &data,
	std::vector<Cluster> &subClusters);

template<bool DEBUG>
static bool tryRefinement(Cluster &cluster, const uint8_t *frame, uint32_t stride,
	const RefinementParameters params, const HoughParameters &hough,
	BlobProcessingTimes &times, InternalBlobProcessingData &data);

PrecomputedKernels precomputeKernels(const BlobProcessingParameters &params)
{
	PrecomputedKernels kernels;
	// Generate filter kernel for base blur
	kernels.base = discreteGaussianKernel(params.peakDetect.base.sigma, params.peakDetect.base.radius);
	normaliseKernel(kernels.base);
	// Generate filter kernels for Scale Space Representation
	int ssrScales = params.peakDetect.ssr.sigmaSteps;
	float ssrCurve = params.peakDetect.ssr.sigmaCurve;
	float sigmaMinCurved = std::pow(params.peakDetect.ssr.sigmaMin, ssrCurve);
	float sigmaStepCurved = (std::pow(params.peakDetect.ssr.sigmaMax, ssrCurve) - sigmaMinCurved)/std::max(1, ssrScales-1);
	float ssrGaussianTimes = 0;
	kernels.sigmas.resize(params.peakDetect.ssr.sigmaSteps);
	kernels.ssr.resize(params.peakDetect.ssr.sigmaSteps);
	for (int s = 0; s < ssrScales; s++)
	{
		float sigma = std::pow(sigmaMinCurved + s*sigmaStepCurved, 1.0f/ssrCurve);
		int radius = std::ceil(params.peakDetect.ssr.sigmaTrunc * sigma);
		kernels.sigmas[s] = sigma;
		kernels.ssr[s] = discreteGaussianKernel(sigma, radius);
		normaliseKernel(kernels.ssr[s]);
	}
	return kernels;
}

template<bool DEBUG>
std::vector<Cluster> handleClusterInternal(Cluster &&cluster, const uint8_t *frame, uint32_t stride, uint32_t width, uint32_t height,
	const BlobProcessingParameters &params, const PrecomputedKernels &kernels, BlobProcessingTimes &times, InternalBlobProcessingData &data)
{
	if (cluster.dots.size() < params.preproc.filter.minClusterPixels)
	{ // Almost certainly a single, tiny blob
		return {}; // Filtered out
	}

	if (cluster.dots.size() <= params.limits.mediumThreshold)
	{ // Compute weighted dense metrics for small clusters
		if (!handleClusterSmall(cluster, frame, stride, params))
			return {}; // Filtered out
	}
	else if (cluster.dots.size() <= params.limits.largeThreshold)
	{ // Compute simplified dense metrics for medium clusters
		if (!handleClusterMedium(cluster, frame, stride, params))
			return {}; // Filtered out
	}
	else
	{ // Compute edge-based metrics for large clusters
		if (!handleClusterLarge(cluster, frame, stride, params))
			return {}; // Filtered out
	}

	bool resegment = cluster.dots.size() < params.limits.resegment.alwaysBelow;
	if (cluster.dots.size() >= params.limits.resegment.lower && cluster.dots.size() <= params.limits.resegment.upper)
	{
		if (cluster.circularity <= params.limits.resegment.maxCircularity)
		{ // Small cluster is not perfectly circular, try resegmentation
			resegment = true;
		}
	}
	if (resegment)
	{
		std::vector<Cluster> subClusters;
		if (tryResegmentation<DEBUG>(std::move(cluster), frame, stride, width, height, params, kernels, times, data, subClusters))
			return subClusters;
		else // No other peaks, was just not very circular
			return { std::move(cluster) };
	}

	bool refine = false;
	if (cluster.dots.size() >= params.limits.refine.lower && cluster.dots.size() <= params.limits.refine.upper)
	{
		if (cluster.circularity >= params.limits.refine.minCircularity && cluster.circularity <= params.limits.refine.maxCircularity)
		{ // Large cluster is not perfectly circular, try refinement
			refine = true;
		}
	}
	if (refine)
	{
		HoughParameters hough = estimateHoughParameters1(cluster);
		if (DEBUG && data.debugOverrideHoughParams)
			hough = data.explicitHoughParams;
		if (tryRefinement<DEBUG>(cluster, frame, stride, params.refinement, hough, times, data))
			return { std::move(cluster) };
		else // Found no partially occluded blob, was just not very circular
			return { std::move(cluster) };
	}

	// No additional processing was done
	return { std::move(cluster) };
}

// Only used in emulation
template std::vector<Cluster> handleClusterInternal<true>(Cluster &&cluster, const uint8_t *frame, uint32_t stride, uint32_t width, uint32_t height,
	const BlobProcessingParameters &params, const PrecomputedKernels &kernels, BlobProcessingTimes &times, InternalBlobProcessingData &data);

std::vector<Cluster> handleCluster(Cluster &&cluster, const uint8_t *frame, uint32_t stride, uint32_t width, uint32_t height,
	const BlobProcessingParameters &params, const PrecomputedKernels &kernels, BlobProcessingTimes &times)
{
	// No debug, only images and refined edge/outliers are actually written and reused each frame, plus temporary maximaHints
	thread_local InternalBlobProcessingData data = {};
	return handleClusterInternal<false>(std::move(cluster), frame, stride, width, height, params, kernels, times, data);
}

template<bool DEBUG>
static bool tryResegmentation(Cluster &&cluster, const uint8_t *frame, uint32_t stride, uint32_t width, uint32_t height,
	const BlobProcessingParameters &params, const PrecomputedKernels &kernels, BlobProcessingTimes &times, InternalBlobProcessingData &data,
	std::vector<Cluster> &subClusters)
{
	TimePoint_t dt0, dt1;

	const uint8_t *baseImage = frame;
	Bounds2i baseBounds(0, 0, width, height);
	const int range = 1; // Range beyond bounds that checkMaximumArea accesses baseImage in

	Bounds2i bounds = cluster.bounds.cast<int>();
	if (bounds.size() < params.preproc.filter.minCertainPixels*2)
	{ // TODO: This may connect clusters for resegmentation even though they aren't competing, meaning one blob may consume area of another - bad!
		bounds.extendBy(params.floodfilling.blob.allowBoundsExpansion);
	}
	// Limit bounds by baseBounds, accounting for range
	bounds.overlapWith(baseBounds.extendedBy(-range));
	// TODO: may connect clusters for resegmentation even though they aren't competing, meaning one blob may consume area of another - bad!
	// made some attempts to mitigate, but didn't work so well

	dt0 = sclock::now();

	if (params.peakDetect.base.blur)
	{ // Calculate partial blur (and store for resegmentation)
		data.baseImage.resize(stride*height);
		data.tempImage.resize(stride*height);
		// Update bounds to be blurred
		bounds.extendBy(range); // Add range since it needs to be blurred
		bounds.overlapWith(baseBounds.extendedBy(-params.peakDetect.base.radius));
		applySeparableKernel(frame, data.baseImage.data(), data.tempImage.data(), stride, bounds, kernels.base);
		baseImage = data.baseImage.data();
		bounds.extendBy(-range); // Remove range to make it implicit
	}

	dt1 = sclock::now();
	times.blurTimeUS += dtUS(dt0, dt1);

	/**
	* Find peaks in clusters to detect merged blobs
	* Follow local maximas up the scale tree to determine if they are real blobs or noise
	* Applies per previously segmented cluster, expecting one or more real blobs in that cluster
	*/

	dt0 = sclock::now();

	auto calcGaussian = [&](int scale, Eigen::Vector2i dot) -> uint8_t
	{
		return (uint8_t)calcKernelBorder(frame, stride, width, height, dot, kernels.ssr[scale]);
	};

	// Find maxima hints
	data.maximaHints = FindMaximaHints<DEBUG>(
		baseImage, stride, width, height,
		kernels.ssr.size(), calcGaussian, bounds,
		params.peakDetect.maximaHints,
		cluster, data.maximaStages,
		times.localMaxTimeUS, times.maxIterTimeUS, times.finalCheckTimeUS);

	dt1 = sclock::now();
	times.maximaTimeUS += dtUS(dt0, dt1);

	if (cluster.dots.size() >= params.limits.resegment.alwaysBelow)
	{
		if (data.maximaHints.size() == 0 || (data.maximaHints.size() == 1 && !params.limits.resegment.alsoSingle))
			return false;
	}

	/**
	* Re-segment clusters based on hints for local peaks
	* Use competitive floodfilling from those peaks to find maximum area without conflicts with nearby merged blobs
	*/

	dt0 = sclock::now();

	subClusters = ResegmentCluster<DEBUG>(
		baseImage, stride, width, height,
		bounds, cluster, data.maximaHints, params,
		data.floodfillStages, data.resegmentationMasks, data.iterativeCenters);

	dt1 = sclock::now();
	times.resegTimeUS += dtUS(dt0, dt1);

	return true;
}

template<bool DEBUG>
static bool tryRefinement(Cluster &cluster, const uint8_t *frame, uint32_t stride,
	const RefinementParameters params, const HoughParameters &hough,
	BlobProcessingTimes &times, InternalBlobProcessingData &data)
{
	/**
	* Refinement methods for large clusters assuming them to be one blob
	*/

	auto t1 = sclock::now();

	// Refine the cluster edge using the grayscale gradient
	refineBlobEdge(cluster.edge, frame, stride, data.edgeRefined, params.targetEdgeVal, params.maxEdgeOffsetPX);

	auto t2 = sclock::now();

	// Vote on best parameters using a hough transform
	int radiusStep = -1;
	Vector2<float> center;
	if (!getRefinementEstimate(data.edgeRefined, hough, radiusStep, center))
	{ // No better estimation of cluster
		LOG(LCameraBlob, LDebug, "Failed to refine cluster of %d edge points!", (int)cluster.edge.size());
		return false;
	}

	auto t3 = sclock::now();

	// Mark already unlikely edge points as outliers
	data.edgeOutliers.resize(data.edgeRefined.size());
	float radius = hough.radiusMin + radiusStep * hough.radiusStep;
	float radiusSq = radius * radius;
	float circleWidth2Sq = (radius+hough.circleWidth)*(radius+hough.circleWidth) - radiusSq;
	int perimeterCnt = 0;
	for (int i = 0; i < data.edgeRefined.size(); i++)
	{
		data.edgeOutliers[i] = std::abs((data.edgeRefined[i]-center).squaredNorm() - radiusSq) > circleWidth2Sq;
		if (!data.edgeOutliers[i]) perimeterCnt++;
	}
	if (perimeterCnt == 0)
	{ // No better estimation of cluster
		LOG(LCameraBlob, LDebug, "Failed to refine cluster of %d edge points after best estimate had no inlier edge!", (int)cluster.edge.size());
		return false;
	}

	auto t4 = sclock::now();

	// Iteratively refine parameters to fit a set of inlier edge points
	Vector2<float> houghCenter = center;
	perimeterCnt = iterativeRefinement(center, radius, data.edgeRefined, data.edgeOutliers, params.iterations);
	if (perimeterCnt == 0)
	{ // No better estimation of cluster
		LOG(LCameraBlob, LDebug, "Failed to refine cluster of %d edge points after iterative refinement left no inlier edge!", (int)cluster.edge.size());
		return false;
	}

	auto t5 = sclock::now();

	 // TODO: Overhaul refinement
	 // Can much better estimate hough parameters with circularity for better execution times
	 // Need to fit ellipse to set axis (with future correction for distortions) and thus circularity
	 // May want to have reliability measure for future streaming packet types

	// Determine derivative cluster parameters (see also cluster_metrics.inl)
	cluster.centroid = center;
	cluster.radius = radius;
	cluster.circularity = (float)perimeterCnt/cluster.edge.size();
	cluster.method = METRICS_REFINED_EDGE_FIT;
	float reliability = cluster.dots.size() * ((float)perimeterCnt/cluster.edge.size());

	times.refineTimeUS += dtUS(t1, t5);

	LOG(LCameraBlob, LDebug, "Refined point from (%fpx, %fpx) to (%fpx, %fpx) (%fpx), reliability %.2f",
		houghCenter.x(), houghCenter.y(), cluster.centroid.x(), cluster.centroid.y(), 
		(cluster.centroid - houghCenter).norm(), reliability);

	LOG(LCameraBlob, LDebug, "Took a total of %fms! Refining: %fms - Hough: %fms - Optimising: %fm",
		dtMS(t1, sclock::now()), dtMS(t1, t2), dtMS(t2, t3), dtMS(t4, t5));

	return true;
}

static HoughParameters estimateHoughParameters1(Cluster &blob)
{
	HoughParameters hough;
	hough.boundsMid = blob.bounds.center<float>();
	hough.boundsPX = blob.bounds.extends().cast<int>();
	//int boundsMin = std::min(hough.boundsPX.x(), hough.boundsPX.y());
	int boundsMax = std::max(hough.boundsPX.x(), hough.boundsPX.y());

	// Define initial expected parameter range for radius and position if possible
	float radiusMax = boundsMax*0.9;
	hough.radiusMin = boundsMax*0.4f;
	hough.positionStep = boundsMax/12.0f;
	hough.circleWidth = 0.6 * std::sqrt(hough.positionStep*hough.positionStep + hough.positionStep*hough.positionStep);
	hough.radiusRange = (int)std::ceil((radiusMax-hough.radiusMin)/(hough.circleWidth*1.5f));
	hough.radiusStep = (radiusMax-hough.radiusMin)/(hough.radiusRange-1);

	LOG(LCameraBlob, LDebug, "Parameters: %f width, %f pos step (%f its), %f-%f radius, %f step (%d its)",
		hough.circleWidth, hough.positionStep, boundsMax/hough.positionStep,
		hough.radiusMin, radiusMax, hough.radiusStep, hough.radiusRange);

	return hough;
}

static HoughParameters estimateHoughParameters2(Cluster &blob)
{
	HoughParameters hough;
	hough.boundsMid = blob.bounds.center<float>();
	hough.boundsPX = blob.bounds.extends().cast<int>();
	//int boundsMin = std::min(hough.boundsPX.x(), hough.boundsPX.y());
	int boundsMax = std::max(hough.boundsPX.x(), hough.boundsPX.y());

	// Define initial expected parameter range for radius and position if possible
	float radiusMax = boundsMax*0.6 + 0.005*boundsMax;
	hough.radiusMin = boundsMax*0.45f;
	hough.radiusStep = (radiusMax-hough.radiusMin)/(hough.radiusRange-1);
	hough.radiusRange = (int)(6 + boundsMax/15);
	float expectedRadius = boundsMax*0.5f;
	//hough.positionStep = 0.5f + 0.1f * expectedRadius;
	hough.positionStep = hough.radiusStep;
	//hough.circleWidth = 0.6f * std::sqrt(hough.positionStep*hough.positionStep + hough.positionStep*hough.positionStep);
	hough.circleWidth = hough.radiusStep*2.0f;

	LOG(LCameraBlob, LDebug, "Parameters: %f width, %f pos step (%f its), %f-%f radius, %f step (%d its)",
		hough.circleWidth, hough.positionStep, boundsMax/hough.positionStep,
		hough.radiusMin, radiusMax, hough.radiusStep, hough.radiusRange);

	return hough;
}