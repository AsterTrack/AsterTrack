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

#ifndef EMULATION_H
#define EMULATION_H

#include "emulation/detection.hpp" // Simplified replacement for the blob detection subsystem

#include "blob/qpu_blob_tiled.hpp" // To re-evaluate blob detection program layout and coverage

#include "blob/blob.hpp" // Exact copy of the blob refinement subsystem
#include "blob/detail.hpp" // Internals of blob processing
#include "blob/blur_kernels.inl" // Kernels used for blurring image

#include "server/server.hpp"
#include "pipeline/record.hpp"
#include "device/tracking_camera.hpp"
#include "ui/gl/visualisation.hpp"

#include "util/eigendef.hpp"
#include "util/eigenutil.hpp"
#include "util/log.hpp"

#include <vector>

// Immediate results and debug data of emulated blob detection 
struct BlobEmulationResults
{
	// Associated Info
	FrameID frameID;
	int width, height;
	Bounds2f boundsRel;

	// Detection/Segmentation
	std::vector<Cluster> clusters;
	std::vector<VisPoint> maskVerts, maskCenterVerts, maskEdgeVerts;
	// Resegmented clusters
	std::vector<Cluster> resegmentedClusters;
	std::vector<VisPoint> resegmentedBlobs;
	// Additional refined blobs
	std::vector<VisPoint> refinedBlobs;
	std::vector<VisPoint> edgeRefinedVerts;
	// Final blobs
	std::vector<VisPoint> emulatedBlobs;
	std::vector<VisPoint> edgeOriginalVerts;
	// Labels
	std::vector<SceneLabel> labels;

	// Image debug data
	std::vector<BlobEmulImage> tempImages;
	std::vector<BlobEmulImage> ssrImages;
	std::vector<BlobEmulImage> floodfillStages;
	std::vector<BlobEmulImage> resegmentationMasks;

	// Point debug data
	std::vector<Eigen::Vector3f> maximaHints;
	std::vector<std::vector<Eigen::Vector3f>> maximaHintStages;
	std::vector<Eigen::Vector3f> peripheralCenters;
};

// Base emulation-only parameters
static float baseSigma = 0.3f;
static int boxBlurIterations = 3;

// Refinement
static bool forceHoughParams = false;
static HoughParameters forcedHoughParams = {};

// Version of handleCluster that optionally populates debug data if DEBUG is true
template<bool DEBUG>
std::vector<Cluster> handleClusterInternal(Cluster &&cluster, const uint8_t *frame, uint32_t stride, uint32_t width, uint32_t height,
	const BlobProcessingParameters &params, const PrecomputedKernels &kernels, BlobProcessingTimes &times, InternalBlobProcessingData &data);

static std::shared_ptr<BlobEmulationResults> performCameraEmulation(const TrackingCameraState &camera, std::shared_ptr<const CameraImage> &frame)
{
	std::shared_ptr<BlobEmulationResults> result = std::make_shared<BlobEmulationResults>();
	result->frameID = frame->frameID;
	result->width = frame->width;
	result->height = frame->height;
	result->boundsRel = frame->boundsRel;

	/**
	 * Preparation - layout, spaces, transformations
	 */

	TimePoint_t t_prep = sclock::now();

	// Fetch camera & blob detection configuration
	CameraConfig config = GetState().cameraConfig.getCameraConfig(camera.id);

	// Emulate program layout that determines where blob detection is applied on
	ProgramLayout layout = SetupProgramLayout(config.width, config.height, 8);

	// Overlap QPU program layout with bounds of image (may be subsection of frame)
	Bounds2i proc = frame->boundsPx;
	//proc.extendBy(Eigen::Vector2i(-2, -2)); // Not necessary, the edge might have less blobs than camera, but not more
	// Keeping a 2px margin would just keep that edge empty and thus prevent potentially misleading differences between emulation and camera
	proc.overlapWith(layout.validMaskRect);

	// Transform from frame space into image pixel space (may be a subsection of frame)
	proc.min -= frame->boundsPx.min;
	proc.max -= frame->boundsPx.min;
	auto size = Eigen::Vector2i(frame->width, frame->height), bounds = frame->boundsPx.extends();
	proc.min = proc.min.cwiseProduct(size).cwiseQuotient(bounds);
	proc.max = proc.max.cwiseProduct(size).cwiseQuotient(bounds);

	// Transform all results from image pixel space back to frame space
	Eigen::Vector2f camPixFactor((float)frame->boundsPx.extends().x()/frame->width, (float)frame->boundsPx.extends().y()/frame->height);
	Eigen::Vector2f camPixOffset = frame->boundsPx.min.cast<float>();
	auto emulPix2Cam = [=](Eigen::Vector2f px)
	{
		px = px + Eigen::Vector2f(0.5f,0.5f);
		px = px.cwiseProduct(camPixFactor) + camPixOffset;
		return pix2cam<float>(camera.pipeline->mode, px);
	};

	// Set pixel values for visualisation only
	float ImgPixelSize = 1.0f / config.width * camPixFactor.x();

	// CV image manipulation
	Bounds2i imageRect(0, 0, frame->width, frame->height);
	int stride = frame->width;
	int width = frame->width, height = frame->height;
	auto &params = config.blobProcessing;

	/**
	 * Preparing image with blurring and creating a SSR (Scale Space Representation)
	 */

	TimePoint_t t_base = sclock::now();

	// Base image with optional blurring
	PrecomputedKernels kernels = precomputeKernels(params);
	std::vector<uint8_t> fullBaseImage(frame->image.size());
	std::vector<uint8_t> tempImage(frame->image.size());
	std::vector<float> baseKernel;
	Bounds2i baseBounds = imageRect;
	float baseGaussianTime = 0, baseBoxBlurTime = 0;
	if (params.peakDetect.base.blur)
	{ // Blur base image, has added jpeg noise anyway so never exactly the same as from the camera

		// Real gaussian blur
		TimePoint_t dt0 = sclock::now();
		auto bounds = imageRect.extendedBy(-params.peakDetect.base.radius);
		applySeparableKernel(frame->image.data(), fullBaseImage.data(), tempImage.data(), stride, bounds, kernels.base);
		TimePoint_t dt1 = sclock::now();
		baseGaussianTime = dtMS(dt0, dt1);
		result->tempImages.emplace_back(fullBaseImage, 
			asprintf_s("Base Gaussian Blur - Sigma %f, Radius %d - %fms###BaseGaussian",
				params.peakDetect.base.sigma, params.peakDetect.base.radius, baseGaussianTime));
		proc.overlapWith(bounds.extendedBy(-2));
		baseBounds = bounds;

		// Box blur alternative (really only good for large sigmas > ~10)
		std::vector<uint8_t> boxGaussian = frame->image;
		dt0 = sclock::now();
		auto boxBounds = imageRect;
		std::vector<int> boxes(boxBlurIterations);
		auto actualParams = generateGaussianBlurBoxes(params.peakDetect.base.sigma, boxes);
		applyBoxFilters(frame->image.data(), boxGaussian.data(), tempImage.data(), stride, boxBounds, boxes);
		dt1 = sclock::now();
		baseBoxBlurTime = dtMS(dt0, dt1);
		result->tempImages.emplace_back(boxGaussian, 
			asprintf_s("Base Box Blur - Sigma %f, Radius %d, Boxes %d - %fms###BaseBox", 
				actualParams.first, actualParams.second, (int)boxes.size(), baseBoxBlurTime));
		//proc.overlapWith(boxBounds.extendedBy(-2));
		//baseBounds = boxBounds;
	}
	else
	{
		fullBaseImage = frame->image;
		result->tempImages.emplace_back(fullBaseImage, "Base Gaussian Blur###BaseGaussian");
		result->tempImages.emplace_back(fullBaseImage, "Base Box Blur###BaseBox");
		result->tempImages.emplace_back(fullBaseImage, "Base Gaussian Blur (Partial)###BasePart");
	}

	TimePoint_t t_ssr = sclock::now();

	// Precalculate full SSR (Scale Space Representation) of image
	std::vector<std::vector<uint8_t>> ssrGaussians(kernels.ssr.size(), frame->image);
	float ssrGaussianTimes = 0;
	for (int s = 0; s < kernels.ssr.size(); s++)
	{
		int radius = (kernels.ssr[s].size()-1)/2;
		TimePoint_t dt0 = sclock::now();
		applySeparableKernel(fullBaseImage.data(), ssrGaussians[s].data(), tempImage.data(), stride, baseBounds.extendedBy(-radius), kernels.ssr[s]);
		TimePoint_t dt1 = sclock::now();
		ssrGaussianTimes += dtMS(dt0, dt1);
		result->ssrImages.emplace_back(ssrGaussians[s], asprintf_s("Gaussian %d - Sigma %f, Radius %d - %fms", s, kernels.sigmas[s], radius, dtMS(dt0, dt1)));
	}

	LOG(LCameraBlob, LInfo, "Calculating base image took %fms (%fms for box blur), full gaussian SSR took %fms",
		baseGaussianTime, baseBoxBlurTime, ssrGaussianTimes);

	/**
	 * Emulate masking and CCL (Connected Component Labelling)
	 * Complete re-implementation of camera code in a simple, non-performance-sensitive way
	 */

	TimePoint_t t_masking = sclock::now();

	// Perform emulated blob detection on parts of the image
	performBlobDetection(config, proc,
		fullBaseImage.data(), frame->width, frame->height, frame->width,
		result->clusters);
	// NOTE: Applying on fullBaseImage, not frame->image, since jpeg noise distorts it anyway

	TimePoint_t t_masking_end = sclock::now();

	LOG(LCameraBlob, LInfo, "Emulated masking and CCL in %fms, found %d clusters",
		dtMS(t_masking, t_masking_end), (int)result->clusters.size());

	{ // Update mask visualisation
		for (const auto &clusters : result->clusters)
		{
			for (const auto &dot : clusters.dots)
			{
				VisPoint vert;
				vert.pos.head<2>() = emulPix2Cam(dot.cast<float>());
				vert.pos.z() = 0.2f;
				vert.size = ImgPixelSize;
				if (centerMask.test(dot.y()*frame->width+dot.x()))
				{
					vert.color = Color{ 0.2f, 0.8f, 0.2f, 0.5f };
					result->maskCenterVerts.push_back(vert);
				}
				if (edgeMask.test(dot.y()*frame->width+dot.x()))
				{
					vert.color = Color{ 0.2f, 0.2f, 0.8f, 0.5f };
					result->maskEdgeVerts.push_back(vert);
				}
				{
					vert.color = Color{ 0.2f, 0.6f, 0.6f, 0.6f };
					result->maskVerts.push_back(vert);
				}
			}
		}
	}

	// Temporary output for debug
	InternalBlobProcessingData debugData = {};
	debugData.tempImage = std::move(tempImage); // Reuse allocation
	debugData.debugOverrideHoughParams = forceHoughParams;
	debugData.explicitHoughParams = forcedHoughParams;

	// Stats for debug
	BlobProcessingTimes times = {};
	int resegCount = 0, refineCount = 0;

	// Precalculated SSR gaussian images
	auto queryGaussian = [&ssrGaussians, stride](int scale, Eigen::Vector2i dot) -> uint8_t
	{
		return ssrGaussians[scale][dot.y()*stride + dot.x()];
	};

	for (auto &originalCluster : result->clusters)
	{

		for (auto &edge : originalCluster.edge)
		{ // Update visualisation using original edge
			VisPoint vert;
			vert.pos.head<2>() = emulPix2Cam(edge.cast<float>());
			vert.pos.z() = 0.1f;
			vert.size = ImgPixelSize/3;
			vert.color = Color{ 0.4f, 0.6f, 1.0f, 1.0f };
			result->edgeOriginalVerts.push_back(vert);
		}

		// Not necessary, but used as markers for resegmentation/refinement
		debugData.maximaHints.clear();
		debugData.edgeRefined.clear();

		Cluster copyCluster = originalCluster;
		std::vector<Cluster> subClusters = handleClusterInternal<true>(std::move(copyCluster),
			frame->image.data(), stride, width, height, params, kernels,
			times, debugData);

		for (auto &cluster : subClusters)
		{
			BlobProperty properties(cluster.radius * camera.pipeline->mode.PixelFactor, cluster.circularity, cluster.method);
			correctBlobProperties(properties, camera.pipeline->mode);
			cluster.radius = properties.size * camera.pipeline->mode.PixelSize;
			cluster.circularity = properties.circularity;
		}

		if (debugData.maximaHints.size() > 0)
		{ // Was resegmented
			resegCount++;

			for (auto &hint : debugData.maximaHints)
			{
				Eigen::Vector2f blob2D = emulPix2Cam(hint.peak.cast<float>());
				float size = (hint.scale+1) * ImgPixelSize/3;
				result->maximaHints.push_back(Eigen::Vector3f(blob2D.x(), blob2D.y(), size));
			}

			for (auto &cluster : subClusters)
			{ // Update point visualisation
				VisPoint vert;
				vert.pos.head<2>() = emulPix2Cam(cluster.centroid);
				vert.pos.z() = 0.1f;
				vert.size = cluster.radius * 2 * ImgPixelSize;
				vert.color = Color{ 1, 0, 0, 1 };
				result->resegmentedBlobs.push_back(vert);
			}

			{
				SceneLabel label;
				label.position = emulPix2Cam(originalCluster.centroid).homogeneous();
				label.radius = originalCluster.radius * ImgPixelSize * 2; // -1 to 1 space
				label.id = 457865 * (originalCluster.centroid * PixelFactor * 5).cast<int>().prod(); // Attempt to retain ID across slight parameter changes
				label.text = asprintf_s("Resegmented:\nDots: %d\nRadius %.2fpx\nCircularity %.2f",
					(int)originalCluster.dots.size(), originalCluster.radius, originalCluster.circularity);
				label.color = Color{ 1, 0, 0, 1 };
				result->labels.push_back(label);
			}
		}

		if (debugData.edgeRefined.size() > 0)
		{ // was refined
			refineCount++;

			for (int e = 0; e < debugData.edgeRefined.size(); e++)
			{ // Update visualisation using temporary edgeRefined
				VisPoint vert;
				vert.pos.head<2>() = emulPix2Cam(debugData.edgeRefined[e]);
				vert.pos.z() = 0.1f;
				vert.size = ImgPixelSize/3;
				if (debugData.edgeOutliers[e])
					vert.color = Color{ 0.2f, 0.8f, 0.8f, 1.0f };
				else
					vert.color = Color{ 0.8f, 0.8f, 0.2f, 1.0f };
				result->edgeRefinedVerts.push_back(vert);
			}

			for (auto &cluster : subClusters)
			{ // Update point visualisation
				VisPoint vert;
				vert.pos.head<2>() = emulPix2Cam(cluster.centroid);
				vert.pos.z() = 0.1f;
				vert.size = cluster.radius * 2 * ImgPixelSize;
				vert.color = Color{ 1, 0, 0, 1 };
				result->refinedBlobs.push_back(vert);
			}
		}

		std::move(std::begin(subClusters), std::end(subClusters), std::back_inserter(result->resegmentedClusters));
	}

	result->floodfillStages = std::move(debugData.floodfillStages);
	result->resegmentationMasks = std::move(debugData.resegmentationMasks);

	// Update debug visualisation
	result->maximaHintStages.resize(debugData.maximaStages.size());
	for (int s = 0; s < debugData.maximaStages.size(); s++)
	{
		auto &stage = debugData.maximaStages[s];
		for (auto &peaks : stage)
		{
			Eigen::Vector2f blob2D = emulPix2Cam(peaks.center.cast<float>());
			float size = (peaks.scale+1) * ImgPixelSize/3;
			result->maximaHintStages[s].push_back(Eigen::Vector3f(blob2D.x(), blob2D.y(), size));
		}
	}

	for (auto &itCenter : debugData.iterativeCenters)
	{
		Eigen::Vector2f blob2D = emulPix2Cam(itCenter.center);
		float size = (itCenter.scale+1) * ImgPixelSize/3;
		result->peripheralCenters.push_back(Eigen::Vector3f(blob2D.x(), blob2D.y(), size));
	}

	// Update point visualisation
	for (auto &cluster : result->resegmentedClusters)
	{
		VisPoint vert;
		vert.pos.head<2>() = emulPix2Cam(cluster.centroid);
		vert.pos.z() = 0.1f;
		vert.size = cluster.radius * 2 * ImgPixelSize;
		vert.color = Color{ 
			std::min(1.0f, 0.4f + cluster.circularity*0.6f), 
			0.0f, 
			0, 
			std::min(0.6f, 0.2f + cluster.circularity*0.4f) };
		result->emulatedBlobs.push_back(vert);
	}

	for (auto &cluster : result->resegmentedClusters)
	{
		SceneLabel label;
		label.position = emulPix2Cam(cluster.centroid).homogeneous();
		label.radius = cluster.radius * ImgPixelSize * 2; // -1 to 1 space
		label.id = 457865 * (cluster.centroid * PixelFactor * 5).cast<int>().prod(); // Attempt to retain ID across slight parameter changes
		label.text = asprintf_s("%s\nDots: %d\nRadius %.2fpx\nCircularity %.2f",
			ClusterMetricsLabel[cluster.method], (int)cluster.dots.size(), cluster.radius, cluster.circularity);
		label.color = Color{ 1, 0, 0, 1 };
		result->labels.push_back(label);
	}

	result->tempImages.emplace_back(debugData.baseImage, asprintf_s("Base Gaussian Blur (Partial) - Sigma %f, Radius %d###BasePart", kernels.sigmas[0], params.peakDetect.base.radius));

	TimePoint_t t_end = sclock::now();

	LOG(LCameraBlob, LInfo, "Base blurring took %dus, finding maximas took %dus (%d+%d+%d), resegmenting %d/%d clusters into %d took %dus", 
		times.blurTimeUS, times.maximaTimeUS, times.localMaxTimeUS, times.maxIterTimeUS, times.finalCheckTimeUS,
		resegCount, (int)result->clusters.size(), (int)result->resegmentedClusters.size(), times.resegTimeUS);

	LOG(LCameraBlob, LInfo, "Took %dus to refine %d large blobs!",
		times.refineTimeUS, refineCount);

	LOG(LCameraBlob, LInfo, "Took %fms to emulate camera frame in total, with %fms of preparation, and %fms of blurring/SSR!",
		dtMS(t_prep, t_end), dtMS(t_prep, t_base), dtMS(t_base, t_masking));

	return result;
}

#endif // EMULATION_H