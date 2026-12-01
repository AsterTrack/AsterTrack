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

#include "parameters.hpp"

#include "point/triangulation.hpp"
#include "imu/integration.inl"

#include "util/eigenutil.hpp"


template<bool VEL = false, typename T>
static inline Motion<T> getFrameMotion(const OptimisationOptions &opt, const ObsTargetFrame &frameData, T const * motionBlock)
{
	Motion<T> motion;
	if (opt.motion)
	{
		motion.pos = Eigen::Map<const Eigen::Vector3<T>>(motionBlock + 0);
		motion.quat = Eigen::Map<const Eigen::Quaternion<T>>(motionBlock + 3);
		if constexpr (VEL)
			motion.vel = Eigen::Map<const Eigen::Vector3<T>>(motionBlock + 7);
	}
	else
	{
		motion.pos = frameData.pose.pos.template cast<T>();
		motion.quat = frameData.pose.quat.template cast<T>();
		if constexpr (VEL)
			motion.vel = Eigen::Map<const Eigen::Vector3<T>>(motionBlock + 0);
	}
	return motion;
}

template<typename Scalar, bool AllowOpt>
struct PointObservationErrorTerm
{
	const CameraDifferenciableParams<Scalar, AllowOpt> &params;
	const ObsPointData &pointData;
	std::stop_token stopToken;

	int samples() const { return pointData.totalSamples; }
	int residuals() const { return pointData.totalSamples*2; }

	PointObservationErrorTerm(const CameraDifferenciableParams<Scalar, AllowOpt> &params, const ObsPointData &pointData)
		: params(params), pointData(pointData) {}

	template<typename T>
	void registerParameterBlocks(T *cost) const
	{
		for (int c = 0; c < params.cameraCount; c++)
		{
			int blockSize = params.cameraParamIndex[c+1] - params.cameraParamIndex[c];
			if (blockSize > 0) cost->AddParameterBlock(blockSize);
		}
		for (int l = 0; l < params.lensCount; l++)
		{
			int blockSize = params.lensParamIndex[l+1] - params.lensParamIndex[l];
			if (blockSize > 0) cost->AddParameterBlock(blockSize);
		}
	}

	std::vector<Scalar*> getUsedBlocks() const
	{
		std::vector<Scalar*> blocks;
		blocks.reserve(params.cameraCount + params.lensCount);
		for (int c = 0; c < params.cameraCount; c++)
		{
			int blockSize = params.cameraParamIndex[c+1] - params.cameraParamIndex[c];
			if (blockSize > 0) blocks.push_back(const_cast<Scalar*>(params.cameraParams.data()) + params.cameraParamIndex[c]);
		}
		for (int l = 0; l < params.lensCount; l++)
		{
			int blockSize = params.lensParamIndex[l+1] - params.lensParamIndex[l];
			if (blockSize > 0) blocks.push_back(const_cast<Scalar*>(params.lensParams.data()) + params.lensParamIndex[l]);
		}
		return blocks;
	}

	template <typename T, bool Eval = false, bool RemoveOutliers = true>
	int calculate(const std::vector<CameraCalib_t<T>> &cameras, T *residuals) const
	{
		// Setup interfacing structures for triangulating points
		std::vector<std::vector<Vector2<T>>> blobContainer(cameras.size());
		std::vector<std::vector<Vector2<T>> const *> points2D(cameras.size());
		for (int c = 0; c < cameras.size(); c++)
		{
			blobContainer[c].resize(1); // Used to store a single blob for each camera involved with a point
			points2D[c] = &blobContainer[c];
		}
		TriangulatedPoint_t<T> triPoint;
		triPoint.samples.reserve(cameras.size());

		int errorIndex = 0;
		for (auto &point : pointData.points)
		{
			if constexpr (RemoveOutliers)
			{
				if (point.outlier)
				{
					for (auto &sample : point.samples)
					{
						residuals[errorIndex++] = (T)0;
						if constexpr (!Eval)
							residuals[errorIndex++] = (T)0;
					}
					continue;
				}
			}
			// Fill point with involved blobs
			triPoint.samples.clear();
			for (auto &sample : point.samples)
			{
				int c = sample.camera;
				Vector2<T> measurement = sample.point.template cast<T>();
				blobContainer[c][0] = undistortPoint<T, T>(cameras[c], measurement);
				triPoint.samples.emplace_back(c, 0);
			}
			// Calculate optimal triangulation
			Vector3<T> tri = refineTriangulationIterative<T, T, T, T>(points2D, cameras, triPoint);

			// Reproject triangulation to calculate reprojection error
			for (auto &sample : point.samples)
			{
				int c = sample.camera;
				Vector2<T> error = blobContainer[c][0] - projectPoint2D(cameras[c].camera, tri);
				if constexpr (Eval)
				{
					residuals[errorIndex++] = error.norm() * (T)cameras[c].resFactor;
				}
				else
				{
					Vector2<T> residual = error * (T)(cameras[c].resFactor * sample.value);
					residuals[errorIndex++] = residual.x();
					residuals[errorIndex++] = residual.y();
				}
			}
		}

		return errorIndex;
	}

	template <bool RemoveOutliers>
	int calculate(Scalar *residuals) const
	{
		return calculate<Scalar, true, RemoveOutliers>(params.refCameras, residuals);
	}

	template <typename T, bool Eval = false, bool RemoveOutliers = true, bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	int calculate(T const * const *allParams, T *residuals) const
	{
		// Read parameters to update cameras
		auto cameraParams = allParams, lensParams = allParams + params.cameraCount;
		thread_local std::vector<CameraCalib_t<T>> cameras;
		cameras.resize(params.refCameras.size());
		for (int c = 0; c < params.refCameras.size(); c++)
		{
			cameras[c] = params.refCameras[c];
			auto lensBlock = params.cameraLensMap[c] < 0? nullptr : lensParams[params.lensBlockIndex[params.cameraLensMap[c]]];
			readCameraParameterBlocks<T>(cameras[c], params.opt, cameraParams[c], lensBlock);
		}

		return calculate<T, Eval, RemoveOutliers>(cameras, residuals);
	}

	template <typename T, bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	bool operator()(T const * const *allParams, T *residuals) const
	{
		if (stopToken.stop_requested())
			return false;
		calculate<T, false, true>(allParams, residuals);
		return true;
	}
};

template<typename Scalar, bool AllowOpt>
struct TargetObservationErrorTerm
{
	const CameraDifferenciableParams<Scalar, AllowOpt> &params;
	const TargetDifferenciableParams<Scalar, AllowOpt> &target;
	const ObsTargetFrame &frameData;
	int f;
	std::stop_token stopToken;

	struct CamRef { int i, c, l; }; // Camera Index, Camera Param Block, Lens Param Block
	std::vector<CamRef> relevantCameras;
	std::vector<Scalar*> blocks;
	std::vector<int> sizes;

	int samples() const { return frameData.samples.size(); }
	int residuals() const { return frameData.samples.size()*2; }

	TargetObservationErrorTerm(const CameraDifferenciableParams<Scalar, AllowOpt> &params,
		const TargetDifferenciableParams<Scalar, AllowOpt> &target, int f)
		: params(params), target(target), frameData(target.target.frames[f]), f(f) {}

	void prepareUsedBlocks()
	{
		// Get used cameras and lenses, and already keep index of lenses
		std::map<int, int> usedCameras, usedLenses;
		for (const ObsTargetSample &sample : frameData.samples)
		{
			//int m = targetData.markerMap.at(sample.marker);
			int c = sample.camera;
			int l = -1;
			if (params.getLensBlock(params.cameraLensMap[c])) // Insert and get running index
				l = usedLenses.insert({ params.cameraLensMap[c], (int)usedLenses.size() }).first->second;
			usedCameras.insert({ c, l });
		}

		// Assemble all used parameter blocks
		int tgtBlocks = (params.opt.structure? 1 : 0) + (params.opt.motion? 1 : 0);
		blocks.reserve(tgtBlocks + usedCameras.size() + usedLenses.size());
		sizes.reserve(tgtBlocks + usedCameras.size() + usedLenses.size());
		if (params.opt.structure)
		{
			blocks.push_back(const_cast<Scalar*>(target.structureParams.data()));
			sizes.push_back(target.structureParams.size());
		}
		if (params.opt.motion)
		{
			blocks.push_back(const_cast<Scalar*>(target.getFrameBlock(f)));
			sizes.push_back(target.frameParamIndex[f+1] - target.frameParamIndex[f]);
		}
		for (auto &cam : usedCameras)
		{
			int blockSize = params.cameraParamIndex[cam.first+1] - params.cameraParamIndex[cam.first];
			if (blockSize == 0) continue;
			blocks.push_back(params.getCameraBlock(cam.first));
			sizes.push_back(blockSize);
		}
		for (auto &lens : usedLenses)
		{
			int blockSize = params.lensParamIndex[lens.first+1] - params.lensParamIndex[lens.first];
			assert(blockSize > 0);
			blocks.push_back(params.getLensBlock(lens.first));
			sizes.push_back(blockSize);
		}

		// Keep store of relevant cameras and the location of their blocks
		int camBlockIndex = tgtBlocks;
		relevantCameras.reserve(usedCameras.size());
		for (auto &cam : usedCameras)
		{ // Set block to 0 
			int blockSize = params.cameraParamIndex[cam.first+1] - params.cameraParamIndex[cam.first];
			int camBlock = blockSize == 0? 0 : camBlockIndex++;
			int lensBlock = cam.second < 0? 0 : (tgtBlocks + usedCameras.size() + cam.second);
			relevantCameras.push_back(CamRef(cam.first, camBlock, lensBlock));
		}
	}

	template<typename T>
	void registerParameterBlocks(T *cost) const
	{
		for (int s : sizes)
			cost->AddParameterBlock(s);
	}

	const std::vector<Scalar*> &getUsedBlocks() const
	{
		return blocks;
	}

	template <typename T, bool Eval = false, bool RemoveOutliers = true>
	int calculate(const std::vector<CameraCalib_t<T>> &cameras, T const *structure, Vector3<T> pos, Eigen::Quaternion<T> quat, T *residuals) const
	{
		int errorIndex = 0;
		for (const ObsTargetSample &sample : frameData.samples)
		{ // Reproject point observation of given marker into given camera at current frame
			int m = target.target.markerMap.at(sample.marker);
			int c = sample.camera;
			Vector3<T> marker = Eigen::Map<const Eigen::Vector3<T>>(structure + 3*m);
			Vector2<T> measurement = sample.point.template cast<T>();
			Vector2<T> proj = projectPoint2D(cameras[c].camera, pos + quat * marker);
			Vector2<T> point = undistortPoint(cameras[c], measurement);
			auto error = point - proj;
			if constexpr (Eval)
			{
				residuals[errorIndex++] = error.norm() * (T)cameras[c].resFactor;
			}
			else
			{
				Vector2<T> residual = error * (T)(cameras[c].resFactor * sample.value);
				residuals[errorIndex++] = residual.x();
				residuals[errorIndex++] = residual.y();
			}
		}

		return errorIndex;
	}

	template <bool RemoveOutliers>
	int calculate(Scalar *residuals) const
	{
		return calculate<Scalar, true, RemoveOutliers>(params.refCameras, target.structureFixedEval.data(),
			frameData.pose.pos.template cast<Scalar>(), frameData.pose.quat.template cast<Scalar>(), residuals);
	}

	template <typename T, bool Eval = false, bool RemoveOutliers = true, bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	int calculate(T const * const *allParams, T *residuals) const
	{
		T const * structure = params.opt.structure? allParams[0] : target.template getFixedStructure<T>();
		T const * motionBlock = params.opt.structure? allParams[1] : allParams[0];

		Motion<T> motion = getFrameMotion(params.opt, frameData, motionBlock);

		// Read relevant parameters to update cameras
		thread_local std::vector<CameraCalib_t<T>> cameras;
		cameras.resize(params.refCameras.size());
		for (const CamRef &cam : relevantCameras)
		{
			cameras[cam.i] = params.refCameras[cam.i];
			readCameraParameterBlocks<T>(cameras[cam.i], params.opt, allParams[cam.c], allParams[cam.l]);
		}

		return calculate<T, Eval, RemoveOutliers>(cameras, structure, motion.pos, motion.quat, residuals);
	}

	template <typename T, bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	bool operator()(T const * const *allParams, T *residuals) const
	{
		if (stopToken.stop_requested())
			return false;
		calculate<T, false, true>(allParams, residuals);
		return true;
	}
};

const int IMUIntegrationResiduals = 9;

template<typename Scalar, bool AllowOpt, typename IMUSamples>
struct IMUIntegrationErrorTerm
{
	const WorldDifferenciableParams<Scalar, AllowOpt> &world;
	const IMUDifferenciableParams<Scalar, AllowOpt> &params;
	const TargetDifferenciableParams<Scalar, AllowOpt> &target;

	int spanIndex, spanOffset;

	const ObsTargetFrame &framePrior, &frameAfter;
	TimePoint_t timePrior, timeAfter;
	const IMUSamples &imuSamples;
	int sampleHint; // Start of linear search

	std::stop_token stopToken;

	int residuals() const { return IMUIntegrationResiduals; }

	template<typename IMUSample>
	IMUIntegrationErrorTerm(const WorldDifferenciableParams<Scalar, AllowOpt> &world,
		const IMUDifferenciableParams<Scalar, AllowOpt> &params, const TargetDifferenciableParams<Scalar, AllowOpt> &target,
		int spanIndex, int spanOffset, const ObsTargetFrame &framePrior, const ObsTargetFrame &frameAfter,
		TimePoint_t timePrior, TimePoint_t timeAfter, const IMUSamples &imuSamples, IMUSample &imuSampleHint)
		: world(world), params(params), target(target), spanIndex(spanIndex), spanOffset(spanOffset),
		framePrior(framePrior), frameAfter(frameAfter), timePrior(timePrior), timeAfter(timeAfter), imuSamples(imuSamples)
	{ // Linear search after the hint, updating the hint for the next IMUIntegrationErrorTerm
		while (imuSampleHint->timestamp <= timePrior && imuSampleHint != imuSamples.end()) imuSampleHint++;
		sampleHint = imuSampleHint.index();
	}

	template<typename T>
	void registerParameterBlocks(T *cost) const
	{
		cost->AddParameterBlock(target.motionVelSize);
		cost->AddParameterBlock(target.motionVelSize);
		if (params.imuSize > 0)
			cost->AddParameterBlock(params.imuSize);
		if (world.worldSize > 0)
			cost->AddParameterBlock(world.worldSize);
	}

	std::vector<Scalar*> getUsedBlocks() const
	{
		std::vector<Scalar*> blocks;
		blocks.reserve(4);
		auto &span = target.target.frameSpans[spanIndex];
		blocks.push_back(target.getFrameBlock(span.frameBegin+spanOffset+0));
		blocks.push_back(target.getFrameBlock(span.frameBegin+spanOffset+1));
		if (params.imuSize > 0)
			blocks.push_back(const_cast<Scalar*>(params.imuParams.data()));
		if (world.worldSize > 0)
			blocks.push_back(const_cast<Scalar*>(world.worldParams.data()));
		return blocks;
	}

	template <typename T, bool Eval = false, bool RemoveOutliers = true>
	inline void calculate(Motion<T> prior, Motion<T> after, IMUCalib_t<T> calib, Vector3<T> gravity, T *residuals) const
	{
		T dt = (T)dtS(timePrior, timeAfter);

		// Select range of samples based on offset - non-differentiatable, of course
		auto offset = std::chrono::microseconds(castJet<int>(calib.timestampOffsetUS));
		TimePoint_t start = timePrior - offset, end = timeAfter - offset;
		auto sample = imuSamples.pos(sampleHint);
		while (sample->timestamp > start && sample != imuSamples.begin()) sample--;
		while (sample->timestamp <= start && sample != imuSamples.end()) sample++;
		auto last = sample == imuSamples.begin()? sample : std::prev(sample);

		// Integrate IMU samples
		IMUIntegration_t<T> integration = {};
		TimePoint_t time = timePrior; // Without offset, instead add differentiatable offset on first sample
		T dtOffsetCorrection = calib.timestampOffsetUS / (T)1000;
		while (sample != imuSamples.end() && sample->timestamp < end)
		{
			T dtSample = (T)dtS(time, sample->timestamp) - dtOffsetCorrection;
			dtOffsetCorrection = (T)0;
			integrateIMUSample<T>(integration, calib, *sample, *last, dtSample);
			time = sample->timestamp;
			last = sample;
			sample++;
		}
		if (sample != imuSamples.end())
		{ // Really shouldn't hit end, would mismatch optical dt
			// Add differentiatable offset on last sample again
			dtOffsetCorrection = calib.timestampOffsetUS / (T)1000;
			T dtSample = (T)dtS(time, timeAfter) + dtOffsetCorrection;
			integrateIMUSample<T>(integration, calib, *sample, *last, dtSample);
		}

		Eigen::Map<Eigen::Vector<T,9>> res(residuals);
		calculateIMUResiduals<T>(integration, calib, prior, after, dt, gravity, res);
		if constexpr (!Eval)
		{ // Scale to match reprojection errors
			res = res * (T)(world.imuResidualFactor * world.reprojectionNoise);
		}
	}

	template <bool RemoveOutliers = true>
	void calculate(Scalar *residuals) const
	{
		auto &span = target.target.frameSpans[spanIndex];
		Motion<Scalar> prior, after;
		prior.pos = framePrior.pose.pos.template cast<Scalar>();
		prior.quat = framePrior.pose.quat.template cast<Scalar>();
		prior.vel = span.velocities[spanOffset+0].template cast<Scalar>();
		after.pos = frameAfter.pose.pos.template cast<Scalar>();
		after.quat = frameAfter.pose.quat.template cast<Scalar>();
		after.vel = span.velocities[spanOffset+1].template cast<Scalar>();

		calculate<Scalar, true, RemoveOutliers>(prior, after, params.refCalib, world.refGravity, residuals);
	}

	template <typename T, bool Eval = false, bool RemoveOutliers = true, bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	void calculate(T const * const *allParams, T *residuals) const
	{
		Motion<T> prior = getFrameMotion<true>(params.opt, framePrior, allParams[0]);
		Motion<T> after = getFrameMotion<true>(params.opt, frameAfter, allParams[1]);
		IMUCalib_t<T> calib = params.getIMUCalib(allParams[2]);
		Vector3<T> gravity = world.getGravity(allParams[params.imuSize > 0? 3 : 2]);
		calculate<T, Eval, RemoveOutliers>(prior, after, calib, gravity, residuals);
	}

	template <typename T, bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	bool operator()(T const * const *allParams, T *residuals) const
	{
		if (stopToken.stop_requested())
			return false;
		calculate<T, false, true>(allParams, residuals);
		return true;
	}
};

template<typename Scalar, bool AllowOpt>
struct ObservationErrorTerms
{
	CameraDifferenciableParams<Scalar, AllowOpt> cameraParams;
	WorldDifferenciableParams<Scalar, AllowOpt> worldParams;
	std::vector<TargetDifferenciableParams<Scalar, AllowOpt>> targetParams;
	std::vector<IMUDifferenciableParams<Scalar, AllowOpt>> imuParams;

	PointObservationErrorTerm<Scalar, AllowOpt> pointErrors;
	std::vector<TargetObservationErrorTerm<Scalar, AllowOpt>> targetErrors;

	std::vector<IMUIntegrationErrorTerm<Scalar, AllowOpt, IMUSamplesFused>> fusedIMUErrors;
	std::vector<IMUIntegrationErrorTerm<Scalar, AllowOpt, IMUSamplesRaw>> rawIMUErrors;

	int reprojectionCount, imuResidualCount, residualCount;

	template<typename CamScalar, typename IMUScalar>
	ObservationErrorTerms(const ObsData &data, const std::vector<CameraCalib_t<CamScalar>> &cameraCalibs,
		const std::vector<IMUCalib_t<IMUScalar>> &imuCalibs, Vector3<Scalar> worldGravity = -9.81 * Vector3<Scalar>::UnitZ())
		: cameraParams(cameraCalibs), worldParams(worldGravity), pointErrors(cameraParams, data.points)
	{ // Setup parameters (skeleton structs without AllowOpt) and error terms
		int tgtErrorCount = 0;
		for (auto &target : data.targets)
			tgtErrorCount += target.frames.size();
		targetParams.reserve(data.targets.size());
		targetErrors.reserve(tgtErrorCount);
		for (auto &target : data.targets)
		{
			targetParams.emplace_back(target);
			for (int f = 0; f < target.frames.size(); f++)
				targetErrors.emplace_back(cameraParams, targetParams.back(), f);
		}
		auto addIntegrationErrors = [&](auto &errors, auto &samples, auto &params)
		{
			auto &target = data.targets[params.target];
			for (int s = 0; s < target.frameSpans.size(); s++)
			{
				auto &span = target.frameSpans[s];
				auto sampleHint = std::lower_bound(samples.begin(), samples.end(), span.times.front());
				for (int f = 0; f < span.times.size()-1; f++)
				{
					errors.emplace_back(worldParams, params, targetParams[params.target], s, f,
						target.frames[span.frameBegin+f], target.frames[span.frameBegin+f+1],
						span.times[f], span.times[f+1], samples, sampleHint);
				}
			}
		};
		imuParams.reserve(std::min(data.targets.size(), imuCalibs.size()));
		for (int i = 0; i < data.targets.size() && i < imuCalibs.size(); i++)
		{
			auto &imu = data.targets[i].imu;
			if (!imu || data.targets[i].frameSpans.empty()) continue;
			if (imu->isFused)
			{
				imuParams.emplace_back(imuCalibs[i], imu->samplesFused.getView(), i);
				addIntegrationErrors(fusedIMUErrors, imuParams.back().samplesFused, imuParams.back());
			}
			else
			{
				imuParams.emplace_back(imuCalibs[i], imu->samplesRaw.getView(), i);
				addIntegrationErrors(rawIMUErrors, imuParams.back().samplesRaw, imuParams.back());
			}
		}
		// Total number of samples (for evaluation)
		reprojectionCount = pointErrors.samples();
		for (auto &tgtError : targetErrors)
			reprojectionCount += tgtError.samples();
		imuResidualCount = (fusedIMUErrors.size() + rawIMUErrors.size()) * IMUIntegrationResiduals;
		residualCount = reprojectionCount + imuResidualCount;
	}

	template<typename CamScalar, typename IMUScalar, bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	ObservationErrorTerms(const ObsData &data, const std::vector<CameraCalib_t<CamScalar>> &cameraCalibs,
		const std::vector<IMUCalib_t<IMUScalar>> &imuCalibs, Vector3<Scalar> worldGravity,
		const OptimisationOptions &opt, std::stop_token stopToken)
		: ObservationErrorTerms(data, cameraCalibs, imuCalibs, worldGravity)
	{ // Initialise structures and stopToken required only for optimisation
		cameraParams.setOptimisationOptions(opt);
		worldParams.setOptimisationOptions(opt);
		for (auto &tgtParam : targetParams)
			tgtParam.setOptimisationOptions(opt);
		for (auto &imuParam : imuParams)
			imuParam.setOptimisationOptions(opt);
		pointErrors.stopToken = stopToken;
		for (auto &tgtError : targetErrors)
		{
			tgtError.stopToken = stopToken;
			tgtError.prepareUsedBlocks();
		}
		for (auto &imuError : fusedIMUErrors)
			imuError.stopToken = stopToken;
		for (auto &imuError : rawIMUErrors)
			imuError.stopToken = stopToken;
	}

	template<bool RemoveOutliers, bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	void evaluateErrorsOnParams(VectorX<Scalar> &errorVec) const
	{
		assert(errorVec.size() == residualCount);
		Scalar *residuals = errorVec.data();
		pointErrors.template calculate<Scalar, true, RemoveOutliers>(pointErrors.getUsedBlocks().data(), residuals);
		residuals += pointErrors.samples();
		for (auto &tgtError : targetErrors)
		{
			tgtError.template calculate<Scalar, true, RemoveOutliers>(tgtError.getUsedBlocks().data(), residuals);
			residuals += tgtError.samples();
		}
		for (auto &imuError : fusedIMUErrors)
		{
			imuError.template calculate<Scalar, true, RemoveOutliers>(imuError.getUsedBlocks().data(), residuals);
			residuals += imuError.residuals();
		}
		for (auto &imuError : rawIMUErrors)
		{
			imuError.template calculate<Scalar, true, RemoveOutliers>(imuError.getUsedBlocks().data(), residuals);
			residuals += imuError.residuals();
		}
		int64_t diff = residuals - errorVec.data();
		assert(diff == residualCount);
	}

	template<bool RemoveOutliers>
	void evaluateErrorsOnInput(VectorX<Scalar> &errorVec) const
	{
		assert(errorVec.size() == residualCount);
		Scalar *residuals = errorVec.data();
		pointErrors.template calculate<RemoveOutliers>(residuals);
		residuals += pointErrors.samples();
		for (auto &tgtError : targetErrors)
		{
			tgtError.template calculate<RemoveOutliers>(residuals);
			residuals += tgtError.samples();
		}
		for (auto &imuError : fusedIMUErrors)
		{
			imuError.template calculate<RemoveOutliers>(residuals);
			residuals += imuError.residuals();
		}
		for (auto &imuError : rawIMUErrors)
		{
			imuError.template calculate<RemoveOutliers>(residuals);
			residuals += imuError.residuals();
		}
		int64_t diff = residuals - errorVec.data();
		assert(diff == residualCount);
	}

	template<bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	bool allFinite() const
	{
		if (!worldParams.allFinite())
			return false;
		if (!cameraParams.allFinite())
			return false;
		for (auto &tgtParam : targetParams)
			if (!tgtParam.allFinite())
				return false;
		for (auto &imuParam : imuParams)
			if (!imuParam.allFinite())
				return false;
		return true;
	}
};