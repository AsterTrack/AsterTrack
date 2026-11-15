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

#include "../optimisation.hpp"

#include "ceres/ceres.h"
#include "ceres/problem.h"
#include "ceres/product_manifold.h"


const int JetStride = 4;
typedef double TScalar; // Fixed in ceres
typedef ceres::Jet<TScalar, JetStride> TJet;


template<typename Scalar, typename CamScalar>
static inline void readCameraParameterBlocks(CameraCalib_t<CamScalar> &camera, const OptimisationOptions &opt,
	const Scalar *cameraBlock, const Scalar *lensBlock)
{
	if (opt.radial && opt.sharedRadial && camera.lensID >= 0)
	{ // Don't touch radial if none enabled, reset higher orders if at least one is enabled
		int i = 0;
		if (opt.radialOrder >= 1)
			camera.distortion.k1 = lensBlock[i++];
		else
			camera.distortion.k1 = (CamScalar)0;
		if (opt.radialOrder >= 2)
			camera.distortion.k2 = lensBlock[i++];
		else
			camera.distortion.k2 = (CamScalar)0;
		if (opt.radialOrder >= 3)
			camera.distortion.k3 = lensBlock[i++];
		else 
			camera.distortion.k3 = (CamScalar)0;
	}

	int i = 0;
	if (opt.focalLen)
	{
		camera.f = cameraBlock[i++];
		camera.fInv = 1.0/camera.f;
	}
	if (opt.principal)
	{
		camera.principalPoint.x() = cameraBlock[i++];
		camera.principalPoint.y() = cameraBlock[i++];
	}
	if (opt.tangential)
	{
		camera.distortion.p1 = cameraBlock[i++];
		camera.distortion.p2 = cameraBlock[i++];
	}
	if (opt.radial && (!opt.sharedRadial || camera.lensID < 0))
	{
		if (opt.radialOrder >= 1)
			camera.distortion.k1 = cameraBlock[i++];
		else
			camera.distortion.k1 = (CamScalar)0;
		if (opt.radialOrder >= 2)
			camera.distortion.k2 = cameraBlock[i++];
		else
			camera.distortion.k2 = (CamScalar)0;
		if (opt.radialOrder >= 3)
			camera.distortion.k3 = cameraBlock[i++];
		else 
			camera.distortion.k3 = (CamScalar)0;
	}

	if (opt.position)
	{
		camera.transform.translation() = Eigen::Map<const Eigen::Vector3<Scalar>>(cameraBlock+i).template cast<CamScalar>();
		i += 3;
	}
	if (opt.rotation)
	{
		camera.transform.linear() = Eigen::Quaternion<Scalar>(Eigen::Map<const Eigen::Quaternion<Scalar>>(cameraBlock+i)).template cast<CamScalar>().toRotationMatrix();
		i += 4;
	}
	camera.UpdateDerived();
}

template<typename Scalar, typename CamScalar>
static inline void writeCameraParameterBlocks(const CameraCalib_t<CamScalar> &camera, const OptimisationOptions &opt,
	Scalar *cameraBlock, Scalar *lensBlock)
{
	if (opt.radial && opt.sharedRadial && camera.lensID >= 0)
	{ // Don't touch radial if none enabled, reset higher orders if at least one is enabled
		int i = 0;
		if (opt.radialOrder >= 1)
			lensBlock[i++] += camera.distortion.k1;
		if (opt.radialOrder >= 2)
			lensBlock[i++] += camera.distortion.k2;
		if (opt.radialOrder >= 3)
			lensBlock[i++] += camera.distortion.k3;
	}

	int i = 0;
	if (opt.focalLen)
	{
		cameraBlock[i++] = camera.f;
	}
	if (opt.principal)
	{
		cameraBlock[i++] = camera.principalPoint.x();
		cameraBlock[i++] = camera.principalPoint.y();
	}
	if (opt.tangential)
	{
		cameraBlock[i++] = camera.distortion.p1;
		cameraBlock[i++] = camera.distortion.p2;
	}
	if (opt.radial && (!opt.sharedRadial || camera.lensID < 0))
	{
		if (opt.radialOrder >= 1)
			cameraBlock[i++] = camera.distortion.k1;
		if (opt.radialOrder >= 2)
			cameraBlock[i++] = camera.distortion.k2;
		if (opt.radialOrder >= 3)
			cameraBlock[i++] = camera.distortion.k3;
	}

	if (opt.position)
	{
		Eigen::Map<Eigen::Vector3<Scalar>>(cameraBlock+i) = camera.transform.translation().template cast<Scalar>();
		i += 3;
	}
	if (opt.rotation)
	{
		Eigen::Map<Eigen::Quaternion<Scalar>>(cameraBlock+i) = Eigen::Quaternion<Scalar>(camera.transform.linear()).template cast<Scalar>();
		i += 4;
	}
}

template<typename Scalar, bool AllowOpt>
struct CameraDifferenciableParams
{
	std::vector<CameraCalib_t<Scalar>> refCameras;

	// If AllowOpt:
	OptimisationOptions opt;
	int cameraSize, lensSize;
	int cameraCount, lensCount;
	std::vector<Scalar> cameraParams, lensParams;
	std::vector<int> cameraParamIndex, lensParamIndex;
	std::vector<int> cameraBlockIndex, lensBlockIndex;
	std::map<int,std::pair<int,int>> lenses;
	std::vector<int> cameraLensMap;

	typedef ceres::EuclideanManifold<Eigen::Dynamic> LensManifold;
	typedef ceres::EuclideanManifold<Eigen::Dynamic> CameraPartManifold;
	typedef ceres::ProductManifold<CameraPartManifold, ceres::EigenQuaternionManifold> CameraFullManifold;
	LensManifold *lensManifold;
	ceres::Manifold *cameraUniqueManifold, *cameraSharedManifold;

	template<typename CamScalar>
	CameraDifferenciableParams(const std::vector<CameraCalib_t<CamScalar>> &cameras)
		: lensManifold(nullptr), cameraUniqueManifold(nullptr), cameraSharedManifold(nullptr)
	{
		refCameras.resize(cameras.size());
		for (int c = 0; c < cameras.size(); c++)
			refCameras[c] = cameras[c];
	}

	template<bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	void setOptimisationOptions(const OptimisationOptions &options)
	{
		opt = options;

		int intCam = (opt.focalLen? 1 : 0) + (opt.tangential? 2 : 0) + (opt.principal? 2 : 0);
		int posCam = opt.position? 3 : 0;
		int rotCam = opt.rotation? 4 : 0;
		cameraSize = intCam + posCam + rotCam;
		lensSize = opt.radial? opt.radialOrder : 0;

		// Gather all shared lenses
		for (auto &camera : refCameras)
			if (camera.lensID >= 0)
				lenses.insert({ camera.lensID, { 0, 0 } });

		// Create parameter index for shared lenses
		lensCount = lenses.size();
		lensParamIndex.reserve(lenses.size()+1);
		lensBlockIndex.reserve(lenses.size()+1);
		int lensParamPos = 0, lensBlockPos = 0;
		for (auto &lens : lenses)
		{ // Set lens index and parameter position
			lens.second.first = lensParamIndex.size();
			lensParamIndex.push_back(lensParamPos);
			if (opt.sharedRadial && lensSize > 0)
			{
				lensParamPos += lensSize;
				lensBlockIndex.push_back(lensBlockPos++);
			}
			else
				lensBlockIndex.push_back(-1);
		}
		lensParamIndex.push_back(lensParamPos);
		lensParams.resize(lensParamPos);

		// Create parameter index for cameras, and create mapping to any shared lenses
		cameraCount = refCameras.size();
		cameraParamIndex.reserve(refCameras.size()+1);
		cameraBlockIndex.reserve(lenses.size()+1);
		int cameraParamPos = 0, cameraBlockPos = 0;
		for (auto &camera : refCameras)
		{
			assert(camera.index == cameraParamIndex.size()); // ObsPointSample::camera indexes into full cameras
			cameraParamIndex.push_back(cameraParamPos);
			if (opt.radial && opt.sharedRadial && camera.lensID >= 0)
			{
				auto &lens = lenses.at(camera.lensID);
				lens.second++; // Count how many cameras use this lens for averaging
				cameraLensMap.push_back(lens.first);
				cameraParamPos += cameraSize;
			}
			else
			{
				cameraLensMap.push_back(-1);
				cameraParamPos += cameraSize + lensSize;
			}
			if (cameraParamPos > cameraParamIndex.back())
				lensBlockIndex.push_back(cameraBlockPos++);
			else
				lensBlockIndex.push_back(-1);
		}
		cameraParamIndex.push_back(cameraParamPos);
		cameraParams.resize(cameraParamPos);

		lensManifold = new LensManifold(lensSize);
		if (opt.rotation)
		{
			cameraSharedManifold = new CameraFullManifold(CameraPartManifold(intCam + posCam), ceres::EigenQuaternionManifold());
			cameraUniqueManifold = new CameraFullManifold(CameraPartManifold(intCam + lensSize + posCam), ceres::EigenQuaternionManifold());
		}
		else
		{
			cameraSharedManifold = nullptr; //new CameraPartManifold(intCam + posCam); // expensive and unnecessary
			cameraUniqueManifold = nullptr; //new CameraPartManifold(intCam + lensSize + posCam); // expensive and unnecessary
		}
	}

	~CameraDifferenciableParams()
	{
		delete lensManifold;
		delete cameraSharedManifold;
		delete cameraUniqueManifold;
	}

	Scalar *getCameraBlock(int camera) const
	{
		if (cameraParamIndex[camera+1] == cameraParamIndex[camera]) return nullptr;
		return const_cast<Scalar*>(cameraParams.data()) + cameraParamIndex[camera];
	}

	Scalar *getLensBlock(int lens) const
	{
		if (lens < 0) return nullptr;
		if (lensParamIndex[lens+1] == lensParamIndex[lens]) return nullptr;
		return const_cast<Scalar*>(lensParams.data()) + lensParamIndex[lens];
	}

	template<typename CamScalar>
	void readParameters(std::vector<CameraCalib_t<CamScalar>> &cameras) const
	{
		assert(cameras.size() == cameraCount);
		for (int c = 0; c < cameras.size(); c++)
		{
			readCameraParameterBlocks<Scalar, CamScalar>(cameras[c], opt,
				getCameraBlock(c), getLensBlock(cameraLensMap[c]));
		}
	}

	template<typename CamScalar>
	void writeParameters(const std::vector<CameraCalib_t<CamScalar>> &cameras)
	{
		assert(cameras.size() == cameraCount);
		// Reinitialise lenses to 0
		for (Scalar &p : lensParams) p = 0;
		for (int c = 0; c < cameras.size(); c++)
		{
			writeCameraParameterBlocks<Scalar, CamScalar>(cameras[c], opt,
				getCameraBlock(c), getLensBlock(cameraLensMap[c]));
		}
		// Divide lenses to get average
		if (opt.radial && opt.sharedRadial)
		{
			Scalar *curLensParams = lensParams.data();
			for (auto &lens : lenses)
			{
				int l = lens.second.first;
				int blockSize = lensParamIndex[l+1] - lensParamIndex[l];
				for (int j = 0; j < blockSize; j++)
					curLensParams[j] /= lens.second.second;
				curLensParams += blockSize;
			}
		}
	}

	void addParameterBlocks(ceres::Problem &problem)
	{
		for (int c = 0; c < cameraCount; c++)
		{
			int blockSize = cameraParamIndex[c+1] - cameraParamIndex[c];
			if (blockSize == 0) continue;
			ceres::Manifold *manifold = cameraLensMap[c] >= 0? cameraSharedManifold : cameraUniqueManifold;
			problem.AddParameterBlock(cameraParams.data()+cameraParamIndex[c], blockSize, manifold);
		}
		for (int l = 0; l < lensCount; l++)
		{
			int blockSize = lensParamIndex[l+1] - lensParamIndex[l];
			if (blockSize == 0) continue;
			problem.AddParameterBlock(lensParams.data() + lensParamIndex[l], blockSize, lensManifold);
		}
	}

	bool allFinite() const
	{
		if (!Eigen::Map<const Eigen::VectorX<Scalar>>(cameraParams.data(), cameraParams.size()).allFinite())
			return false;
		if (!Eigen::Map<const Eigen::VectorX<Scalar>>(lensParams.data(), lensParams.size()).allFinite())
			return false;
		return true;
	}
};

template<typename Scalar, bool AllowOpt>
struct TargetDifferenciableParams
{
	const ObsTarget &target;

	std::vector<Scalar> structureFixedEval;

	// If AllowOpt:
	OptimisationOptions opt;
	int markerSize, motionSize;
	int markerCount, frameCount;
	std::vector<Scalar> structureParams, frameParams;

	std::vector<TScalar> structureFixedScalar;
	std::vector<TJet> structureFixedJet;

	typedef ceres::EuclideanManifold<Eigen::Dynamic> StructureManifold;
	typedef ceres::EuclideanManifold<3> MotionPartManifold;
	typedef ceres::ProductManifold<MotionPartManifold, ceres::EigenQuaternionManifold> MotionManifold;
	StructureManifold *structureManifold;
	MotionManifold *motionManifold;

	TargetDifferenciableParams(const ObsTarget &target)
		: target(target), structureManifold(nullptr), motionManifold(nullptr)
	{
		// Fixed structure for evaluation without parameters
		structureFixedEval.resize(target.markers.size()*3);
		for (int m = 0; m < target.markers.size(); m++)
		{
			structureFixedEval[m*3+0] = (Scalar)target.markers[m].x();
			structureFixedEval[m*3+1] = (Scalar)target.markers[m].y();
			structureFixedEval[m*3+2] = (Scalar)target.markers[m].z();
		}
	}

	template<bool Allow = AllowOpt, std::enable_if_t<Allow, bool> = true>
	void setOptimisationOptions(const OptimisationOptions &options)
	{
		opt = options;

		markerSize = 3;
		motionSize = 7;
		markerCount = target.markers.size();
		frameCount = target.frames.size();

		if (opt.structure)
		{
			structureParams.resize(markerCount*markerSize);
			structureManifold = nullptr;//new StructureManifold(markerCount*markerSize); // expensive and unnecessary
		}
		else
		{ // If not optimised, setup fixed data blocks to read from instead, in data types used for optimisation
			structureFixedScalar.resize(markerCount*markerSize);
			structureFixedJet.resize(markerCount*markerSize);
			for (int m = 0; m < markerCount; m++)
			{
				structureFixedScalar[m*markerSize+0] = (TScalar)target.markers[m].x();
				structureFixedScalar[m*markerSize+1] = (TScalar)target.markers[m].y();
				structureFixedScalar[m*markerSize+2] = (TScalar)target.markers[m].z();
				structureFixedJet[m*markerSize+0] = (TJet)target.markers[m].x();
				structureFixedJet[m*markerSize+1] = (TJet)target.markers[m].y();
				structureFixedJet[m*markerSize+2] = (TJet)target.markers[m].z();
			}
		}

		if (opt.motion)
		{
			frameParams.resize(frameCount*motionSize);
			motionManifold = new MotionManifold();
		}
	}

	~TargetDifferenciableParams()
	{
		delete structureManifold;
		delete motionManifold;
	}

	template<typename CalibScalar>
	void readParameters(ObsTarget &target, const std::pair<Vector3<CalibScalar>, CalibScalar> &norm) const
	{
		if (opt.structure)
		{
			for (int m = 0; m < target.markers.size(); m++)
			{
				Eigen::Map<const Eigen::Vector3<Scalar>> marker(structureParams.data() + markerSize*m);
				target.markers[m] = (norm.second*marker).template cast<float>();
			}
		}
		if (opt.motion)
		{
			for (int f = 0; f < frameCount; f++)
			{
				Eigen::Map<const Eigen::Vector3<Scalar>> pos(frameParams.data() + motionSize*f + 0);
				Eigen::Map<const Eigen::Quaternion<Scalar>> rot(frameParams.data() + motionSize*f + 3);
				target.frames[f].pose.translation() = (norm.second * pos + norm.first).template cast<float>();
				target.frames[f].pose.linear() = rot.template cast<float>().toRotationMatrix();
			}
		}
	}

	template<typename CalibScalar>
	void writeParameters(const ObsTarget &target, const std::pair<Vector3<CalibScalar>, CalibScalar> &norm)
	{
		if (opt.structure)
		{
			for (int m = 0; m < target.markers.size(); m++)
			{
				Eigen::Map<Eigen::Vector3<Scalar>> marker(structureParams.data() + markerSize*m);
				marker = target.markers[m].template cast<Scalar>() / norm.second;
			}
		}
		if (opt.motion)
		{
			for (int f = 0; f < frameCount; f++)
			{
				Eigen::Map<Eigen::Vector3<Scalar>> pos(frameParams.data() + motionSize*f + 0);
				Eigen::Map<Eigen::Quaternion<Scalar>> rot(frameParams.data() + motionSize*f + 3);
				pos = (target.frames[f].pose.translation().template cast<Scalar>() - norm.first) / norm.second;
				rot = Eigen::Quaternion<Scalar>(target.frames[f].pose.linear().template cast<Scalar>());
			}
		}
	}

	template<typename T>
	T const * getFixedStructure() const
	{
		if constexpr (std::is_same_v<T, TScalar>)
			return structureFixedScalar.data();
		else if constexpr (std::is_same_v<T, TJet>)
			return structureFixedJet.data();
		assert(false);
	}

	Scalar* getFrameBlock(int f) const
	{
		return const_cast<Scalar*>(frameParams.data()) + f*motionSize;
	}

	void addParameterBlocks(ceres::Problem &problem)
	{
		if (structureParams.size() > 0)
			problem.AddParameterBlock(structureParams.data(), structureParams.size(), structureManifold);
		for (int f = 0; f < frameCount; f++)
			problem.AddParameterBlock(frameParams.data() + f*motionSize, motionSize, motionManifold);
	}

	bool allFinite() const
	{
		if (!Eigen::Map<const Eigen::VectorX<Scalar>>(structureParams.data(), structureParams.size()).allFinite())
			return false;
		if (!Eigen::Map<const Eigen::VectorX<Scalar>>(frameParams.data(), frameParams.size()).allFinite())
			return false;
		return true;
	}
};
