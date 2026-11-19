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

#ifndef OPTIMISATION_H
#define OPTIMISATION_H

#include "util/eigendef.hpp"

#include "obs_data.hpp"

#include <stop_token>

/**
 * Optimisation of existing camera calibrations to minimise reprojection error
 */


struct OptimisationOptions
{
	// Targets
	bool motion;
	bool structure;
	// Camera Extrinsics
	bool position;
	bool rotation;
	// Camera Intrinsics
	bool focalLen;
	bool principal;
	bool tangential;
	bool radial;
	int radialOrder = 3;
	bool sharedRadial = true;
	// Outliers
	bool ignoreOutliers = true;

	float toleranceFactor = 1.0f;

	static OptimisationOptions Cameras(bool extrinsics, bool align, bool radial)
	{
		OptimisationOptions options = {};
		options.position = options.rotation = extrinsics;
		options.focalLen = options.principal = options.tangential = align;
		options.radial = radial;
		return options;
	}
	static OptimisationOptions Targets()
	{
		OptimisationOptions options = {};
		options.motion = true;
		options.structure = true;
		return options;
	}
};

struct CameraErrorMaps
{
	Eigen::Vector2i mapSize;
	std::vector<uint8_t> errorMap;
	std::vector<uint8_t> outlierMap;
	std::vector<uint8_t> coverageMap;
	std::vector<Eigen::Vector3f> pointErrors;
};

struct OptErrorRes
{
	int num = 0;
	float mean = std::numeric_limits<float>::max();
	float rmse = std::numeric_limits<float>::max();
	float stdDev = std::numeric_limits<float>::max();
	float max = std::numeric_limits<float>::max();
};

struct OptErrorStats
{
	OptErrorRes filtered;
	OptErrorRes unfiltered;
};

enum class OptStopCode { SUCCESS, ABORTED, BAD_PARAMS, BAD_SOLUTION, BAD_NUMERICS };


/* Functions */

/**
 * Calculates, logs and returns overall reprojection errors
 * Returns avg, stdDev, max in -1 to 1 coordinates
 */
OptErrorStats updateReprojectionErrors(ObsData &data, const std::vector<CameraCalib> &cameraCalibs,
	bool logFilteredErrors = true, bool logCameraErrors = true, bool logMarkerErrors = false);

/**
 * Calculates, logs and returns overall camera reprojection errors
 * Returns avg, stdDev, max in -1 to 1 coordinates
 * Also fills the error maps
 */
bool updateCameraErrorMaps(const ObsData &data, const std::vector<CameraCalib> &cameraCalibs, std::vector<CameraErrorMaps*> &cameraErrorMaps, std::vector<OptErrorRes> &cameraErrors);

/**
 * Optimises a set of parameters (defined by options) to conform to the dataset of observations
 * Parameters may include camera extrinsics and intrinsics, target structure and motion, etc.
 * iteration receives errors each iteration and can return false to abort further optimisation
 */
OptStopCode optimiseData(const OptimisationOptions &opt, ObsData &data, std::vector<CameraCalib> &cameraCalibs,
	std::function<bool(OptErrorStats)> iteration, std::stop_token stopToken);

#endif // OPTIMISATION_H