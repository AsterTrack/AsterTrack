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

#ifndef OPTIMISATION_UTIL_H
#define OPTIMISATION_UTIL_H

#include "../optimisation.hpp"

#include "util/log.hpp"

typedef CVScalar ScalarInternal;

/**
 * Set the specified norms and return the previous norm
*/
template<typename Scalar = ScalarInternal>
static inline std::pair<Vector3<Scalar>, Scalar> setCameraNorms(std::vector<CameraCalib_t<Scalar>> &cameras, const OptimisationOptions &opt, Scalar fixScale = 0, Vector3<Scalar> fixOrigin = Vector3<ScalarInternal>::Constant(0))
{
	Vector3<Scalar> origin = Vector3<Scalar>::Zero();
	Scalar scale = 1;
	if (!opt.normalisePos)
		return { origin, scale };

	for (int c = 0; c < cameras.size(); c++)
		origin += cameras[c].transform.translation();
	origin /= cameras.size();

	if (opt.normaliseScale)
	{
		scale = 0;
		for (int c = 0; c < cameras.size(); c++)
		{
			cameras[c].transform.translation() -= origin;
			scale += (cameras[c].transform.translation()).norm();
		}
		scale /= (Scalar)cameras.size();
		if (scale < 0.000000001f)
			return { origin, 1.0f };
		Scalar factor = fixScale / scale;
		for (int c = 0; c < cameras.size(); c++)
			cameras[c].transform.translation() = cameras[c].transform.translation() * factor + fixOrigin;
	}
	else
	{
		for (int c = 0; c < cameras.size(); c++)
			cameras[c].transform.translation() += fixOrigin-origin;
	}

	for (int c = 0; c < cameras.size(); c++)
		cameras[c].UpdateDerived();

	return { origin, scale };
}

/**
 * Calculates the error distribution stats, accounting for the number of outliers
 */
template<typename Derived>
static inline OptErrorRes getErrorStats(Eigen::MatrixBase<Derived> &errors, int outliers = 0)
{
	if (errors.size() == 0)
		return OptErrorRes();	

	OptErrorRes error;
	error.num = errors.size()-outliers;
	error.max = errors.maxCoeff();
	error.mean = errors.sum() / error.num;
	error.rmse = std::sqrt(errors.cwiseSquare().sum() / error.num);	
	error.stdDev = 0;
	if (outliers == 0)
	{
		error.stdDev = (errors.array() - error.mean).square().sum();
	}
	else
	{
		for (int i = 0; i < errors.size(); i++)
			if (errors(i) > 0) // Outlier
				error.stdDev += (errors(i) - error.mean)*(errors(i) - error.mean);
	}
	error.stdDev = std::sqrt(error.stdDev / (error.num - 1));
	return error;
}

/**
 * Returns the avg, stdDev and Max of the given errorVec, accounting for the number of outliers, and optionally debugging the results including number of 1px and 10px outliers
 */
template<typename Scalar>
static OptErrorRes logErrorStats(const char* label, VectorX<Scalar> &errorVec, int outliers = 0, int removedOutliers = 0)
{
	if (errorVec.size() == 0)
		return {};	

	if (errorVec.hasNaN())
	{
		LOGC(LWarn, "%s: Error contains NANs!\n", label);
		return { 0, NAN, NAN, NAN, NAN };
	}

	OptErrorRes error = getErrorStats(errorVec, outliers);

	if (SHOULD_LOGCL())
	{
		Scalar optError = errorVec.cwiseSquare().stableNorm();
		int over1PxCount = (errorVec.array() > (1.0 / PixelFactor)).count();
		int over10PxCount = (errorVec.array() > (10.0 / PixelFactor)).count();
		LOGCL("%s: %lf opt -- %fpx +- %fpx, %fpx max -- RMSE %lfpx -- Of %d, %d > 10px, %d > 1px, %d < 1px, %d outliers\n",
			label, optError, error.mean*PixelFactor, error.stdDev*PixelFactor, error.max*PixelFactor, error.rmse*PixelFactor,
			(int)errorVec.size()+removedOutliers, over10PxCount, over1PxCount, (int)errorVec.size()-over1PxCount-outliers, outliers+removedOutliers);
	}

	return error;
}

#endif // OPTIMISATION_UTIL_H