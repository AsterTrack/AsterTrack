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

template<typename Derived>
static Derived::Scalar mse(const Eigen::MatrixBase<Derived> &errors) { return errors.array().square().mean(); };
template<typename Derived>
static Derived::Scalar rmse(const Eigen::MatrixBase<Derived> &errors) { return std::sqrt(errors.array().square().mean()); };

/**
 * Returns the avg, stdDev and Max of the given errorVec, accounting for the number of outliers, and optionally debugging the results including number of 1px and 10px outliers
 */
template<typename Scalar>
static OptErrorRes logErrorStats(const char* label, VectorX<Scalar> &errorVec, int outliers = 0, int removedOutliers = 0, int nonReprojections = 0)
{
	if (errorVec.size() == 0)
		return {};	

	if (errorVec.hasNaN())
	{
		LOGC(LWarn, "%s: Error contains NANs!\n", label);
		return { 0, NAN, NAN, NAN, NAN };
	}

	auto errors = errorVec.head(errorVec.size() - nonReprojections);
	OptErrorRes error = getErrorStats(errors, outliers);

	if (SHOULD_LOGCL())
	{
		Scalar optError = errorVec.cwiseSquare().stableNorm();
		int over1PxCount = (errors.array() > (1.0 / PixelFactor)).count();
		int over10PxCount = (errors.array() > (10.0 / PixelFactor)).count();
		LOGCL("%s: %lf opt -- %fpx +- %fpx, %fpx max -- RMSE %lfpx -- Of %d, %d > 10px, %d > 1px, %d < 1px, %d outliers\n",
			label, optError, error.mean*PixelFactor, error.stdDev*PixelFactor, error.max*PixelFactor, error.rmse*PixelFactor,
			(int)errors.size()+removedOutliers, over10PxCount, over1PxCount, (int)errors.size()-over1PxCount-outliers, outliers+removedOutliers);
		if (nonReprojections > 0)
		{
			auto residuals = errorVec.tail(nonReprojections);
			assert(residuals.size() % 9 == 0);

			Scalar optRep = errors.cwiseProduct(errors).stableNorm();
			Scalar optRes = residuals.cwiseProduct(residuals).stableNorm();
			Scalar repRMSE = rmse(errors), resRMSE = rmse(residuals);
			LOGCL("%s: Split Reprojections / Residuals: %f / %f opt, %f / %f rmse\n",
				label, optRep, optRes, repRMSE, resRMSE);

			Eigen::Map<MatrixX<Scalar>, 0, Eigen::Stride<9, 1>> resQuat(&residuals(0), 3, residuals.size()/9);
			Eigen::Map<MatrixX<Scalar>, 0, Eigen::Stride<9, 1>> resPos(&residuals(3), 3, residuals.size()/9);
			Eigen::Map<MatrixX<Scalar>, 0, Eigen::Stride<9, 1>> resVel(&residuals(6), 3, residuals.size()/9);
			LOGCL("%s: IMU residuals RMSE: %f quat, %f pos, %f vel\n",
				label, rmse(resQuat), rmse(resPos), rmse(resVel));
		}
	}

	return error;
}

#endif // OPTIMISATION_UTIL_H