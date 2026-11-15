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

#define EIGEN_HAS_OPENMP

#include "optimisation.hpp"

#include "calib/detail/utilities.hpp"
#include "calib/detail/parameters.hpp"
#include "calib/detail/residuals.hpp"

#include "util/log.hpp"

#include <float.h>
#include <algorithm>
#include <cmath>
#include <cassert>

/**
 * Optimisation of existing camera calibrations to minimise reprojection error
 */


/* Functions */

OptStopCode optimiseDataCeres(const OptimisationOptions &opt, ObsData &data, std::vector<CameraCalib> &cameraCalibs, std::function<bool(OptErrorRes)> iteration, std::stop_token stopToken, float toleranceFactor);

/**
 * Calculates, logs and returns overall camera reprojection errors
 * Returns avg, stdDev, max in -1 to 1 coordinates
 */
OptErrorRes updateReprojectionErrors(ObsData &data, const std::vector<CameraCalib> &cameraCalibs,
	bool logFilteredErrors, bool logCameraErrors, bool logMarkerErrors)
{
	if (data.points.totalSamples == 0 && data.targets.empty())
	{
		LOGC(LError, "Got no points nor targets in optimisation data!");
		return {};
	}
	ScopedLogCategory optLogCategory(LOptimisation, false);

	typedef ScalarInternal Scalar;

	// NOTE: Currently, target outliers are actually removed, so lm.fvec does not actually include them, so no need to compensate for them here
	int removedOutliers = 0;
	for (auto &tgt : data.targets)
		removedOutliers += tgt.outlierSamples;

	// Evaluate error including outliers
	ObservationErrorTerms<Scalar, false> errorTerm(data, cameraCalibs);
	VectorX<Scalar> errorVec = VectorX<Scalar>::Constant(errorTerm.residualCount, NAN);
	errorTerm.evaluateErrorsOnInput<false>(errorVec);

	// Calculate outlier limit
	OptErrorRes errors = logErrorStats(
		logFilteredErrors? "    Errors Unfiltered" : "    Errors",
		errorVec, 0, removedOutliers);

	// Per-camera error accumulation
	VectorX<Scalar> cameraErrors = VectorX<Scalar>::Zero(cameraCalibs.size());
	std::vector<int> cameraBlobCounts(cameraCalibs.size(), 0);

	int index = 0;
	int outlierCnt = 0;
	for (ObsPoint &point : data.points.points)
	{
		point.error = 0.0f;
		for (ObsPointSample &sample : point.samples)
		{
			point.error += (float)errorVec(index);
			if (point.outlier)
			{
				outlierCnt++;
				errorVec(index) = 0;
			}
			else
			{
				cameraBlobCounts[sample.camera]++;
				cameraErrors(sample.camera) += errorVec(index)*errorVec(index);
			}
			index++;
		}
		point.error /= point.samples.size();
	}

	index = data.points.totalSamples;
	for (ObsTarget &target : data.targets)
	{
		for (ObsTargetFrame &frame : target.frames)
		{
			frame.error = 0;
			for (ObsTargetSample &sample : frame.samples)
			{
				frame.error += (float)errorVec(index);
				cameraBlobCounts[sample.camera]++;
				cameraErrors(sample.camera) += errorVec(index)*errorVec(index);
				index++;
			}
			frame.error /= frame.samples.size();
		}
	}

	// Log additional errors

	if (logFilteredErrors)
		logErrorStats("    Errors Filtered", errorVec, outlierCnt, removedOutliers);

	ScopedLogLevel scopedLogLevel(LDebug);

	if (logCameraErrors)
	{
		for (int c = 0; c < cameraCalibs.size(); c++)
			LOGCL("        Camera %u has %fpx RMSE reprojection error from %d inlier blobs!\n",
				cameraCalibs[c].id, std::sqrt(cameraErrors(c)/cameraBlobCounts[c])*PixelFactor, cameraBlobCounts[c]);
	}

	index = data.points.totalSamples;
	for (ObsTarget &target : data.targets)
	{
		if (!logMarkerErrors) break;
		VectorX<Scalar> markerErrors = VectorX<Scalar>::Zero(target.markers.size());
		std::vector<int> markerBlobCounts(target.markers.size(), 0);
		for (ObsTargetFrame &frame : target.frames)
		{
			for (ObsTargetSample &sample : frame.samples)
			{
				int marker = target.markerMap[sample.marker];
				markerBlobCounts[marker]++;
				markerErrors(marker) += errorVec(index)*errorVec(index);
				index++;
			}
		}
		for (int m = 0; m < target.markers.size(); m++)
			LOGCL("        Target %d Marker %d has %fpx RMSE reprojection error from %d blobs!\n",
				target.trackerID, m, std::sqrt(markerErrors[m]/markerBlobCounts[m])*PixelFactor, markerBlobCounts[m]);
	}

	return errors;
}

/**
 * Calculates, logs and returns overall camera reprojection errors
 * Returns avg, stdDev, max in -1 to 1 coordinates
 * Also fills the error maps
 */
OptErrorRes updateCameraErrorMaps(const ObsData &data, const std::vector<CameraCalib> &cameraCalibs, std::vector<CameraErrorMaps*> &cameraErrorMaps, std::vector<OptErrorRes> &cameraErrors)
{
	if (data.points.totalSamples == 0 && data.targets.empty())
	{
		LOGC(LError, "Got no points nor targets in optimisation data!");
		return {};
	}
	assert(cameraCalibs.size() == cameraErrorMaps.size());
	ScopedLogCategory optLogCategory(LOptimisation, false);

	assert(data.targets.empty());
	// TODO: Consider using target errors for error maps if it will be relevant for continuous calibration

	typedef ScalarInternal Scalar;

	// Initialise maps
	std::vector<std::vector<float>> mapErrorAccum(cameraCalibs.size());
	std::vector<std::vector<int>> mapCount(cameraCalibs.size());
	std::vector<std::vector<int>> mapOutliers(cameraCalibs.size());
	std::vector<std::vector<float>> camErrors(cameraCalibs.size());
	for (int c = 0; c < cameraCalibs.size(); c++)
	{
		if (cameraCalibs[c].invalid()) continue;
		Eigen::Vector2i mapSize = cameraErrorMaps[c]->mapSize;
		mapErrorAccum[c].resize(mapSize.x()*mapSize.y(), 0);
		mapCount[c].resize(mapSize.x()*mapSize.y(), 0);
		mapOutliers[c].resize(mapSize.x()*mapSize.y(), 0);
		cameraErrorMaps[c]->pointErrors.clear();
		camErrors[c].reserve(cameraErrorMaps[c]->pointErrors.size()*3/2);
	}

	// Evaluate error including outliers
	ObservationErrorTerms<Scalar, false> errorTerm(data, cameraCalibs);
	VectorX<Scalar> errorVec = VectorX<Scalar>::Constant(errorTerm.residualCount, NAN);
	errorTerm.evaluateErrorsOnInput<false>(errorVec);

	// Calculate outlier limit
	auto errors = logErrorStats("    Error Total", errorVec, 0);
	if (std::isnan(errors.mean)) return {};
	Scalar errorMax = errors.max;
	//Scalar outlierMax = errors.mean + outlierSigma*errors.stdDev;

	// Add errors from inliers
	int index = 0;
	for (auto &point : data.points.points)
	{
		for (auto &sample : point.samples)
		{
			int c = sample.camera;
			if (cameraCalibs[c].invalid()) continue;
			Eigen::Vector2i mapSize = cameraErrorMaps[c]->mapSize;
			Eigen::Vector2f pos = sample.point;
			int mapX = std::clamp((int)((pos.x()*mapSize.x() + mapSize.x())/2), 0, mapSize.x()-1);
			int mapY = std::clamp((int)((pos.y()*mapSize.y() + mapSize.y())/2), 0, mapSize.y()-1);
			//if (errorVec(index) < outlierMax)
			//{
			//	mapErrorAccum[c][mapY*mapSize.x()+mapX] += errorVec(index);
			//	mapCount[c][mapY*mapSize.x()+mapX]++;
			//	pointErrors[c]->push_back(Eigen::Vector3f(pos.x(), pos.y(), errorVec(index) / outlierMax));
			//}
			//else // Outliers not yet marked as outlier
			//{
			//	pointErrors[c]->push_back(Eigen::Vector3f(pos.x(), pos.y(), 2.0f));	
			//	mapOutliers[c][mapY*mapSize.x()+mapX]++;
			//}
			mapErrorAccum[c][mapY*mapSize.x()+mapX] += (float)errorVec(index);
			mapCount[c][mapY*mapSize.x()+mapX]++;
			cameraErrorMaps[c]->pointErrors.push_back(Eigen::Vector3f(pos.x(), pos.y(), (float)(errorVec(index) / errorMax)));
			camErrors[c].push_back(errorVec(index));
			index++;
			// TODO: No way to actually report already removed outliers in mapOutliers
		}
	}

	// Compile and normalise maps
	float maxReportedError = (float)(errors.mean+errors.stdDev*2);
	float errorScale = 255.0f / maxReportedError;
	float coverageScale = 255.0f / 50;
	float outlierScale = 255.0f / 5;
	float cellErrorAccum = 0, cellTotalErrorAccum = 0, cellErrorMax = 0;
	int usedCells = 0;
	for (int c = 0; c < cameraCalibs.size(); c++)
	{
		if (cameraCalibs[c].invalid()) continue;
		auto &maps = *cameraErrorMaps[c];
		Eigen::Vector2i mapSize = maps.mapSize;
		maps.errorMap.resize(mapSize.x()*mapSize.y());
		maps.outlierMap.resize(mapSize.x()*mapSize.y());
		maps.coverageMap.resize(mapSize.x()*mapSize.y());
		for (int i = 0; i < mapSize.x()*mapSize.y(); i++)
		{
			uint8_t error = mapCount[c][i] == 0? 0 : (uint8_t)std::min(mapErrorAccum[c][i] / mapCount[c][i] * errorScale, 255.0f);
			uint8_t outliers = (uint8_t)std::min(mapOutliers[c][i] * outlierScale, 255.0f);
			uint8_t coverage = (uint8_t)std::min(mapCount[c][i] * coverageScale, 255.0f);
			maps.errorMap[i] = error;
			maps.outlierMap[i] = outliers;
			maps.coverageMap[i] = coverage;
			if (mapCount[c][i] > 0)
			{
				usedCells++;
				cellErrorAccum += maps.errorMap[i];
				cellTotalErrorAccum += error;
				if (cellErrorMax < error) cellErrorMax = error;
			}
		}

		Eigen::Map<Eigen::VectorXf> errorVec(camErrors[c].data(), camErrors[c].size());
		cameraErrors[c] = getErrorStats(errorVec);
	}

	LOGC(LTrace, "Error map has maximum reported error at %f, max error at %f, average cell error %f, "
		"avg capped cell error %f, among used cells, average cell error %f, avg capped cell error %f, max cell error %f\n", 
		maxReportedError, errorMax, cellTotalErrorAccum/index, cellErrorAccum/index, cellTotalErrorAccum/usedCells, cellErrorAccum/usedCells, cellErrorMax);

	return errors;
}


template<typename Scalar>
class OptimisationCallback final : public ceres::IterationCallback
{
public:
	const ObservationErrorTerms<Scalar, true> &errorTerm;
	const ObsData &data;
	std::function<void()> readParams;
	std::function<bool(OptErrorRes)> iteration;
	std::stop_token stopToken;

	VectorX<Scalar> errorVec;

	OptimisationCallback(const ObservationErrorTerms<Scalar, true> &errorTerm,
		const ObsData &data,
		const std::function<void()> &readParams,
		const std::function<bool(OptErrorRes)> &iteration,
		std::stop_token stopToken)
		: errorTerm(errorTerm), data(data), readParams(readParams), iteration(iteration), stopToken(stopToken)
	{
		errorVec = VectorX<Scalar>::Constant(errorTerm.residualCount, NAN);
	}

	ceres::CallbackReturnType operator()(const ceres::IterationSummary &summary) override
	{
		if (stopToken.stop_requested())
			return ceres::SOLVER_ABORT;

		int outlierCount = data.points.outlierSamples;
		int removedOutlierCount = 0;
		for (auto &tgt : data.targets)
			removedOutlierCount += tgt.outlierSamples;

		errorTerm.evaluateErrorsOnParams(errorVec);
		OptErrorRes res = logErrorStats("    New Errors", errorVec, outlierCount, removedOutlierCount);

		readParams();

		if (!iteration(res))
			return ceres::SOLVER_TERMINATE_SUCCESSFULLY;

		return ceres::SOLVER_CONTINUE;
	}
};

OptStopCode optimiseDataCeres(const OptimisationOptions &opt, ObsData &data, std::vector<CameraCalib> &cameraCalibs, std::function<bool(OptErrorRes)> iteration, std::stop_token stopToken, float toleranceFactor)
{
	if (data.points.totalSamples == 0 && data.targets.empty())
	{
		LOGC(LError, "Got no points nor targets in optimisation data!");
		return OptStopCode::BAD_PARAMS;
	}
	// Norm the camera transforms and record for later
	if (opt.normaliseScale && !data.targets.empty())
	{ // TODO: Allow scaling of targets too? Or just don't normalise, probably not worth it
		LOGC(LError, "Can not normalise scale for optimisation when data contains targets!");
		return OptStopCode::BAD_PARAMS;
	}
	ScopedLogCategory optLogCategory(LOptimisation, false);
	ScopedLogLevel optLogLevel(LDebug);

	// Prepare error terms including parameter blocking
	ObservationErrorTerms<ScalarInternal, true> errorTerm(data, cameraCalibs, opt, stopToken);
	// Condition cameras, then write all parameters to their blocks
	auto norm = setCameraNorms<CVScalar>(cameraCalibs, opt, 1.0);
	errorTerm.cameraParams.writeParameters(cameraCalibs);
	for (int t = 0; t < data.targets.size(); t++)
		errorTerm.targetParams[t].writeParameters(data.targets[t], norm);

	auto readParams = [&]()
	{
		// Read camera parameters
		errorTerm.cameraParams.readParameters(cameraCalibs);
		// Reapply previous norm
		setCameraNorms(cameraCalibs, opt, norm.second, norm.first);
		// Read out target parameters
		for (int t = 0; t < data.targets.size(); t++)
			errorTerm.targetParams[t].readParameters(data.targets[t], norm);
	};

	// Outliers still in datat, in error vector as zeros
	int outliers = data.points.outlierSamples;
	// Outliers removed from data, not in error vector
	int removedOutliers = 0;
	for (auto &tgt : data.targets)
		removedOutliers += tgt.outlierSamples;

	VectorX<ScalarInternal> errorVec = VectorX<ScalarInternal>::Constant(errorTerm.residualCount, NAN);
	{
		errorTerm.evaluateErrorsOnInput(errorVec);
		logErrorStats("    Error Before", errorVec, outliers, removedOutliers);
		errorTerm.evaluateErrorsOnParams(errorVec);
		logErrorStats("    Error Parsed", errorVec, outliers, removedOutliers);
	}

	// CANNOT let it take ownership, because alloc/free may just differ depending on compilation options of program vs library
	ceres::Problem::Options problem_options = {};
	problem_options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
	problem_options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
	problem_options.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;

	// Setup problem with all parameter blocks
	ceres::Problem problem(problem_options);
	errorTerm.cameraParams.addParameterBlocks(problem);
	for (auto &tgtParam : errorTerm.targetParams)
		tgtParam.addParameterBlocks(problem);

	// Add parameter blocks and error terms as residuals 
	std::vector<ceres::CostFunction*> allocatedCostFunctions;
	auto registerError = [&problem, &allocatedCostFunctions](auto &error)
	{
		if (error.residuals() == 0) return;
		using ErrorType = std::remove_reference<decltype(error)>::type;
		auto cost = new ceres::DynamicAutoDiffCostFunction<ErrorType, JetStride>(&error, ceres::DO_NOT_TAKE_OWNERSHIP);
		cost->SetNumResiduals(error.residuals());
		error.registerParameterBlocks(cost);
		auto blocks = error.getUsedBlocks();
		problem.AddResidualBlock(cost, nullptr, blocks.data(), blocks.size());
		allocatedCostFunctions.push_back(cost);
	};
	registerError(errorTerm.pointErrors);
	for (auto &targetError : errorTerm.targetErrors)
		registerError(targetError);

	if (problem.NumResiduals() < problem.NumParameters())
	{
		LOGC(LError, "Got only %d residuals to optimise %d parameters!\n", problem.NumResiduals(), problem.NumParameters());
		return OptStopCode::BAD_PARAMS;
	}

	ceres::Solver::Options options = {};
	options.num_threads = 8;
	options.max_num_iterations = 100;
	options.function_tolerance = toleranceFactor * 1e-6;
	options.gradient_tolerance = toleranceFactor * 1e-10;
	options.parameter_tolerance = toleranceFactor * 1e-8;
	// Setup solver type (default)
	options.linear_solver_type = ceres::LinearSolverType::SPARSE_NORMAL_CHOLESKY;
	options.sparse_linear_algebra_library_type = ceres::SparseLinearAlgebraLibraryType::EIGEN_SPARSE;
	options.dense_linear_algebra_library_type = ceres::DenseLinearAlgebraLibraryType::EIGEN;
	// Disable logging
	options.logging_type = ceres::LoggingType::SILENT;
	// Setup full-information callbacks
	options.update_state_every_iteration = true;
	options.callbacks.push_back(new OptimisationCallback<ScalarInternal>(errorTerm, data, readParams, iteration, stopToken));
	if (false)
	{
		// Report discrepancies between automatic diff and numerical diff
		options.check_gradients = true;
		// Numerical diff isn't even that accurate, 2% difference to it is expected, higher also exists
		options.gradient_check_relative_precision = 0.02f;
	}

	ceres::Solver::Summary summary;
	ceres::Solve(options, &problem, &summary);

	OptStopCode code;
	switch (summary.termination_type)
	{
	case ceres::CONVERGENCE:
		LOG(LOptimisation, LDebug, "Optimisation converged: %s", summary.message.c_str());
		code = OptStopCode::SUCCESS;
		break;
	case ceres::NO_CONVERGENCE:
		LOG(LOptimisation, LDarn, "Optimisation hit max iterations (%d): %s", options.max_num_iterations, summary.message.c_str());
		code = OptStopCode::BAD_SOLUTION;
		break;
	case ceres::FAILURE:
		LOG(LOptimisation, LWarn, "Optimisation failed: %s", summary.message.c_str());
		code = OptStopCode::BAD_SOLUTION;
		break;
	case ceres::USER_SUCCESS:
		LOG(LOptimisation, LDebug, "Optimisation succeeded on user decision: %s", summary.message.c_str());
		code = OptStopCode::SUCCESS;
		break;
	case ceres::USER_FAILURE:
		LOG(LOptimisation, LDarn, "Optimisation failed on user decision: %s", summary.message.c_str());
		code = OptStopCode::ABORTED;
		break;
	default:
		LOG(LOptimisation, LWarn, "Optimisation encountered unknown state: %s", summary.message.c_str());
		code = OptStopCode::BAD_NUMERICS;
		break;
	}

	if (summary.termination_type != ceres::USER_SUCCESS)
	{ // May have modified data to add outliers in iteration callback
		errorTerm.evaluateErrorsOnParams(errorVec);
		logErrorStats("    Error Total", errorVec, outliers, removedOutliers);
	}

	if (SHOULD_LOG(LOptimisation, LTrace))
	{
		LOG(LOptimisation, LTrace, "%s", summary.FullReport().c_str());
	}

	for (auto &cost : allocatedCostFunctions)
		delete cost;
	allocatedCostFunctions.clear();

	if (!summary.IsSolutionUsable())
		return OptStopCode::BAD_SOLUTION;

	if (!errorTerm.allFinite())
		return OptStopCode::BAD_NUMERICS;

	return code;
}

[[gnu::flatten, gnu::target_clones("arch=x86-64-v4", "default")]]
OptStopCode optimiseDataSparse(const OptimisationOptions &options, const ObsData &data, std::vector<CameraCalib> &cameraCalibs, std::function<bool(OptErrorRes)> iteration, std::stop_token stopToken, float toleranceFactor)
{
	return optimiseDataCeres(options, const_cast<ObsData&>(data), cameraCalibs, iteration, stopToken, toleranceFactor);
}

/**
 * Optimises a set of parameters (defined by options) to conform to the dataset of observations
 * Parameters may include camera extrinsics and intrinsics, but NOT target parameters, as they would need to be written back to data
 * iteration receives errors each iteration and can return false to abort further optimisation
 */
[[gnu::flatten, gnu::target_clones("arch=x86-64-v4", "default")]]
OptStopCode optimiseCameras(const OptimisationOptions &options, const ObsData &data, std::vector<CameraCalib> &cameraCalibs, std::function<bool(OptErrorRes)> iteration, std::stop_token stopToken)
{
	assert(data.targets.empty() || (!options.motion && !options.structure));
	return optimiseDataCeres(options, const_cast<ObsData&>(data), cameraCalibs, iteration, stopToken, 10.0f);
}

/**
 * Optimises target structure and motion to conform to the dataset of observations
 * iteration receives errors each iteration and can return false to abort further optimisation
 */
[[gnu::flatten, gnu::target_clones("arch=x86-64-v4", "default")]]
OptStopCode optimiseTargets(const ObsData &data, const std::vector<CameraCalib> &cameraCalibs, std::function<bool(OptErrorRes)> iteration, std::stop_token stopToken, float toleranceFactor)
{
	assert(data.points.points.empty());
	if (data.targets.empty()) return OptStopCode::BAD_PARAMS;
	return optimiseDataCeres(
		OptimisationOptions(false, false, false, true, false), 
		const_cast<ObsData&>(data), const_cast<std::vector<CameraCalib>&>(cameraCalibs), iteration, stopToken, toleranceFactor);
}