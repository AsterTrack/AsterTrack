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

#ifndef TARGET_PARAMETERS_H
#define TARGET_PARAMETERS_H

#define INCLUDE_MATCHING_PARAMS_ONLY
#include "util/matching.hpp"

#define INCLUDE_COVARIANCE_PARAMS_ONLY
#include "target/detail/covariance.hpp"

#define INCLUDE_ROTATION_GEN_PARAMS_ONLY
#include "target/detail/rotationGen.hpp"

#include "util/eigendef.hpp"

/**
 * Parameters for target algorithms
 */

struct TargetMatchingParametersFast
{
	float matchRadius = 2.0f*InvariantPixelSize;
	MatchingParameters match = { 0.1f*InvariantPixelSize, 2, 2, 2, 1 };
};

// Cannot be constexpr because of MSVC and standard < C++26
static float getFalloffFactorSq(float radius, int power, float cutoff = 0.05f)
{ // Factor to rescale a squared value for falloff computation
	float falloffEnd = std::pow(1/cutoff-1, 1.0f/power);
	return falloffEnd / (radius*radius);
}

struct TargetMatchingParametersSlow
{
	// Factors for final match filter value
	float differenceFactor = 0.1f;
	float mismatchFactor = 2.0f;
	float maxValue = 2.0f;

	// Matches to consider
	int maxCandidates = 10;
	float matchRadius = 20.0f*InvariantPixelSize;

	// Calculation of difference in position
	float differenceRadius = 15.0f*InvariantPixelSize;
	int differenceFalloff = 2;
	float differenceFalloffFactorSq = getFalloffFactorSq(differenceRadius, differenceFalloff);

	// Influence of neighbouring markers on mismatch
	float influenceRadius = 70.0f*InvariantPixelSize;
	int influenceFalloff = 2;
	float influenceFalloffFactorSq = getFalloffFactorSq(influenceRadius, influenceFalloff);
	// Evaluating similarity of neighbouring matches for mismatch
	float similarityRadius = 7.0f*InvariantPixelSize;
	int similarityFalloff = 2;
	float similarityFalloffFactorSq = getFalloffFactorSq(similarityRadius, similarityFalloff);
	// Mismatch is roughly 1 / (similarity*influence)
	float mismatchPower = 2.5f;

	MatchingParameters match = { 0.02f, 2, 2, 2, 1 };
};

struct TargetMatchingParametersUncertain
{
	// Accounting for excessive uncertainty after initial match
	float perpDeviation = 1.2f;
	float stepLength = 3.0f*InvariantPixelSize;
	int maxSteps = 20;
	TargetMatchingParametersFast subMatch = {};
};

struct TargetOptimisationParameters
{
	int maxOutlierIterations = 20;
	int maxRefineIterations = 5;
	float refineTolerances = 10.0f;
	float outlierTolerances = 200.0f;
	float outlierErrorLimit = 2.0f*PixelSize;
	float outlierGrouping = 0.9f;
	float outlierSigma = 2.5f;
	float outlierVarMin = 0.5f*PixelSize;
	double predictionInfluence = 0.000005f;
	double jacobianEpsilon = 0.0000012f;
};

struct TargetFilteringParameters
{
	// General behaviour for all filters
	float sigmaInitState = 225, sigmaInitChange = 3150;
	float trackSigma = 1;
	float dampeningPos = 0.95f, dampeningRot = 0.9f;
	float noisePos = 0.01f, noiseRot = 0.1f;

	// UKF settings for all filters
	float sigmaAlpha = 0.001f, sigmaBeta = 2.0f, sigmaKappa = 0.0f;

	// Full Target Pose Filter Update
	struct {
		bool useUnscented = true;
		bool useSyntheticCov = false;
		float stdDevPos = 0.0001f, stdDevEXP = 0.002f;
		NumericCovarianceParameters cov;
	} pose = {};

	// Partial Target Points Filter Update
	struct {
		float stdDev = 3.0f * PixelSize;
		int obsLimit = 7;
		bool useUnscented = false;
		bool useNumericJac = true;
		double jacobianEpsilon = 0.000008;
		bool separateCorrections = false;
	} point = {};

	// IMU Filter Update
	struct {
		float stdDevAccel = 0.00001f, stdDevIMU = 0.004f;
		bool useForPrediction = true;
	} imu = {};

	template<typename Scalar>
	Eigen::Matrix<Scalar,6,6> getSyntheticCovariance() const
	{
		Eigen::Matrix<Scalar,6,6> covariance = Eigen::Matrix<Scalar,6,6>::Identity();
		covariance.diagonal().template head<3>().setConstant(pose.stdDevPos*pose.stdDevPos);
		covariance.diagonal().template tail<3>().setConstant(pose.stdDevEXP*pose.stdDevEXP);
		return covariance;
	}
};

struct TargetDetectionConfig
{
	bool match3D = true; // Quick, but may not work on all targets
	// Computationally intensive 2D detection methods (limited number active at the same time):
	bool search2D = true; // Faster, may not work on targets with few markers visible at once
	bool probe2D = true; // Slower, should work on all targets

	// Critical parameters that may be tuned per target:
	int probeCount = 1000; // Rotation sample count for probe2D
	float matchTolerance = 1.0f; // Additional tolerance for match3D as factor
	float matchUncertainty = 0.0f; // Additional uncertainty for match3D in m
};

struct TargetDetectionParameters
{
	bool suspendDetections = false;
	bool useAsyncDetection = true;
	int maxParallelism = 8;
	struct
	{
		float errorMax = 5.0f*PixelSize;
		float errorSigma = 3;
		int maxCandidates = 10;
		bool allowSingleCamera = true;
		bool useSyntheticCov = true;
		float covSigma = 1000000;
	} search;
	RotationGenerationParameters rotGen;
	struct
	{
		int minObs = 8;
		float errorInitialMax = 8.0f*PixelSize;
		float errorMax = 2.0f*PixelSize;
		int maxCandidates = 20;
	} probe;
	struct
	{
		bool quickAssignTargetMatches = false;
		float sigmaError = 2.0f;
		float poseSigmaError = 4.0f;
		int minPointCount = 5;
		float maxErrorRMSE = 5;
		//bool useSyntheticCov = true; // No alternative
		float covSigma = 1000000; // Lower this?
	} tri;
	struct init2d
	{ // Initial 2D marker matching used in search and probe
		float expandMarkerViewAngle = 0.0f;
		float normaliseDistance = 5.0f;
		TargetMatchingParametersSlow match = {};
		TargetOptimisationParameters opt = {};
		// Quality
		struct {
			int focus = 6;
			int total = 10;
		} minObservations = {};
	} init2d = {};
};

struct TargetMistrustParameters
{
	float noTrackingAccum = 0.2f;
	float highErrorFactor = 100.0f;
	float highErrorThreshold = 0.8f*PixelSize;
	float matchedMarkerFactor = 0.98f;
	float conflictedMarkerAccum = 0.02f;
	float unmatchedCertainAccum = 0.01f;
	float unmatchedObservationsAccum = 0.005f;
	float unmatchedProjectionsAccum = 0.0005f;
	float closebyObservationsRange = 0.8f;
	float maxMistrust = 1.0f;
	float maxMistrustStart = 0.3f;
	int mistrustEasePeriod = 50;
};

struct TargetTrackingParameters
{
	int maxParallelism = 8;
	// Prediction
	float minStdDev3D = 0.0f;
	float addUncertainty3D = 0.02f;
	float uncertaintySigma = 3;
	// Marker Matching
	float expandMarkerViewAngle = 0.025f;
	bool inverseDistExpand = false;
	float normaliseDistance = 5.0f;
	TargetMatchingParametersFast matchFast = {};
	struct { // Selecting whether to go down recover path
		int minCamerasGood = 2;
		int cameraGoodObs = 5;
		float cameraGoodRatio = 0.7f;
		int minImprovePoints = 2;
		float minImproveFactor = 1.3f;
		int maxRecoverStages = 2;
	} selectRecover = {};
	TargetMatchingParametersSlow matchRecover = {};
	struct { // Selecting whether to go down single camera uncertainty path
		// Uncertain matching is too unstable, may destroy a fine matching
		// A/B Testing didn't result in a clear benefit either way, so rework it in the future
		int maxCamerasGood = 0; // Disabled via this. Would be 2
		int cameraGoodObs = 5;
		float cameraGoodRatio = 0.7f;
		float maxDominantFactor = 2.0f;
	} selectUncertain = {};
	TargetMatchingParametersUncertain matchUncertain = {};
	TargetMatchingParametersFast matchFastFinal = {};
	// Quality
	struct {
		int minTotalObs = 3;
		int minCameraObs = 1;
		float maxTotalError = 2.0f*PixelSize;
	} quality = {};
	// Mistrust
	TargetMistrustParameters mistrust = {};
	// Optimisation
	bool alwaysFinalOpt = true;
	TargetOptimisationParameters opt = {};
	// Filtering
	TargetFilteringParameters filter = {};
};

// Two more used statically, no easy access to TargetDetectionParameters::triDetection, but recorded here nonetheless
extern int triTargetMinRelations;
extern float triTargetMinDistance;

#endif // TARGET_PARAMETERS_H