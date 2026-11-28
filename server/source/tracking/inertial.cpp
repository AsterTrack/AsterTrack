/**
AsterTrack Optical Tracking System
Copyright (C)  2025 Seneral <contact@seneral.dev> and contributors

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU Lesser General Public License as
published by the Free Software Foundation, either version 3 of the
License, or (at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU Lesser General Public License for more details.

You should have received a copy of the GNU Lesser General Public License
along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

#include "util/eigendef.hpp"
#include "util/util.hpp" // printMatrix

#include "pipeline/pipeline.hpp"
#include "tracking/tracking.hpp"
#include "tracking/detail/kalman.hpp"
#include "imu/integration.inl"

#include "signals.hpp"

#include "util/log.hpp"

#include "flexkalman/FlexibleKalmanFilter.h"
#include "flexkalman/FlexibleUnscentedCorrect.h"
#include "flexkalman/FlexibleKalmanCorrect.h"


#include "unsupported/Eigen/NonLinearOptimization"

static bool interruptAlignFrameSpan(TrackerInertialCalibration &calib);
static bool recordAlignFrameSpans(TrackerInertialCalibration &calib, const TrackerFilter &filter);
static float findIMUAlignment(TrackerInertialCalibration &calib);

template<typename IMUSamples>
static int integrateIMUUntil(const IMUCalib &calib, IMUIntegration &integration, const IMUSamples &samples, TimePoint_t time, bool noInterpolation)
{
	auto offset = std::chrono::microseconds((int)calib.timestampOffsetUS);
	TimePoint_t start = integration.timeEnd - offset, end = time - offset;

	if (samples.empty())
		return 0;

	auto itBegin = samples.begin();
	if (integration.sampleEnd > samples.beginIndex() && integration.sampleEnd < samples.endIndex())
	{ // Start search from last sample used (or initial hint specified)
		itBegin = samples.pos(integration.sampleEnd);
		while (itBegin != samples.begin() && std::prev(itBegin)->timestamp > start) itBegin--;
		while (itBegin != samples.end() && itBegin->timestamp <= start) itBegin++;
	}
	else
	{ // Cold start
		itBegin = std::lower_bound(samples.begin(), samples.end(), start);
		integration.sampleBegin = itBegin.index();
	}
	if (itBegin == samples.end())
	{ // Allow using a slightly out-of-date sample
		itBegin = std::prev(itBegin);
		if (dtMS(itBegin->timestamp, start) > 20)
			return 0;
	}

	// Pick reference sample (last or first)
	auto itLast = itBegin;
	if (itBegin != samples.begin() && dtMS(std::prev(itBegin)->timestamp, itBegin->timestamp) < 20)
		itLast = std::prev(itBegin);

	// Find last IMU sample before specified maximum time (e.g. current frame)
	auto itEnd = itBegin;
	while (itEnd != samples.end() && itEnd->timestamp < end) itEnd++;

	// Integrate range of IMU samples
	TimePoint_t lastTime = integration.timeEnd;
	int integrated = 0;
	for (auto it = itBegin; it < itEnd; it++)
	{
		CVScalar dtSample = dtS<CVScalar>(lastTime, it->timestamp);
		integrateIMUSample(integration, calib, *it, *itLast, dtSample);
		lastTime = it->timestamp;
		itLast = it;
		integrated++;
	}

	if (noInterpolation || itEnd == samples.end())
	{
		integration.sampleEnd = itEnd.index();
		integration.timeEnd = lastTime + offset;
		return integrated;
	}
	else
	{
		CVScalar dtRemaining = dtS<CVScalar>(lastTime, end);
		integrateIMUSample(integration, calib, *itEnd, *itLast, dtRemaining);
		integration.sampleEnd = itEnd.index()+1;
		integration.timeEnd = end + offset;
		return integrated+1;
	}
}

int integrateIMUUntil(const IMU &imu, const IMUCalib &calib, IMUIntegration &integration, TimePoint_t time, bool noInterpolation)
{
	if (imu.isFused)
	{
		auto samples = imu.samplesFused.getView<true>();
		return integrateIMUUntil(calib, integration, samples, time, noInterpolation);
	}
	else
	{
		auto samples = imu.samplesRaw.getView<true>();
		return integrateIMUUntil(calib, integration, samples, time, noInterpolation);
	}
}

IMUIntegration integrateIMUTimeSpan(const IMU &imu, const IMUCalib &calib, TimePoint_t A, TimePoint_t B)
{
	if (imu.isFused)
	{
		auto samples = imu.samplesFused.getView<true>();
		if (samples.empty()) return {};

		IMUIntegration integration = { A, A, 0, samples.endIndex()-1 };
		int integrated = integrateIMUUntil(calib, integration, samples, B, false);
		return integration;
	}
	else
	{
		auto samples = imu.samplesRaw.getView<true>();
		if (samples.empty()) return {};

		IMUIntegration integration = { A, A, 0, samples.endIndex()-1 };
		int integrated = integrateIMUUntil(calib, integration, samples, B, false);
		return integration;
	}
}

bool integrateIMU(TrackerFilter &filter, TrackerInertial &inertial, TrackerObservation &obs,
	TimePoint_t time, const TargetTrackingParameters &params)
{
	typename TrackerFilter::Model model(params.filter.dampeningPos, params.filter.dampeningRot, params.filter.noisePos, params.filter.noiseRot);

	IMUIntegration preintegration = integrateIMUTimeSpan(*inertial.imu, inertial.calib, filter.time, time);
	if (preintegration.sampleBegin == preintegration.sampleEnd)
		return false;

	// Convert and apply calibration onto integration
	auto conv = inertial.calib.conversion.cast<double>();
	Eigen::Quaterniond convDQuat(conv * preintegration.dQuat.matrix());
	Eigen::Quaterniond startQuat = filter.state.getCombinedQuaternion() * inertial.calib.orientation;
	Eigen::Quaterniond predQuat = startQuat * inertial.calib.orientation * convDQuat * inertial.calib.orientation.conjugate();
	Eigen::Vector3d predPos = filter.state.position() + startQuat * (conv * preintegration.dPos);
	Eigen::Vector3d predVel = filter.state.velocity() + startQuat * (conv * preintegration.dVel);

	double timestep = dtS(filter.time, preintegration.timeEnd);
	if (timestep > 0.05f) LOG(LTracking, LWarn, "Timestep for IMU was %.1fms", timestep*1000.0f);
	flexkalman::predict(filter.state, model, timestep);
	filter.time = preintegration.timeEnd;
	inertial.fusion.lastIntegration = preintegration.timeEnd;
	obs.ext.extrapolated = filter.state.getIsometry().cast<float>();

	auto filterState = filter.state;
	PreintegratedIMUMeasurement measurement{predQuat, predPos, predVel, Eigen::Matrix<double,9,9>::Identity()/100};
	flexkalman::SigmaPointParameters sigmaParams(params.filter.sigmaAlpha, params.filter.sigmaBeta, params.filter.sigmaKappa);
	if (!flexkalman::correctUnscented(filterState, measurement, true, sigmaParams))
	{
		LOG(LTrackingFilter, LDarn, "Failed to correct pose in IMU filter! Reset!");
	}

	obs.ext.inertialIntegrated = Pose3f(predPos.cast<float>(), predQuat.cast<float>());
	obs.ext.inertialFused = Pose3f(filterState.position().cast<float>(), filterState.getCombinedQuaternion().cast<float>());
	obs.ext.inertialFiltered = Pose3f(filterState.position().cast<float>(), filterState.getCombinedQuaternion().cast<float>());
	if (filter.lastObsFrame < 0) // TODO: Or if not tracked for a bit
		obs.pose.filtered = obs.ext.inertialFiltered;

	//observation.covIMU = ;

	if (inertial.calibValid && params.filter.imu.useForPrediction)
	{ // Actually apply IMU integrations to state
		filter.state = filterState;
	}

	return true;
}

IMUCalibrationEvent postCorrectIMU(TrackedTarget &tracker, const TargetMatch2D &match, const FrameRecord &frame, const InertialCalibrationParameters &params)
{
	auto &inertial = tracker.inertial;

	// Update IMU positions
	tracker.obs.ext.inertialIntegrated.translation() = tracker.filter.state.position().cast<float>();
	tracker.obs.ext.inertialFused.translation() = tracker.filter.state.position().cast<float>();

	//LOG(LTrackingIMU, LDebug, "Re-basing IMU Integration!");
	if (inertial.fusion.corrections == 0 || !inertial.calibValid)
	{
		inertial.fusion.quat = tracker.filter.state.getCombinedQuaternion();
		inertial.fusion.time = frame.time;
	}
	else
	{
		inertial.fusion.quat = inertial.fusion.quat.slerp(0.1f, tracker.filter.state.getCombinedQuaternion());
		inertial.fusion.time = frame.time;
	}
	inertial.fusion.corrections++;

	if (!tracker.inertial.calibration)
	{ // Initialise calibration
		inertial.calibValid = inertial.calibDone = false;
		inertial.calibration = std::make_shared<Synchronised<TrackerInertialCalibration>>(std::in_place_t(), tracker.id, inertial.imu, inertial.calib);
		auto calib_lock = inertial.calibration->contextualLock();
		auto &calib = *calib_lock;
		if (calib.calib.orientation.coeffs().hasNaN())
		{
			LOG(LTrackingIMU, LInfo, "IMU %d is starting first alignment!", calib.imu->index);
			calib.phase = IMU_CALIB_ALIGNMENT;
		}
		else if (calib.calib.offset.hasNaN())
		{
			LOG(LTrackingIMU, LInfo, "IMU %d is starting initial full calibration!", calib.imu->index);
			calib.phase = IMU_CALIB_INITIAL;
		}
		else
		{
			LOG(LTrackingIMU, LInfo, "IMU %d is starting calibration optimisation!", calib.imu->index);
			calib.phase = IMU_CALIB_OPTIMISATION;
		}
		return IMU_CALIB_INITIALISED;
	}

	auto calib_lock = inertial.calibration->contextualLock();
	auto &calib = *calib_lock;

	IMUCalibrationEvent event = IMU_CALIB_NO_ACTION;

	if (calib.phase & IMU_CALIB_ALIGNMENT)
	{
		bool newSamples = recordAlignFrameSpans(calib, tracker.filter);
		if (newSamples && (calib.samples.size() % 5) == 0)
			event = IMU_CALIB_ALIGN_IMU;
	}
	else
		calib.samplingAlignment = false;

	return event;
}

IMUCalibrationEvent postCorrectIMU(InertialMarker &tracker, const TriangulatedPoint &match, const FrameRecord &frame, const InertialCalibrationParameters &params)
{
	// TODO: Different calibration & fusion routines for single marker with IMU associated
	return IMU_CALIB_NO_ACTION;
}

void interruptIMU(TrackerInertial &inertial)
{
	if (inertial.calibration)
	{
		auto calib_lock = inertial.calibration->contextualLock();
		auto &calib = *calib_lock;
		interruptAlignFrameSpan(calib);
	}
}

void resetIMU(TrackerInertial &inertial)
{
	interruptIMU(inertial);
	inertial.fusion = {};
}

void handleInertialCalibration(PipelineState &pipeline, TrackerInertialCalibRef &calibRef, IMUCalibrationEvent event, const InertialCalibrationParameters &params)
{
	if (event == IMU_CALIB_INITIALISED)
	{ // Initialise calibration
		auto list_lock = pipeline.imuCalib.trackerInertialCalibs.contextualLock();
		auto ins = list_lock->insert({ calibRef->contextualRLock()->trackerID, calibRef });
		if (!ins.second)
		{ // If there was already an inertial calibration, use that, and replace the just initialised on (via reference)
			// This is relevant for when Tracked objects get recreated between appended recordings - calibration should be reattached
			calibRef = ins.first->second;
		}
		return;
	}

	auto calib_lock = calibRef->contextualLock();
	auto &calib = *calib_lock;

	if (event == IMU_CALIB_ALIGN_IMU)
	{ // Attempt to align IMU orientation to collected samples
		int countSamples = calib.samples.size();
		float angleError = findIMUAlignment(calib);
		if ((countSamples >= 5 && angleError < 2) || (countSamples >= 10 && angleError < 5) || (countSamples >= 20 && angleError < 10))
		{ // Rough alignment achieved
			calib.phase = IMU_CALIB_INITIAL;
			LOG(LTrackingIMU, LInfo, "Accepting rough IMU alignment! Achieved error of %.2f° with %d samples!", angleError, countSamples);
		}
	}
}

const int MinSamples = 50, MaxSamples = 300;
const double MinAngle = 20, MaxAngle = 60;
const double MinAngularVel = 0.1f, MaxAngularVel = 5.0f;

static bool interruptAlignFrameSpan(TrackerInertialCalibration &calib)
{
	if (!calib.samplingAlignment) return false;
	int samplesCount = calib.current.integration.sampleEnd - calib.current.integration.sampleBegin;
	float angleDiff = Eigen::AngleAxisd(calib.current.quatBegin.conjugate() * calib.current.quatEnd).angle()*180/PI;

	bool accept = samplesCount >= MinSamples && angleDiff >= MinAngle;
	if (accept)
	{ // Accept collected samples for calibration
		calib.samples.push_back(std::move(calib.current));
	}
	calib.current = {};
	calib.samplingAlignment = false;
	return accept;
}

static bool recordAlignFrameSpans(TrackerInertialCalibration &calib, const TrackerFilter &filter)
{
	int samplesCount = calib.current.integration.sampleEnd - calib.current.integration.sampleBegin;
	float angleDiff = Eigen::AngleAxisd(calib.current.quatBegin.conjugate() * filter.state.getCombinedQuaternion()).angle()*180/PI;
	double angularVel = filter.state.angularVelocity().norm();

	bool stopSampling = false;
	if (angularVel < MinAngularVel || angularVel > MaxAngularVel)
		stopSampling = true;
	else if (samplesCount >= MaxSamples || angleDiff >= MaxAngle)
		stopSampling = true; // Stop collection after reaching upper limits
	else if (calib.samplingAlignment && dtMS(calib.current.integration.timeEnd, filter.time) > 20)
		stopSampling = true; // Interrupt collection due to missing IMU samples

	if (calib.samplingAlignment && stopSampling)
	{ // Accumulation got interrupted
		return interruptAlignFrameSpan(calib);
	}
	else if (!calib.samplingAlignment && !stopSampling)
	{ // Start new collection
		calib.samplingAlignment = true;
		// Start integration for frame span
		calib.current = {};
		calib.current.integration = { filter.time, filter.time };
		calib.current.quatBegin = filter.state.getCombinedQuaternion();
	}
	else if (calib.samplingAlignment)
	{ // Integrate up until new optical measurement and record corresponding optical rotation
		integrateIMUUntil(*calib.imu, calib.calib, calib.current.integration, filter.time, false);
		calib.current.quatEnd = filter.state.getCombinedQuaternion();
	}

	return false;
}

template<typename M> 
constexpr auto Mat = [](auto m, auto... ms) {
	return ((M()<<m),...,ms).finished();
};

static const std::vector<Eigen::Matrix3i> convAxisSwizzle = {
	Mat<Eigen::Matrix3i>( 1,0,0, 0,1,0, 0,0,1 ),
	Mat<Eigen::Matrix3i>( 0,1,0, 1,0,0, 0,0,1 ),
	Mat<Eigen::Matrix3i>( 0,0,1, 0,1,0, 1,0,0 ),
	Mat<Eigen::Matrix3i>( 1,0,0, 0,0,1, 0,1,0 ),
};
static const std::vector<Eigen::Vector3i> convAxisFlip = {
	Eigen::Vector3i(+1,+1,+1),
	Eigen::Vector3i(-1,+1,+1),
	Eigen::Vector3i(+1,-1,+1),
	Eigen::Vector3i(+1,+1,-1),
	Eigen::Vector3i(-1,-1,+1),
	Eigen::Vector3i(+1,-1,-1),
	Eigen::Vector3i(-1,+1,-1),
	Eigen::Vector3i(-1,-1,-1)
};

struct AlignmentErrorTerm
{
	enum
	{
		InputsAtCompileTime = Eigen::Dynamic,
		ValuesAtCompileTime = Eigen::Dynamic
	};
	typedef double Scalar;
	typedef Eigen::Matrix<Scalar, InputsAtCompileTime, 1> InputType;
	typedef Eigen::Matrix<Scalar, ValuesAtCompileTime, 1> ValueType;
	typedef Eigen::Matrix<Scalar, ValuesAtCompileTime, InputsAtCompileTime> JacobianType;

	std::vector<TrackerInertialCalibration::IntegratedFrameSpan> integratedSamples;

	static int conversions() { return convAxisSwizzle.size()*convAxisFlip.size(); }

	int conv = 0;

	Eigen::Matrix3i getConversion() const
	{
		Eigen::Matrix3i conversion = convAxisSwizzle[conv/convAxisFlip.size()];
		Eigen::Vector3i flip = convAxisFlip[conv%convAxisFlip.size()];
		conversion.col(0) *= flip(0);
		conversion.col(1) *= flip(1);
		conversion.col(2) *= flip(2);
		return conversion;
	}

	Eigen::Quaterniond convert(Eigen::Matrix3d conversion, Eigen::Quaterniond quat) const
	{
		quat.vec() = conversion * quat.vec();
		return quat;
	}

	Eigen::Quaterniond getQuatDiff(TrackerInertialCalibration::IntegratedFrameSpan sample, Eigen::Matrix3d conversion, Eigen::Quaterniond orientation) const
	{
		Eigen::Quaterniond dQuat = sample.quatBegin.conjugate() * sample.quatEnd;
		Eigen::Quaterniond intConv(conversion * sample.integration.dQuat.matrix());
		Eigen::Quaterniond integration = (orientation * intConv * orientation.conjugate());
		return dQuat.conjugate() * integration;
	}

	int operator()(const Eigen::VectorXd &coeffs, Eigen::VectorXd &errors) const
	{
		Eigen::Quaterniond orientation = DecodeAAQuat<double>(coeffs.head<3>());
		Eigen::Matrix3d conversion = getConversion().cast<double>();
		int index = 0;
		for (int i = 0; i < integratedSamples.size(); i++, index++)
			errors(index) = Eigen::AngleAxisd(getQuatDiff(integratedSamples[i], conversion, orientation)).angle();
		return 0;
	}

	int inputs() const { return 3; }
	int values() const { return integratedSamples.size(); }
};

static float findIMUAlignment(TrackerInertialCalibration &calib)
{
	// Precalculation for integrated alignment
	float diffAvg = 0;
	for (auto &sample : calib.samples)
		diffAvg += Eigen::AngleAxisd(sample.quatEnd * sample.quatBegin.conjugate()).angle();
	diffAvg = diffAvg/calib.samples.size();

	float bestError = std::numeric_limits<float>::max();
	Eigen::Matrix<int8_t,3,3> conversion;
	Eigen::Quaterniond orientation;
	int bestConv = -1;

	LOG(LTrackingIMU, LInfo, "Attempting to calibrate IMU orientation alignment to target!");

	AlignmentErrorTerm errorTerm = {};

	for (int c = 0; c < AlignmentErrorTerm::conversions(); c++)
	{
		errorTerm.integratedSamples.clear();
		errorTerm.conv = c;
		Eigen::VectorXd quatCoeff = Eigen::VectorXd::Random(errorTerm.inputs());

		LOG(LTrackingIMU, LInfo, "    Aligning with %d integrated samples assuming conversion %d:",
			 (int)calib.samples.size(), c);

		errorTerm.integratedSamples = calib.samples;

		Eigen::VectorXd errorsPre(errorTerm.values());
		errorTerm(quatCoeff, errorsPre);

		Eigen::NumericalDiff<AlignmentErrorTerm> errorGradient(errorTerm);
		Eigen::LevenbergMarquardt<Eigen::NumericalDiff<AlignmentErrorTerm>, double> lm(errorGradient);
		auto status = lm.minimize(quatCoeff);
		auto &errorsOpt = lm.fvec;

		{ // LOGGING ONLY:

			auto errorsSamples = errorsOpt.tail(calib.samples.size());
			LOG(LTrackingIMU, LInfo,
				"        Optimised error of %f° to %f° with max %f° - relative error %f%%",
				errorsPre.mean()*180/PI, errorsOpt.mean()*180/PI, errorsOpt.maxCoeff()*180/PI, errorsSamples.mean()/diffAvg*100);

			LOG(LTrackingIMU, LDebug, "            Errors Pre: %s", printMatrix((errorsPre*180/PI).transpose()).c_str());
			LOG(LTrackingIMU, LDebug, "            Errors Opt: %s", printMatrix((errorsOpt*180/PI).transpose()).c_str());

			Eigen::VectorXd errorsRel = Eigen::VectorXd::Zero(errorsSamples.size());
			Eigen::VectorXd dObserved = Eigen::VectorXd::Zero(errorsSamples.size());
			Eigen::VectorXd dIntegrated = Eigen::VectorXd::Zero(errorsSamples.size());
			Eigen::VectorXd maxDT = Eigen::VectorXd::Zero(errorsSamples.size());
			for (int i = 0; i < calib.samples.size(); i++)
			{
				auto &sample = calib.samples[i];
				errorsRel(i) = errorsSamples(i) / Eigen::AngleAxisd(sample.quatEnd * sample.quatBegin.conjugate()).angle();
				dObserved(i) = Eigen::AngleAxisd(sample.quatEnd * sample.quatBegin.conjugate()).angle() * 180/PI;
				dIntegrated(i) = Eigen::AngleAxisd(sample.integration.dQuat).angle() * 180/PI;
				maxDT(i) = std::max((double)dtMS(sample.integration.timeBegin, sample.integration.timeEnd), maxDT(i));
			}

			LOG(LTrackingIMU, LDebug, "            Relative Errors (x):  %s", printMatrix(errorsRel.transpose()).c_str());
			LOG(LTrackingIMU, LDebug, "            dObserved (°):  %s", printMatrix(dObserved.transpose()).c_str());
			LOG(LTrackingIMU, LDebug, "            dIntegrated (°):  %s", printMatrix(dIntegrated.transpose()).c_str());
			LOG(LTrackingIMU, LDebug, "            Max dT (ms):  %s", printMatrix(maxDT.transpose()).c_str());
		}

		if (errorTerm.values() > 0)
		{
			Eigen::VectorXd errors(errorTerm.values());
			errorTerm(quatCoeff, errors);
			float angleErr = errors.mean()*180/PI;
			if (angleErr*1.001f < bestError)
			{
				bestError = angleErr;
				conversion = errorTerm.getConversion().cast<int8_t>();
				orientation = DecodeAAQuat<double>(quatCoeff.head<3>()); 
				bestConv = c;
				if (angleErr < 2.0f)
					break;
			}
		}
	}

	if (bestConv >= 0)
	{
		LOG(LTrackingIMU, LInfo, "Selected best conversion %d with error %f°", bestConv, bestError);
		LOG(LTrackingIMU, LDebug, "Orientation Quat: (%f, %f, %f), %f", orientation.x(), orientation.y(), orientation.z(), orientation.w());
		LOG(LTrackingIMU, LDebug, "Conversion matrix: \n%s", printMatrix(conversion).c_str());

		calib.calib.conversion = conversion;
		calib.calib.orientation = orientation.cast<CVScalar>();
		return bestError;
	}
	return NAN;
}
