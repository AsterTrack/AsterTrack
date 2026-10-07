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

#ifndef TRACKING_3D_H
#define TRACKING_3D_H

#include "target/target.hpp"
#include "target/tracking2D.hpp"
#include "imu/imu.hpp"
#include "tracking/inertial.hpp"
#include "tracking/virtual.hpp"
#include "pipeline/record.hpp"

#include "util/util.hpp" // TimePoint_t
#include "util/eigendef.hpp"
#include "util/stats.hpp"

#include "detail/kalman_3dof.hpp"
#include "flexkalman/process/PoseSeparatelyDampedConstantVelocity.h"
#include "flexkalman/state/PoseState.h"

/**
 * Tracking a target (set of markers) in 3D space
 */

/* Tracker Components */

struct TrackerFilter
{
	using State = flexkalman::pose_externalized_rotation::State;
	using Model = flexkalman::PoseSeparatelyDampedConstantVelocityProcessModel<State>;

	// Current state
	State state;
	TimePoint_t time;

	// Information about state
	OptFrameNum firstObsFrame;
	TimePoint_t firstObservation;
	OptFrameNum lastObsFrame;
	TimePoint_t lastObservation;
	OptFrameNum lastIMUSample;
	TimePoint_t lastIMUTime;

	inline TrackerFilter() : state{}, firstObsFrame(-1), lastObsFrame(-1), lastIMUSample(-1) {}

	inline TrackerFilter(Eigen::Isometry3f pose, TimePoint_t time, OptFrameNum frame, const TargetTrackingParameters &params)
		 : state{}, lastIMUSample(-1)
	{
		firstObsFrame = lastObsFrame = frame;
		firstObservation = lastObservation = time;
		this->time = time;
		state = {};
		state.position() = pose.translation().cast<double>();
		state.setQuaternion(Eigen::Quaterniond(pose.rotation().cast<double>()));
		Eigen::Matrix<double,6,6> covariance = params.filter.getSyntheticCovariance<double>();
		state.errorCovariance().topLeftCorner<6,6>() = covariance * (params.filter.sigmaInitState*params.filter.sigmaInitState);
		state.errorCovariance().bottomRightCorner<6,6>() = covariance * (params.filter.sigmaInitChange*params.filter.sigmaInitChange);
	}
};

struct TrackerTarget
{
	// Calibrated target template
	TargetCalibration3D calib;

	// Config of detection methods used for this target 
	TargetDetectionConfig detectionConfig;

	// Store internal data for visualisation purposes (low overhead)
	TargetTracking2DData data;

	TrackerTarget(TargetCalibration3D &&calib, TargetDetectionConfig config) :
		calib(std::move(calib)), detectionConfig(config), data{} {}
};

struct TrackerMarker
{
	// For matching of markers, either single marker size or target radius
	float size;

	TrackerMarker(float size) : size(size) {}
};

struct TrackerInertial
{
	std::shared_ptr<IMU> imu;
	IMUCalib calib;
	bool calibDirty;

	TrackerInertialCalibration calibration = {};
	TrackerInertialFusion fusion = {};

	TrackerInertial() : imu(), calibration{}, fusion{} {}
	TrackerInertial(std::shared_ptr<IMU> &imu, IMUCalib calib) : imu(imu), calib(calib), calibration{}, fusion{} {}
	TrackerInertial(std::shared_ptr<IMU> &&imu, IMUCalib calib) : imu(std::move(imu)), calib(calib), calibration{}, fusion{} {}

	operator bool() const { return imu != nullptr; }
};

struct TrackerObservation
{
	TimePoint_t time;
	TrackerPose pose;
	TrackerPoseExtended ext;

	TrackerObservation() {}

	TrackerObservation(Eigen::Isometry3f pose_, TimePoint_t time, const TargetTrackingParameters &params) :
		time(time), pose(pose_, pose_), ext(pose_, pose_)
	{
		auto cov = params.filter.getSyntheticCovariance<float>() * (params.filter.sigmaInitState*params.filter.sigmaInitState);
		pose.observedCov = pose.filteredCov = ext.predictedCov = cov.cast<CovStorageScalar>();
	}
};

struct TrackerVirtual
{
	TrackerVirtualConfig config;

	// Current internal state
	OptFrameNum lastValidFrame;
	OptFrameNum mistrustFrames;
	bool alignmentDirty;
	TrackerVirtualError error;

	// Calibrated up vector of each subtracker, manually calibrated
	int collectingUpVectors;
	std::vector<Eigen::Matrix4f> trackerUpAccum;
	std::vector<Eigen::Quaternionf> trackerUpVector;

	// Stored in TrackerRecord, for visualisation
	std::vector<Eigen::Vector3f> relations; // Calibrated offsets of a virtual tracker to subtrackers in world space
	std::vector<VirtualSubtrackerDebug> subtrackers; // Debug information for each subtracker that is currently tracked
};

/* Tracked Object Representations */

struct TrackedTarget;
struct DormantTarget;
struct InertialMarker;
struct OrphanedIMU;

struct TrackedBase
{
	int id;
	std::string label;
	TrackingResult result;	// Read-Write by main pipeline only
	float mistrust = 0.0f;	// Read-Write by main pipeline only

	inline TrackedBase(int id, std::string label) : id(id), label(label), mistrust(0.0f) {} // For MSVC...
};

/**
 * A target with some information to feed the filter
 * Might be currently or recently optically tracked
 * Or might have an IMU associated that updates filter
 */
struct TrackedTarget : public virtual TrackedBase
{
	// Target tracking source
	TrackerTarget target;

	// Optional inertial tracking source
	TrackerInertial inertial;

	// Current filtered state
	TrackerFilter filter;

	// Latest observation
	TrackerObservation obs;

	inline TrackedTarget(DormantTarget &&dormant);

	inline TrackedTarget(DormantTarget &&dormant, Eigen::Isometry3f obsPose,
		TimePoint_t time, FrameNum frame, const TargetTrackingParameters &params);

	inline void PickUpTracking(Eigen::Isometry3f obsPose,
		TimePoint_t time, FrameNum frame, const TargetTrackingParameters &params);

	inline void InterruptTracking();
};

/**
 * A target with no information where it is
 * May have been observed before or not
 * Does not have an (active) IMU
 */
struct DormantTarget : public virtual TrackedBase
{
	// Target tracking source
	TrackerTarget target;

	// TODO: May add information about when it was last seen
	int detectionCycle;

	// Optional inertial tracking source
	// Generally inactive if associated at all, otherwise it should be kept as TrackedTarget with filter
	TrackerInertial inertial;

	inline DormantTarget(TrackedTarget &&tracker);

	DormantTarget(int id, std::string label, TrackerTarget &&target)
		: TrackedBase(id, label), target(std::move(target)), detectionCycle(0), inertial{} {}
};

/**
 * A marker of known size with IMU associated, allowing for consistent identification.
 * 6-DOF by combining 3-DOF absolute optical position and 3-DOF inertial rotation (may drift).
 */
struct InertialMarker : public virtual TrackedBase
{
	// Single Marker tracking source
	TrackerMarker marker;

	// Inertial tracking source
	// Should always be assigned, otherwise hard to reliably identify just based on size
	TrackerInertial inertial;

	// Current filtered state
	TrackerFilter filter;

	// Latest observation
	TrackerObservation obs;

	InertialMarker(int id, std::string label, TrackerMarker marker) :
		TrackedBase(id, label), marker(std::move(marker)), inertial{} {}

	inline void PickUpTracking(Eigen::Vector3f pos,
		TimePoint_t time, FrameNum frame, const TargetTrackingParameters &params);

	inline void InterruptTracking();
};

struct MarkerFilter
{
	using State = flexkalman::pos_marker::State;
	using Model = flexkalman::MarkerDampedConstantVelocityProcessModel;

	// Current state
	State state;
	TimePoint_t time;

	// Information about state
	OptFrameNum firstObsFrame;
	TimePoint_t firstObsTime;
	OptFrameNum lastObsFrame;
	TimePoint_t lastObsTime;

	MarkerFilter(Eigen::Vector3f pos, TimePoint_t time, OptFrameNum frame, const MarkerTrackingParameters &params)
		: state{}, time(time), firstObsFrame(frame), firstObsTime(time), lastObsFrame(frame), lastObsTime(time)
	{
		state.position() = pos.cast<double>();
		state.errorCovariance().diagonal().template segment<3>(0).setConstant(params.filter.stdDevPos*params.filter.stdDevPos * params.filter.sigmaInitState*params.filter.sigmaInitState);
		state.errorCovariance().diagonal().template segment<3>(3).setConstant(params.filter.stdDevPos*params.filter.stdDevPos * params.filter.sigmaInitChange*params.filter.sigmaInitChange);
	}
};

struct TransientMarker
{
	uint32_t id;
	TrackingResult result;
	int uncertain;
	float error2D;
	std::vector<TriSample> samples;
	std::vector<std::pair<FrameNum, int>> initTris;

	// Single Marker tracking source
	TrackerMarker marker;

	// Current filtered state
	MarkerFilter filter;

	inline TransientMarker(Eigen::Vector3f pos, float size, std::vector<TriSample> samples,
		TimePoint_t time, FrameNum frame, const MarkerTrackingParameters &params)
		: id(0), result(TrackingResult::TRACKED_MARKER), marker(size), samples(std::move(samples)), filter(pos, time, frame, params) {}
};

struct VirtualTracker : public virtual TrackedBase
{
	// Virtual tracking source
	TrackerVirtual virt;

	// Current filtered state
	TrackerFilter filter;

	// Latest virtual observation
	TrackerObservation obs;

	inline VirtualTracker(int id, std::string label, TrackerVirtualConfig config)
		: TrackedBase(id, label), virt{std::move(config)} {};
};

const static Eigen::Isometry3f orphanedIMUPose = Eigen::Isometry3f(Eigen::Translation3f(0, 0, 1));

struct OrphanedIMU
{
	TrackerFilter filter;

	// Inertial tracking source
	TrackerInertial inertial;

	// Latest observation
	TrackerObservation obs;

	OrphanedIMU(std::shared_ptr<IMU> &imu, const TargetTrackingParameters &params) :
		filter(orphanedIMUPose, sclock::now(), -1, params),
		inertial(imu, IMUCalib()),
		obs(orphanedIMUPose, sclock::now(), params) {}

	OrphanedIMU(std::shared_ptr<IMU> &&imu, const TargetTrackingParameters &params) :
		filter(orphanedIMUPose, sclock::now(), -1, params),
		inertial(std::move(imu), IMUCalib()),
		obs(orphanedIMUPose, sclock::now(), params) {}
};


/* Functions */

TrackingResult simulateTrackTarget(TrackerFilter &filter, TrackerTarget &target, TrackerObservation &obs,
	const std::vector<CameraCalib> &calibs, const std::vector<std::vector<Eigen::Vector2f> const *> &points2D,
	const TrackerRecord &record, TimePoint_t time, FrameNum frame, const TargetTrackingParameters &params);

TrackingResult trackTarget(TrackerFilter &filter, TrackerTarget &target, TrackerObservation &obs, TargetMatch2D &match2D,
	std::vector<std::vector<int>> &conflictedMatches2D,
	const std::vector<CameraCalib> &calibs,
	const std::vector<std::vector<Eigen::Vector2f> const *> &points2D,
	const std::vector<std::vector<BlobProperty> const *> &properties,
	const std::vector<std::vector<int>> &relevantPoints2D,
	TimePoint_t time, FrameNum frame, int cameraCount, const TargetTrackingParameters &params);

void trackMarker(std::list<TransientMarker> &markers,
	std::vector<std::vector<int>> &matches2D,
	std::vector<std::vector<int>> &conflictedMatches2D,
	std::vector<MarkerSearchRecord> &markerSearch,
	const std::vector<CameraCalib> &calibs,
	const std::vector<std::vector<Eigen::Vector2f> const *> &points2D,
	const std::vector<std::vector<BlobProperty> const *> &properties,
	const std::vector<std::vector<int>> &relevantPoints2D,
	TimePoint_t time, FrameNum frame, int cameraCount, const MarkerTrackingParameters &params);

void adoptTransientMarkers(
	std::list<TransientMarker> &transientMarkers,
	const std::vector<int> &remainingPoints3D,
	const std::vector<TriangulatedPoint> &triangulations,
	const std::vector<TriangulatedPoint> &preTriangulations,
	const std::shared_ptr<FrameRecord> &frame, const std::shared_ptr<FrameRecord> &preFrame,
	const std::vector<CameraCalib> &calibs, const MarkerTrackingParameters &params);

TrackingResult trackIMUMarker(TrackerFilter &filter, TrackerMarker &marker, TrackerObservation &obs,
	const std::vector<Eigen::Vector3f> &points3D, const std::vector<int> &triIndices, int *bestPoint,
	TimePoint_t time, float sigma);

TrackingResult processVirtualTracker(TrackerFilter &filter, TrackerVirtual &virt, TrackerObservation &obs,
	std::vector<TrackerFilter*> &subtrackers, TimePoint_t time, FrameNum frame, const VirtualTrackingParameters &params);

int integrateIMUUntil(const TrackerInertial &inertial, IMUIntegration &integration, TimePoint_t time, bool noInterpolation);
IMUIntegration integrateIMUTimeSpan(const TrackerInertial &inertial, TimePoint_t A, TimePoint_t B);
bool integrateIMU(TrackerFilter &filter, TrackerInertial &inertial, TrackerObservation &obs,
	TimePoint_t time, const TargetTrackingParameters &params);
void postCorrectIMU(TrackedBase &tracker, TrackerFilter &filter, TrackerInertial &inertial, TrackerObservation &obs,
	TimePoint_t time, const TargetTrackingParameters &params);
void interruptIMU(TrackerInertial &inertial);
void resetIMU(TrackerInertial &inertial);


/* Methods */

inline TrackedTarget::TrackedTarget(DormantTarget &&dormant) :
	TrackedBase(dormant.id, dormant.label), target(std::move(dormant.target)), inertial(std::move(dormant.inertial)) {}

inline TrackedTarget::TrackedTarget(DormantTarget &&dormant, Eigen::Isometry3f obsPose,
	TimePoint_t time, FrameNum frame, const TargetTrackingParameters &params) :
	TrackedBase(dormant.id, dormant.label), target(std::move(dormant.target)), inertial(std::move(dormant.inertial))
{
	PickUpTracking(obsPose, time, frame, params);
}

inline void TrackedTarget::PickUpTracking(Eigen::Isometry3f obsPose,
	TimePoint_t time, FrameNum frame, const TargetTrackingParameters &params)
{
	filter = TrackerFilter(obsPose, time, frame, params);
	obs = TrackerObservation(obsPose, time, params);
	if (inertial)
		postCorrectIMU(*this, filter, inertial, obs, time, params);
}

inline void TrackedTarget::InterruptTracking()
{
	// TODO: Add seeded re-detection for targets with inertial units (1/3)
	// This will be called with the intention to interrupt optical tracking
	// with subsequent re-detection efforts based on inertial data 
	interruptIMU(inertial);
}

inline DormantTarget::DormantTarget(TrackedTarget &&tracker) :
	TrackedBase(tracker.id, tracker.label), target(std::move(tracker.target)), detectionCycle(0), inertial(std::move(tracker.inertial))
{
	resetIMU(inertial);
}

inline void InertialMarker::PickUpTracking(Eigen::Vector3f pos,
	TimePoint_t time, FrameNum frame, const TargetTrackingParameters &params)
{
	Eigen::Isometry3f obsPose;
	obsPose.translation() = pos;
	obsPose.linear() = inertial.fusion.quat.toRotationMatrix().cast<float>();
	filter = TrackerFilter(obsPose, time, frame, params);
	obs = TrackerObservation(obsPose, time, params);
}

inline void InertialMarker::InterruptTracking()
{
	// TODO: Now in search for marker of given size following same pattern as IMU accelerometer
}

#endif // TRACKING_3D_H