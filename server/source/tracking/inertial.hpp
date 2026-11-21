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

#ifndef TRACKING_INERTIAL_H
#define TRACKING_INERTIAL_H

#include "imu/imu.hpp"
#include "calib/obs_data.hpp"

#include "util/synchronised.hpp"
#include "util/util.hpp" // TimePoint_t


/* Tracker Components */

enum IMUCalibrationEvent
{
	IMU_CALIB_NO_ACTION = 0,
	IMU_CALIB_INITIALISED,
	IMU_CALIB_ALIGN_IMU,
	IMU_CALIB_ADDED_OBS,
	IMU_CALIB_START_OPT
};

enum IMUCalibrationPhase
{
	IMU_CALIB_UNKNOWN = 0,
	IMU_CALIB_ALIGNMENT = 1,
	IMU_CALIB_INITIAL = 2,
	IMU_CALIB_OPTIMISATION = 4,
	IMU_CALIB_DONE = 8
};

struct InertialOptimisationStatus
{
	int numSteps = 0;
	std::stop_source stop;
	ObsData data;
};

struct TrackerInertialCalibration
{
	IMUCalibrationPhase phase;
	int trackerID;
	std::shared_ptr<IMU> imu;
	IMUCalib calib;
	bool newValidCalib;
	bool autoCalib;

	bool samplingAlignment;
	struct IntegratedFrameSpan
	{
		Eigen::Quaterniond quatBegin, quatEnd;
		IMUIntegration_t<double> integration;
	};
	std::vector<IntegratedFrameSpan> samples;
	IntegratedFrameSpan current;

	bool samplingOptimisation;
	ObsTarget obsTarget;
	std::shared_ptr<InertialOptimisationStatus> optimisation;

	TrackerInertialCalibration(int trackerID, const std::shared_ptr<IMU> &imu, const IMUCalib &calib)
		: phase(IMU_CALIB_UNKNOWN), trackerID(trackerID), imu(imu), calib(calib),
		 newValidCalib(false), autoCalib(true), samplingAlignment(false), samplingOptimisation(false),
		 obsTarget() {}
};

using TrackerInertialCalibRef = std::shared_ptr<Synchronised<TrackerInertialCalibration>>;

struct TrackerInertialFusion
{
	TimePoint_t lastIntegration;

	TimePoint_t time;
	Eigen::Quaterniond quat = Eigen::Quaterniond::Identity();
	int corrections = 0;

	Eigen::Vector3d gravityDir;
};


/* Functions */

int integrateIMUUntil(const IMU &imu, const IMUCalib &calib, IMUIntegration &integration, TimePoint_t time, bool noInterpolation);
IMUIntegration integrateIMUTimeSpan(const IMU &imu, const IMUCalib &calib, TimePoint_t A, TimePoint_t B);

struct PipelineState;
struct InertialCalibrationParameters;
void handleInertialCalibration(PipelineState &pipeline, TrackerInertialCalibRef &calibRef, IMUCalibrationEvent event, const InertialCalibrationParameters &params);

#endif // TRACKING_INERTIAL_H