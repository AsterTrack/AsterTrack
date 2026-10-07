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

#include "util/util.hpp" // TimePoint_t


/* Tracker Components */

enum IMUCalibrationPhase
{
	IMU_CALIB_UNKNOWN = 0,
	IMU_CALIB_ALIGNMENT = 1,
	IMU_CALIB_OPTIMISATION = 2,
	IMU_CALIB_DONE = 4
};

struct TrackerInertialCalibration
{
	IMUCalibrationPhase phase = IMU_CALIB_UNKNOWN;

	bool samplingAlignment = false;
	struct IntegratedFrameSpan
	{
		Eigen::Quaterniond quatBegin, quatEnd;
		IMUIntegration_t<double> integration;
	};
	std::vector<IntegratedFrameSpan> samples;
	IntegratedFrameSpan current;
};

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

#endif // TRACKING_INERTIAL_H