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
#include "util/stats.hpp"


/* Tracker Components */

enum IMUCalibrationPhase
{
	IMU_CALIB_UNKNOWN = 0,
	// Internal calibration
	// TODO: Proper bias calibration for raw samples
	// External calibration
	IMU_CALIB_EXT_GRAVITY = 1,
	IMU_CALIB_EXT_ALIGNMENT = 2,
	IMU_CALIB_EXT_ORIENTATION = IMU_CALIB_EXT_GRAVITY | IMU_CALIB_EXT_ALIGNMENT,
	IMU_CALIB_EXT_OFFSET = 4,
	IMU_CALIB_DONE = 8
};

struct TrackerInertialCalibration
{
	struct AccelAlignSample
	{
		Eigen::Vector3d optical = Eigen::Vector3d::Zero();
		Eigen::Vector3d inertial = Eigen::Vector3d::Zero();
	};
	struct GyroAlignSample
	{
		Eigen::Quaterniond quatStart, quatEnd;
		std::vector<std::pair<TimePoint_t,Eigen::Vector3d>> gyroSamples;
	};
	struct FusedAlignSample
	{
		Eigen::Quaterniond reference;
		Eigen::Quaterniond observed;
		Eigen::Quaterniond quatAlt1;
		Eigen::Quaterniond quatAlt2;
		Eigen::Quaterniond dQuat;
	};

	IMUCalibrationPhase phase = IMU_CALIB_UNKNOWN;
	// Data
	TimePoint_t lastTime;
	struct
	{
		std::vector<AccelAlignSample> samples;
		AccelAlignSample current;
		int numCurrent = 0;
		bool sampling = false;
	} accel = {};
	struct
	{
		std::vector<GyroAlignSample> samples;
		GyroAlignSample current;
		bool sampling = false;
		IMUSampleRaw opticalInterpolated;
		bool aborted = false;
	} gyro = {};
	struct
	{
		std::vector<FusedAlignSample> samples;
		FusedAlignSample current;
		bool sampling = true;
	} fused = {};
	Eigen::Matrix3d mat; // quat * conversion
};

struct TrackerInertialFusion
{
	TimePoint_t time;
	Eigen::Quaterniond integrated = Eigen::Quaterniond::Identity();
	Eigen::Quaterniond quat = Eigen::Quaterniond::Identity();
	int corrections = 0;
	TimePoint_t lastIntegration;
	StatFloatingf sampleInterval;

	Eigen::Vector3d imuVelocity = Eigen::Vector3d::Zero(); // Positional velocity of IMU (due to tracker positional velocity AND rotation)
	Eigen::Vector3d angularVelocity; // Angular velocity of tracker rotation
	Eigen::Vector3d tangentialVelocity; // Positional velocity of IMU relative to tracker due to rotation
	Eigen::Vector3d positionalVelocity; // Positional velocity of tracker
	Eigen::Vector3d accel, accelLocal, accelRaw;
	Eigen::Vector3d gravityDir;

	/**
	* Interpolated samples at the current time in case they're needed for prediction/calibration
	* E.g. if all IMU samples before an optical measurement are integrated, but a newer one does exist
	* this is interpolated between them at the time of optical measurement to be used for better prediction
	*/
	struct {
		IMUSampleFused fused;
		IMUSampleRaw raw;
	} interpolatedSample;
};

#endif // TRACKING_INERTIAL_H