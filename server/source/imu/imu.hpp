/**
AsterTrack Optical Tracking System
Copyright (C)  2026 Seneral <seneral@seneral.dev> and contributors

This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#ifndef IMU_H
#define IMU_H

#include "util/util.hpp"
#include "util/eigendef.hpp"
#include "util/blocked_vector.hpp"

enum IMUDriver : uint32_t;

struct IMUSampleFused
{
	TimePoint_t timestamp;
	Eigen::Quaternionf quat;
	Eigen::Vector3f accel;
};

struct IMUSampleRaw
{
	TimePoint_t timestamp;
	Eigen::Vector3f gyro;
	Eigen::Vector3f accel;
	Eigen::Vector3f mag;
};

bool inline operator<(const IMUSampleFused& imu, const TimePoint_t& ts) { return imu.timestamp < ts; }
bool inline operator<(const TimePoint_t& ts, const IMUSampleFused& imu) { return ts < imu.timestamp; }
bool inline operator<(const IMUSampleRaw& imu, const TimePoint_t& ts) { return imu.timestamp < ts; }
bool inline operator<(const TimePoint_t& ts, const IMUSampleRaw& imu) { return ts < imu.timestamp; }

/**
 * Identification of an IMU across sessions
 * If required by the driver, it should also be sufficient for accessing the IMU
 * As such, serial numbers or paths are preferrable over hashes
 */
struct IMUIdent
{
	IMUDriver driver;
	std::string string;

	std::string &serial() { return string; }
	std::string &path() { return string; }

	bool operator==(const IMUIdent &other) const
	{
		return driver == other.driver && string.compare(other.string) == 0;
	}

	operator bool() const { return driver != 0; }
};

/**
 * (Local) Integration of IMU samples within a given time period 
 */

template<typename Scalar>
struct IMUIntegration_t
{
	TimePoint_t timeBegin, timeEnd;
	std::size_t sampleBegin = 0, sampleEnd = 0;

	Eigen::Quaternion<Scalar> dQuat = Eigen::Quaternion<Scalar>::Identity();
	Vector3<Scalar> dVel = Vector3<Scalar>::Zero();
	Vector3<Scalar> dPos = Vector3<Scalar>::Zero();
};
typedef IMUIntegration_t<CVScalar> IMUIntegration;

/**
 * Calibration / Specification of IMU intrinsics 
 */
template<typename Scalar>
struct IMUIntrinsics_t
{
	Vector3<Scalar> accelBias = Vector3<Scalar>::Zero();
	Vector3<Scalar> gyroBias = Vector3<Scalar>::Zero();
	Vector3<Scalar> accelScale = Vector3<Scalar>::Ones();

	template<typename T>
	operator IMUIntrinsics_t<T>() const
	{ // Conversion
		IMUIntrinsics_t<T> other;
		other.accelBias = accelBias.template cast<T>();
		other.gyroBias = gyroBias.template cast<T>();
		other.accelScale = accelScale.template cast<T>();
		return other;
	}
};
typedef IMUIntrinsics_t<CVScalar> IMUIntrinsics;

/**
 * Spacial calibration of IMU to tracker
 */
template<typename Scalar>
struct IMUCalib_t
{
	// Time offset of each sensor sample
	Scalar timestampOffsetUS;

	// Conversion of coordinate axes from source to ours (e.g. to change handedness)
	Eigen::Matrix<int8_t,3,3> conversion;

	// IMU sensor intrinsics (biases, scale, error density)
	IMUIntrinsics_t<Scalar> intrinsics;

	// Offset from IMU to tracker (extrinsics)
	Eigen::Quaternion<Scalar> orientation;
	Vector3<Scalar> offset;

	IMUCalib_t() : timestampOffsetUS(0), intrinsics() { conversion.setIdentity(); orientation.coeffs().setConstant((Scalar)NAN); offset.setConstant((Scalar)NAN); }

	template<typename T>
	operator IMUCalib_t<T>() const
	{ // Conversion
		IMUCalib_t<T> other;
		other.timestampOffsetUS = (T)timestampOffsetUS;
		other.conversion = conversion;
		other.intrinsics = (IMUIntrinsics_t<T>)intrinsics;
		other.orientation = orientation.template cast<T>();
		other.offset = offset.template cast<T>();
		return other;
	}
};
typedef IMUCalib_t<CVScalar> IMUCalib;

typedef BlockedQueue<IMUSampleFused, 16384> IMUSamplesContainerFused;
typedef BlockedQueue<IMUSampleRaw, 16384> IMUSamplesContainerRaw;
typedef IMUSamplesContainerFused::View<true> IMUSamplesFused;
typedef IMUSamplesContainerRaw::View<true> IMUSamplesRaw;

/**
 * An abstract, hardware-agnostic IMU as used by the pipeline subsystem
 */
class IMU
{
public:
	IMUIdent id;

	// Following is specific to the current session only:
	int index; // Index in pipeline subsystem, does not change during session
	bool hasMag;
	bool isFused;

	// Samples queue used depends on isFused
	IMUSamplesContainerFused samplesFused;
	IMUSamplesContainerRaw samplesRaw;

	IMU() : id(), index(-1) {}

	IMU(IMUIdent id, bool hasMag, bool isFused) :
		id(std::move(id)), index(-1), hasMag(hasMag), isFused(isFused) {}

	virtual ~IMU() = default;
};

/**
 * An IMU record as used by the pipeline subsystem
 */
class IMURecord : public IMU
{
public:
	~IMURecord() = default;

	IMURecord() : IMU() {}
	IMURecord(const IMU &other) :
		IMU(other.id, other.hasMag, other.isFused) {}
};

#endif // IMU_H