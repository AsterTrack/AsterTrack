/*
 * Author: Seneral <seneral@seneral.dev>
 *
 * Several parts are copied or heavily inspired from the monado constellation tracking code:
 *
 * Copyright 2026, Beyley Cardellio
 * SPDX-License-Identifier: BSL-1.0
 *
 * Author: Beyley Cardellio <ep1cm1n10n123@gmail.com>
 */

#include "imu/imu.hpp" // IMUIntegration, IMUIntrinsics


template<typename Derived>
static Eigen::Quaternion<typename Derived::Scalar> quat_exp_so3(const Eigen::MatrixBase<Derived> &vector)
{
	using Scalar = typename Derived::Scalar;
	Scalar angle = vector.norm(); // In rad/s
	if (angle < Eigen::NumTraits<Scalar>::epsilon()*(Scalar)10) return Eigen::Quaternion<Scalar>::Identity();
	return Eigen::Quaternion<Scalar>(Eigen::AngleAxis<Scalar>(angle, vector / angle));
}

template<typename Scalar>
static Eigen::Vector<Scalar,3> quat_ln_so3(const Eigen::Quaternion<Scalar> &quat)
{
	Eigen::AngleAxis<Scalar> aa(quat);
	return aa.angle() * aa.axis();
}

template<typename T, typename IMUSample>
static void integrateIMUSample(IMUIntegration_t<T> &integration, const IMUCalib_t<T> &calib, const IMUSample &sample, const IMUSample &lastSample, T dt);

template<typename T> void integrateIMUSample(IMUIntegration_t<T> &integration, const IMUCalib_t<T> &calib, const IMUSampleFused &sample, const IMUSampleFused &lastSample, T dt)
{
	auto &intrinsics = calib.intrinsics;

	// Apply the bias and scale to the accelerometer and gyroscope readings
	Vector3<T> curAccel = sample.accel.cast<T>();
	Vector3<T> curAngular = Vector3<T>::Zero();
	if (lastSample.timestamp < sample.timestamp)
	{ // May be the same if no last sample existed in due time
		T dSample = (T)dtS(lastSample.timestamp, sample.timestamp);
		curAngular = quat_ln_so3(lastSample.quat.conjugate() * sample.quat).cast<T>() / dSample;
	}

	// Remove acceleration due to centrifugal force around optical center
	curAccel = curAccel - curAngular.cross(curAngular.cross(calib.offset));

	// Rotate accel from IMU frame into starting frame
	Vector3<T> startAccel = integration.dQuat * curAccel;

	// Integrate accelerometer in starting frame into position and velocity
	integration.dPos += integration.dVel * dt + 0.5 * startAccel * dt * dt;
	integration.dVel += startAccel * dt;

	// Integrate angular velocity into the delta rotation
	integration.dQuat *= quat_exp_so3(curAngular * dt);
}

template<typename T> void integrateIMUSample(IMUIntegration_t<T> &integration, const IMUCalib_t<T> &calib, const IMUSampleRaw &sample, const IMUSampleRaw &lastSample, T dt)
{
	auto &intrinsics = calib.intrinsics;

	// Apply the bias and scale to the accelerometer and gyroscope readings
	Vector3<T> curAccel = (sample.accel.cast<T>() - intrinsics.accelBias).cwiseProduct(intrinsics.accelScale);
	Vector3<T> curGyro = sample.gyro.cast<T>() - intrinsics.gyroBias;

	// Remove acceleration due to centrifugal force around optical center
	curAccel = curAccel - curGyro.cross(curGyro.cross(calib.offset));

	// Rotate accel from IMU frame into starting frame
	Vector3<T> startAccel = integration.dQuat * curAccel;

	// Integrate accelerometer in starting frame into position and velocity
	integration.dPos += integration.dVel * dt + 0.5 * startAccel * dt * dt;
	integration.dVel += startAccel * dt;

	// Integrate gyro into the delta rotation
	integration.dQuat *= quat_exp_so3(curGyro * dt);
}
