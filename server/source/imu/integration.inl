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

template<typename T>
struct Motion
{
	Vector3<T> pos;
	Eigen::Quaternion<T> quat;
	Vector3<T> vel;
};

/**
 * This is the forward implementation, using the inertial integration to predict a new optical observation
 * Provided for illustration only
 */
template<typename T>
void calculateIMUResidualsForward(const IMUIntegration_t<T> &integration, const IMUCalib_t<T> &calib, const Motion<T> &prior, const Motion<T> &after, T dt, const Vector3<T> &gravity, Eigen::Map<Eigen::Vector<T,9>> residuals)
{
	auto opticalDQuat(prior.quat.conjugate() * after.quat);
	auto opticalDPos(after.pos - prior.pos);
	auto opticalDVel(after.vel - prior.vel);

	// Convert and apply calibration onto integration
	auto conv = calib.conversion.template cast<T>();
	Eigen::Quaternion<T> inertialDQuat(conv * integration.dQuat.matrix());
	inertialDQuat = (calib.orientation * inertialDQuat * calib.orientation.conjugate());
	Vector3<T> inertialDPos = calib.orientation * (conv * integration.dPos);
	Vector3<T> inertialDVel = calib.orientation * (conv * integration.dVel);

	// NOTE: Offset was already accounted for in accelerometer integration

	// Rebase onto starting rotation
	inertialDPos = prior.quat * inertialDPos;
	inertialDVel = prior.quat * inertialDVel;
	// Remove influence of gravity
	inertialDPos = inertialDPos - 0.5 * gravity * dt * dt;
	inertialDVel = inertialDVel - gravity * dt;
	// Apply prior velocity
	inertialDPos = inertialDPos + prior.vel * dt;

	// Calculate error from difference of inertial and optical deltas
	Eigen::Quaternion<T> diffQuat = inertialDQuat.conjugate() * opticalDQuat;
	if (diffQuat.w() < 0) diffQuat.coeffs() *= (T)-1;
	residuals.template segment<3>(0) = quat_ln_so3(diffQuat);
	residuals.template segment<3>(3) = inertialDPos - opticalDPos;
	residuals.template segment<3>(6) = inertialDVel - opticalDVel;
}

/**
 * This is the backward implementation, using the optical observations to predict the inertial integration
 * Used because it is easier to propagate the IMU sensor noise to the residual variance used for whitening
 */
template<typename T>
void calculateIMUResiduals(const IMUIntegration_t<T> &integration, const IMUCalib_t<T> &calib, const Motion<T> &prior, const Motion<T> &after, T dt, const Vector3<T> &gravity, Eigen::Map<Eigen::Vector<T,9>> residuals)
{
	Eigen::Quaternion<T> predictedDQuat(prior.quat.conjugate() * after.quat);
	Vector3<T> predictedDPos(after.pos - prior.pos);
	Vector3<T> predictedDVel(after.vel - prior.vel);

	// Substract prior velocity
	predictedDPos = predictedDPos - prior.vel * dt;
	// Add expected influence of gravity
	predictedDVel = predictedDVel + gravity * dt;
	predictedDPos = predictedDPos + 0.5 * gravity * dt * dt;
	// Rebase onto starting rotation
	predictedDVel = (prior.quat.conjugate() * predictedDVel);
	predictedDPos = (prior.quat.conjugate() * predictedDPos);

	// Convert and apply calibration onto prediction
	auto convInv = calib.conversion.template cast<T>().transpose();
	predictedDVel = convInv * (calib.orientation.conjugate() * predictedDVel);
	predictedDPos = convInv * (calib.orientation.conjugate() * predictedDPos);
	predictedDQuat = (calib.orientation.conjugate() * predictedDQuat * calib.orientation);
	predictedDQuat = Eigen::Quaternion<T>(convInv * predictedDQuat.matrix());

	// NOTE: Offset was already accounted for in accelerometer integration

	// Calculate error from difference of inertial and predicted deltas
	Eigen::Quaternion<T> diffQuat = integration.dQuat * predictedDQuat.conjugate();
	if (diffQuat.w() < 0) diffQuat.coeffs() *= (T)-1;
	residuals.template segment<3>(0) = quat_ln_so3(diffQuat);
	residuals.template segment<3>(3) = integration.dPos - predictedDPos;
	residuals.template segment<3>(6) = integration.dVel - predictedDVel;
}