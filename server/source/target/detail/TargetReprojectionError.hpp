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

#ifndef TARGET_REPROJECTION_ERROR_H
#define TARGET_REPROJECTION_ERROR_H

//#define OPT_AUTODIFF
#include "calib/detail/differentiation.hpp"
#include "target/detail/covariance.hpp"

#include "util/eigenutil.hpp" // MRP2Quat, DecodeAARot, etc.

#include "flexkalman/EigenQuatExponentialMap.h" // quat_exp, quat_ln

#include <cassert>

enum TgtOptOptions {
	OptTgtNone = 0,
	OptOutliers = 1,
	OptCorrectivePose = 2,
	OptRotationMRP = 4,
	OptUndistorted = 8,
	OptReferencePose = 16,
};

template<typename Scalar = float, int Options = OptTgtNone>
struct TargetReprojectionError
{
	enum
	{
		InputsAtCompileTime = Eigen::Dynamic, // 6 but no fixed-size support
		ValuesAtCompileTime = Eigen::Dynamic
	};
	typedef Eigen::Matrix<Scalar, InputsAtCompileTime, 1> InputType;
	typedef Eigen::Matrix<Scalar, ValuesAtCompileTime, 1> ValueType;
	typedef Eigen::Matrix<Scalar, ValuesAtCompileTime, InputsAtCompileTime> JacobianType;

	std::vector<int> m_cams;
	std::vector<CameraCalib_t<Scalar>> m_calibs;
	std::vector<Projective3<Scalar>> m_mvps;
	struct PointSample
	{
		int camera;
		Vector3<Scalar> marker;
		Vector2<Scalar> obs;
		float value;
		float variance;
	};
	std::vector<PointSample> m_observedPoints;
	std::vector<bool> m_outlierMap;
	Scalar m_jacobianEpsilon = std::sqrt(Eigen::NumTraits<Scalar>::epsilon())*10;
	Eigen::Matrix<Scalar,6,1> refPose;
	Scalar refInfluence = 1.0f;

	template<typename LoadScalar = Scalar>
	TargetReprojectionError(const std::vector<CameraCalib_t<LoadScalar>> &calibs)
	{
		int maxCameraIndex = 0;
		for (const auto &calib : calibs)
		{
			assert(calib.valid());
			if (calib.index > maxCameraIndex)
				maxCameraIndex = calib.index;
		}
		m_cams.reserve(calibs.size());
		m_calibs.resize(maxCameraIndex+1);
		m_mvps.resize(maxCameraIndex+1);
		for (const auto &calib : calibs)
		{
			m_calibs[calib.index] = (CameraCalib_t<Scalar>)calib; // Converting Scalar here
			m_mvps[calib.index] = m_calibs[calib.index].camera;
			m_cams.push_back(calib.index);
		}
	}

	template<typename DiffScalar = Scalar>
	VectorX<DiffScalar> encodePose(const Isometry3<DiffScalar> &pose) const
	{
		if constexpr (Options&OptRotationMRP)
			return EncodeMRPPose<DiffScalar>(pose);
		else
			return EncodeAAPose<DiffScalar>(pose);
	}

	template<typename DiffScalar = Scalar, typename Derived>
	Isometry3<DiffScalar> decodePose(const Eigen::MatrixBase<Derived> &poseVec) const
	{
		if constexpr (Options&OptRotationMRP)
			return DecodeMRPPose<DiffScalar>(poseVec);
		else
			return DecodeAAPose<DiffScalar>(poseVec);
	}

	void setReferencePose(const Isometry3<Scalar> &pose, Scalar influence = 1.0f)
	{
		static_assert(Options&OptReferencePose);
		refPose = encodePose(pose);
		refInfluence = influence;
	}

	void setStartingPose(const Isometry3<Scalar> &pose)
	{
		if constexpr (Options&OptReferencePose)
			assert(!refPose.matrix().hasNaN());
		if constexpr (Options&OptCorrectivePose)
		{
			for (int c = 0; c < m_cams.size(); c++)
			{
				int index = m_cams[c];
				m_mvps[index] = m_calibs[index].camera * pose;
			}
			if constexpr (Options&OptReferencePose)
				refPose = refPose * pose.inverse();
		}
	}

#ifdef TARGET_TRACKING_2D_H
	void setData(const std::vector<std::vector<Eigen::Vector2f> const *> &points2D,
		const TargetMatch2D &match, const TargetCalibration3D &calib)
	{
		static_assert(Options&OptUndistorted);
		m_observedPoints.clear();
		m_observedPoints.reserve(match.error.samples);
		for (int c = 0; c < m_cams.size(); c++)
		{ // Only regard cameras for which we got the calibration
			int index = m_cams[c];
			// Though points2D should be empty anyways if we didn't get a calibration
			for (auto &pts : match.points2D[index])
				m_observedPoints.push_back({ index,
					calib.markers[pts.first].pos.template cast<Scalar>(),
					points2D[c]->at(pts.second).template cast<Scalar>(), // Already undistorted
					1.0f, 0.0f, // For unweighted uses only
				});
		}
		setStartingPose(match.pose.template cast<Scalar>());
	}

	void setData(const std::vector<std::vector<Eigen::Vector2f> const *> &points2D,
		const std::vector<std::vector<BlobProperty> const *> &properties,
		const TargetMatch2D &match, const TargetCalibration3D &calib)
	{
		static_assert(Options&OptUndistorted);
		m_observedPoints.clear();
		m_observedPoints.reserve(match.error.samples);
		for (int c = 0; c < m_cams.size(); c++)
		{ // Only regard cameras for which we got the calibration
			int index = m_cams[c];
			// Though points2D should be empty anyways if we didn't get a calibration
			for (auto &pts : match.points2D[index])
			{
				auto &prop = properties[c]->at(pts.second);
				m_observedPoints.push_back({ index,
					calib.markers[pts.first].pos.template cast<Scalar>(),
					points2D[c]->at(pts.second).template cast<Scalar>(), // Already undistorted
					prop.value, // Relative weight for optimisation
					prop.size * (1-prop.circularity), // Additional variance for kalman filter
				});
			}
		}
		setStartingPose(match.pose.template cast<Scalar>());
	}
#endif

#ifdef OBS_DATA_H
	template<typename LoadScalar = float>
	void setData(const std::vector<Vector3<LoadScalar>> &points3D, const ObsTarget &target, int f)
	{
		static_assert(!(Options&OptUndistorted));
		const ObsTargetFrame &frame = target.frames[f];
		m_observedPoints.clear();
		m_observedPoints.reserve(frame.samples.size());
		for (const ObsTargetSample &sample : frame.samples)
		{ // Assumes we previously got the calibrations for all relevant cameras
			int m = target.markerMap.at(sample.marker);
			m_observedPoints.push_back({ sample.camera,
				points3D[m].template cast<Scalar>(),
				sample.point.template cast<Scalar>(),  // Not yet undistorted
				sample.value, // Relative weight for optimisation
				0.0f, // Variance not used in optimisation
			});
		}
		setStartingPose(frame.pose.template cast<Scalar>());
	}
#endif

	/*
	 * For Optimisation
	 */

	template<typename DiffScalar = Scalar>
	inline DiffScalar calculateSampleError(const Isometry3<DiffScalar> &pose, int p, bool weighted) const
	{
		auto &pt = m_observedPoints[p];
		Vector3<DiffScalar> tgtPt = pt.marker.template cast<DiffScalar>();
		Vector2<DiffScalar> proj = projectPoint2D(m_mvps[pt.camera], pose * tgtPt);
		Vector2<DiffScalar> measurement = pt.obs.template cast<DiffScalar>();
		if constexpr (!(Options&OptUndistorted))
			measurement = undistortPoint(m_calibs[pt.camera], measurement);
		return (proj - measurement).norm() * m_calibs[pt.camera].resFactor * (weighted? pt.value : 1.0);
		// TODO: Switch to squaredNorm to save on many sqrts in tracking
		// Previous attempts resulted in optimisation that couldn't optimise (did not abort early, just no progress)
	}

	template<typename DiffScalar = Scalar>
	inline void calculateSampleErrors(const Isometry3<DiffScalar> &pose, VectorX<DiffScalar> &errors, bool weighted) const
	{
		assert(errors.size() >= m_observedPoints.size());
		for (int p = 0; p < m_observedPoints.size(); p++)
		{
			if ((Options&OptOutliers) && m_outlierMap.at(p))
				errors(p) = 0;
			else
			 	errors(p) = calculateSampleError(pose, p, weighted);
		}
	}

	template<typename DiffScalar = Scalar>
	int operator()(const VectorX<DiffScalar> &poseVec, VectorX<DiffScalar> &errors) const
	{
		Isometry3<DiffScalar> pose = decodePose<DiffScalar>(poseVec);

		calculateSampleErrors(pose, errors, true);

		if constexpr (Options&OptReferencePose)
		{
			errors.template tail<6>() = refInfluence * (poseVec-refPose).array().square();
		}

		return 0;
	}

	template<typename DiffScalar = Scalar>
	int df(const VectorX<DiffScalar> &poseVec, JacobianType &jacobian) const
	{
		return NumericDiffJacobian<DiffScalar>([this](const VectorX<DiffScalar> &poseVec, VectorX<DiffScalar> &errors)
		{
			return operator()(poseVec, errors);
		}, poseVec, jacobian, m_jacobianEpsilon);
		// return <0 : abort, =0 : success, >0 : num function evaluation
	}

	/*
	 * Filter Covariance
	 */

	template<typename DiffScalar = Scalar>
	Eigen::Matrix<DiffScalar,6,6> covarianceEXP(const Isometry3<DiffScalar> &pose, const NumericCovarianceParameters &params,
		std::vector<std::pair<Eigen::Vector<DiffScalar, 6>, DiffScalar>> &hessianSamples) const
	{
		Eigen::Vector<DiffScalar,6> poseVec = Eigen::Vector<DiffScalar,6>::Zero();
		poseVec.template head<3>() = pose.translation();
		if (!params.relineariseRotation)
			poseVec.template tail<3>() = flexkalman::util::quat_ln(Eigen::Quaternion<DiffScalar>(pose.rotation()));
		auto decodePose = [&](const Eigen::Vector<DiffScalar,6> &poseVec)
		{
			Isometry3<DiffScalar> diffPose;
			diffPose.translation() = poseVec.template head<3>();
			diffPose.linear() = flexkalman::util::quat_exp(poseVec.template tail<3>()).toRotationMatrix();
			if (params.relineariseRotation) diffPose.linear() = diffPose.linear() * pose.rotation();
			return diffPose;
		};

		Eigen::Matrix<DiffScalar,6,6> hessian;
		if (params.hessianEstimator == 0)
		{ // Sampled Hessian -> Covariance
			if (params.sampleGenerator == 0)
				GenerateSamplesRandom(params, hessianSamples);
			else if (params.sampleGenerator == 1)
				GenerateSamplesUniform(params, hessianSamples);

			if (params.sampleRemapGaussian)
				RedistributeSamplesGaussian(params, hessianSamples);

			if (params.sampleRedistributor == 0)
				RedistributeSamplesScale(params, hessianSamples);
			else if (params.sampleRedistributor == 1)
				RedistributeSamplesSphere(params, hessianSamples);
			else if (params.sampleRedistributor == 2)
				RedistributeSamplesShell(params, hessianSamples);

			VectorX<DiffScalar> errors(m_observedPoints.size());
			SampleErrorFunctor<DiffScalar, 6>([&](const Eigen::Vector<DiffScalar,6> &poseVec)
			{
				calculateSampleErrors<DiffScalar>(decodePose(poseVec), errors, false);
				return params.sumObsError? errors.sum() : errors.mean();
			}, poseVec, hessianSamples);

			hessian = fitHessianToSamples<DiffScalar>(hessianSamples);
		}
		else if (params.hessianEstimator == 1)
		{ // Numeric Hessian -> Covariance
			Eigen::Vector<DiffScalar,6> epsJac = params.getPosRotVec<DiffScalar>(params.epsJacPos, params.epsJacRot);
			Eigen::Vector<DiffScalar,6> epsHess = params.getPosRotVec<DiffScalar>(params.epsHessPos, params.epsHessRot);

			VectorX<DiffScalar> errors(m_observedPoints.size());
			NumericDiffHessian<DiffScalar, NumericDiffCentral>([&](const Eigen::Vector<DiffScalar,6> &poseVec)
			{
				calculateSampleErrors<DiffScalar>(decodePose(poseVec), errors, false);
				return params.sumObsError? errors.sum() : errors.mean();
			}, poseVec, hessian, epsHess, epsJac);
		}
		else if (params.hessianEstimator == 2)
		{ // Numeric Jacobian -> Hessian Estimate -> Covariance
			Eigen::Vector<DiffScalar,6> epsJac = params.getPosRotVec<DiffScalar>(params.epsJacPos, params.epsJacRot);

			MatrixX<DiffScalar> jacobian(m_observedPoints.size(), 6);
			NumericDiffJacobian<DiffScalar, NumericDiffCentral>([&](const Eigen::Vector<DiffScalar,6> &poseVec, VectorX<DiffScalar> &errors)
			{
				calculateSampleErrors<DiffScalar>(decodePose(poseVec), errors, false);
			}, poseVec, jacobian, epsJac);
			hessian = jacobian.transpose() * jacobian;
		}

		return covarianceFromHessian(params, hessian);
	}

	/*
	 * Filter Measurement
	 */

	template<typename DiffScalar = Scalar>
	inline void calculatePointErrors(const Isometry3<DiffScalar> &pose, VectorX<DiffScalar> &errors) const
	{
		assert(errors.size() == m_observedPoints.size()*2);
		for (int p = 0; p < m_observedPoints.size(); p++)
		{
			auto &pt = m_observedPoints[p];
			Vector3<DiffScalar> tgtPt = pt.marker.template cast<DiffScalar>();
			Vector2<DiffScalar> proj = projectPoint2D(m_mvps[pt.camera], pose * tgtPt);
			Vector2<DiffScalar> measurement = pt.obs.template cast<DiffScalar>();
			if constexpr (!(Options&OptUndistorted))
				measurement = undistortPoint(m_calibs[pt.camera], measurement);
			errors.template segment<2>(p*2) = (proj - measurement) * m_calibs[pt.camera].resFactor;
		}
	}

	template<typename DiffScalar = Scalar>
	inline void calculatePointProjections(const Isometry3<DiffScalar> &pose, VectorX<DiffScalar> &projections) const
	{
		assert(projections.size() == m_observedPoints.size()*2);
		for (int p = 0; p < m_observedPoints.size(); p++)
		{
			auto &pt = m_observedPoints[p];
			Vector3<DiffScalar> tgtPt = pt.marker.template cast<DiffScalar>();
			Vector2<DiffScalar> proj = projectPoint2D(m_mvps[pt.camera], pose * tgtPt);
			projections.template segment<2>(p*2) = proj * m_calibs[pt.camera].resFactor;
		}
	}

	template<typename DiffScalar = Scalar>
	inline void getPointMeasurements(VectorX<DiffScalar> &measurements) const
	{
		assert(measurements.size() == m_observedPoints.size()*2);
		for (int p = 0; p < m_observedPoints.size(); p++)
		{
			auto &pt = m_observedPoints[p];
			Vector2<DiffScalar> measurement = pt.obs.template cast<DiffScalar>();
			if constexpr (!(Options&OptUndistorted))
				measurement = undistortPoint(m_calibs[pt.camera], measurement);
			measurements.template segment<2>(p*2) = measurement * m_calibs[pt.camera].resFactor;
		}
	}

	int inputs() const { return 6; }
	int values() const { return m_observedPoints.size() + ((Options&OptReferencePose)? 6 : 0); }
};

#endif // REPROJECTION_ERROR_H