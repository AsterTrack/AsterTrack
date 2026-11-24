/**
AsterTrack Optical Tracking System
Copyright (C)  2026 Seneral <seneral@seneral.dev> and contributors

MIT License

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#ifndef EIGEN_DEF_H
#define EIGEN_DEF_H

#include "Eigen/Core"
#include "Eigen/Geometry"

/**
 * Utility definitions using Eigen
 */


/* Structures */

typedef double CVScalar; // Can switch quality of calibration and most internal geometric calculations

template<typename Scalar>
using Isometry3 = Eigen::Transform<Scalar, 3, Eigen::Isometry>;
template<typename Scalar>
using Affine3 = Eigen::Transform<Scalar, 3, Eigen::Affine>;
template<typename Scalar>
using Projective3 = Eigen::Transform<Scalar, 3, Eigen::Projective>;

template<typename Scalar>
using MatrixX = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>;
template<typename Scalar>
using Matrix4 = Eigen::Matrix<Scalar, 4, 4>;
template<typename Scalar>
using Matrix3 = Eigen::Matrix<Scalar, 3, 3>;

template<typename Scalar>
using VectorX = Eigen::Matrix<Scalar, Eigen::Dynamic, 1>;
template<typename Scalar>
using Vector4 = Eigen::Matrix<Scalar, 4, 1>;
template<typename Scalar>
using Vector3 = Eigen::Matrix<Scalar, 3, 1>;
template<typename Scalar>
using Vector2 = Eigen::Matrix<Scalar, 2, 1>;

typedef uint32_t CameraID;
const CameraID CAMERA_ID_NONE = 0;

template<typename Scalar>
struct CameraCalib_t;

/**
 * Distortion preset of a known lens
 */
template<typename Scalar>
struct LensCalib_t
{
	int id;
	std::string label;
	Scalar f;
	Scalar k1;
	Scalar k2;
	Scalar k3;

	LensCalib_t() = default;
	LensCalib_t(int ID, CameraCalib_t<Scalar> calib)
	{
		id = ID;
		label = "New Lens";
		f = calib.f;
		k1 = calib.distortion.k1;
		k2 = calib.distortion.k2;
		k3 = calib.distortion.k3;
	}
};
typedef LensCalib_t<CVScalar> LensCalib;

/**
 * Calibration data of a camera
 */
template<typename Scalar>
struct CameraCalib_t
{
	CameraID id;
	int index; // Merely for algorithms to organise that only have access to camera calibrations
	Eigen::Transform<Scalar,3,Eigen::Isometry> transform; // Source camera transform
	Eigen::Transform<Scalar,3,Eigen::Isometry> view; // := Inverse transform
	Eigen::Transform<Scalar,3,Eigen::Projective> projection; // := Projection(f, principalPoint)
	Eigen::Transform<Scalar,3,Eigen::Projective> camera; // := projection * view
	Scalar f; // f=1.0/tan(fovH/2), fovH = 2*atan(1.0/f)/PI*180.0, projection(0,0) = f, f=2*focalLen/sensorX
	Scalar fInv; // fInv=tan(fovH/2), fovH = 2*atan(fInv)/PI*180.0, projection(0,0) = 1/fInv, fInv=sensorX/focalLen/2
	Eigen::Matrix<Scalar,2,1> principalPoint;
	struct {
		Scalar k1;
		Scalar k2;
		Scalar p1;
		Scalar p2;
		Scalar k3;
	} distortion;
	int lensID;

	/**
	 * Scale factor for resolution of camera over default assumed by PixelFactor.
	 * May scale errors and parameters when appropriate.
	 */
	float resFactor;

	/**
	 * Update the view and camera matrix when transform or intrinsiv parameters of cameras changed
	 * If you get a linker error here, include eigenutil.hpp to get the inline definition
	 */
	void UpdateDerived();

	inline bool valid() const { return id != CAMERA_ID_NONE; }
	inline bool invalid() const { return id == CAMERA_ID_NONE; }
	inline bool lensValid() const { return id != CAMERA_ID_NONE || lensID != 0; }

	template<typename T>
	operator CameraCalib_t<T>() const
	{ // Conversion
		CameraCalib_t<T> other;
		other.id = id;
		other.index = index;
		other.transform = transform.template cast<T>();
		other.view = view.template cast<T>();
		other.projection = projection.template cast<T>();
		other.camera = camera.template cast<T>();
		other.f = (T)f;
		other.fInv = (T)fInv;
		other.principalPoint = principalPoint.template cast<T>();
		other.distortion.k1 = (T)distortion.k1;
		other.distortion.k2 = (T)distortion.k2;
		other.distortion.p1 = (T)distortion.p1;
		other.distortion.p2 = (T)distortion.p2;
		other.distortion.k3 = (T)distortion.k3;
		other.lensID = lensID;
		return other;
	}

	CameraCalib_t()
		: id(CAMERA_ID_NONE), index(-1), lensID(-1), resFactor(1.0)
	{
		transform.setIdentity();
		f = (Scalar)1;
		fInv = (Scalar)1;
		principalPoint.setZero();
		distortion.k1 = (Scalar)0;
		distortion.k2 = (Scalar)0;
		distortion.p1 = (Scalar)0;
		distortion.p2 = (Scalar)0;
		distortion.k3 = (Scalar)0;
		UpdateDerived();
	}

	CameraCalib_t(LensCalib_t<Scalar> lens)
		: id(CAMERA_ID_NONE), index(-1), lensID(lens.id), resFactor(1.0)
	{
		transform.setIdentity();
		f = lens.f;
		fInv = 1.0f/lens.f;
		principalPoint.setZero();
		distortion.k1 = lens.k1;
		distortion.k2 = lens.k2;
		distortion.p1 = (Scalar)0;
		distortion.p2 = (Scalar)0;
		distortion.k3 = lens.k3;
		UpdateDerived();
	}
};
typedef CameraCalib_t<CVScalar> CameraCalib;

/**
 * Physical data of a camera and its mode
 */
struct CameraMode
{
	// Sensor Size, Frame Pixels Min + Max within Sensor
	Eigen::Vector2i sensor, sensorMin, sensorMax;
	// Frame Size, Mask Pixels Min + Max within Frame
	Eigen::Vector2i frame, frameMin, frameMax;

	// Derivatives in normalised image coordinates
	CVScalar aspect;
	Eigen::Vector<CVScalar,2> size;
	Eigen::Vector<CVScalar,2> factor;
	Eigen::Vector<CVScalar,2> center;
	float PixelFactor, PixelSize;

	CameraMode() {}

	CameraMode(int w, int h) :
		sensor(w, h), sensorMin(0, 0), sensorMax(w, h), frame(w, h), frameMin(0, 0), frameMax(w, h)
	{
		update();
	}

	CameraMode(Eigen::Vector2i sensor, Eigen::Vector2i sensorMin, Eigen::Vector2i sensorMax,
		Eigen::Vector2i frame, Eigen::Vector2i frameMin, Eigen::Vector2i frameMax) :
		sensor(sensor), sensorMin(sensorMin), sensorMax(sensorMax), frame(frame), frameMin(frameMin), frameMax(frameMax)
	{
		update();
	}

	/* Update derived parameters given mode parameters */
	void update()
	{
		// Sensor area used for current mode in pixels
		Eigen::Vector<CVScalar,2> area = (sensorMax - sensorMin).cast<CVScalar>();
		// Assuming square pixels, assumption made in calibration system as well
		aspect = area.y() / area.x();
		size = area / sensor.x();
		factor = size.cwiseInverse();

		// Offset of used area from sensor center in pixels
		Eigen::Vector2i offset2 = sensorMax + sensorMin - sensor; // Offset*2
		center = Eigen::Vector<CVScalar,2>(offset2.x(), -offset2.y()) / sensor.x();

		// Update dynamic pixel size & factor
		PixelSize = 2.0 * (1.0f / frame.x()) * area.x() / sensor.x();
		PixelFactor = 1.0f / PixelSize;
	}
};

template<typename Scalar>
struct Pose3_t
{
	Eigen::Quaternion<Scalar> quat;
	Vector3<Scalar> pos;

	Pose3_t()
		: pos(Vector3<Scalar>::Zero()), quat(Eigen::Quaternion<Scalar>::Identity()) {}

	Pose3_t(Vector3<Scalar> pos, Eigen::Quaternion<Scalar> quat)
		: pos(pos), quat(quat) {}

	Pose3_t(Isometry3<Scalar> pose)
		: pos(pose.translation()), quat(pose.rotation()) {}

	Vector3<Scalar> operator*(const Vector3<Scalar>& pt) const
	{
		return pos + quat * pt;
	}

	Vector4<Scalar> operator*(const Vector4<Scalar>& pt) const
	{
		Vector4<Scalar> ret;
		ret.template head<3>() = pos.template head<3>() * pt.w() + quat * pt.template head<3>();
		ret.w() = pt.w();
		return ret;
	}

	Isometry3<Scalar> operator*(const Isometry3<Scalar>& pose) const
	{
		return Eigen::Translation<Scalar,3>(pos) * quat * pose;
	}

	Pose3_t<Scalar> operator*(const Pose3_t<Scalar>& pose) const
	{
		return Pose3_t<Scalar>(pos + quat * pose.pos, quat * pose.quat);
	}

	Pose3_t<Scalar> inverse() const
	{
		return Pose3_t<Scalar>(quat.conjugate() * -pos, quat.conjugate());
	}

	void setConstant(Scalar constant)
	{ // Assuming NAN/Inf, only way this is useful
		pos.setConstant(constant);
		quat.coeffs().setConstant(constant);
	}

	void setIdentity()
	{
		pos.setIdentity();
		quat.setIdentity();
	}

	/**
	 * Switch and invert coordinate axis with the given swizzle matrix
	 */
	Pose3_t<Scalar> swizzle(const Matrix3<int8_t> &swizzle) const
	{
		Vector3<Scalar> coeffs = swizzle.cast<Scalar>() * quat.coeffs().template head<3>();
		return Pose3_t<Scalar>(
			swizzle.cast<Scalar>() * pos,
			Eigen::Quaternion<Scalar>::FromCoeffsScalarLast(coeffs.x(), coeffs.y(), coeffs.z(), quat.w())
		);
	}

	template<typename T>
	operator Pose3_t<T>() const
	{
		return Pose3_t<T>(pos.template cast<T>(), quat.template cast<T>());
	}

	template<typename T>
	operator Isometry3<T>() const
	{
		return Eigen::Translation<T,3>(pos.template cast<T>()) * quat.template cast<T>();
	}

	template<typename T> Pose3_t<T> cast() const { return *this; }
	Isometry3<Scalar> iso() const { return *this; }
	Matrix4<Scalar> matrix() const { return iso().matrix(); }
	Matrix3<Scalar> rotation() const { return quat.toRotationMatrix(); }
	const Vector3<Scalar> &translation() const { return pos; }
	Vector3<Scalar> &translation() { return pos; }
};
typedef Pose3_t<float> Pose3f;
typedef Pose3_t<double> Pose3d;

template<typename Scalar>
struct Ray3_t
{
	Eigen::Matrix<Scalar,3,1> pos;
	Eigen::Matrix<Scalar,3,1> dir;
};
typedef Ray3_t<float> Ray3f;
typedef Ray3_t<double> Ray3d;

template<typename Scalar, int N>
struct Bounds
{
	using VEC = Eigen::Matrix<Scalar,N,1>;
	VEC min;
	VEC max;

	Bounds() 
	{
		min.setConstant(std::numeric_limits<Scalar>::max()/2);
		max.setConstant(std::numeric_limits<Scalar>::lowest()/2);
	}

	Bounds(Scalar MinX, Scalar MinY, Scalar MaxX, Scalar MaxY)
		: min(MinX, MinY), max(MaxX, MaxY)
	{ static_assert(N == 2); }

	Bounds(Scalar MinX, Scalar MinY, Scalar MinZ, Scalar MaxX, Scalar MaxY, Scalar MaxZ)
		: min(MinX, MinY, MinZ), max(MaxX, MaxY, MaxZ)
	{ static_assert(N == 3); }

	Bounds(VEC center, VEC size) 
	{
		min = center-size/2;
		max = center+size/2;
	}

	static Bounds<Scalar,N> fromMinMax(VEC min, VEC max) 
	{
		Bounds<Scalar,N> bounds;
		bounds.min = min;
		bounds.max = max;
		return bounds;
	}

	static Bounds<Scalar,N> fromCorners(VEC a, VEC b) 
	{
		Bounds<Scalar,N> bounds;
		bounds.min = a.cwiseMin(b);
		bounds.max = a.cwiseMax(b);
		return bounds;
	}

	static Bounds<Scalar,N> fromCenter(VEC center, VEC size) 
	{
		Bounds<Scalar,N> bounds;
		bounds.min = center-size/2;
		bounds.max = center+size/2;
		return bounds;
	}

	template<typename T>
	Bounds<T,N> cast() const
	{ // Conversion
		Bounds<T,N> other;
		other.min = min.template cast<T>();
		other.max = max.template cast<T>();
		return other;
	}

	template<typename ScalarPrec = Scalar>
	inline Eigen::Matrix<ScalarPrec,N,1> center() const
	{
		return (max.template cast<ScalarPrec>()+min.template cast<ScalarPrec>())/2;
	};
	inline VEC extends() const
	{
		return (max - min).cwiseMax(VEC::Zero());
	};
	inline bool overlaps(const Bounds<Scalar,N> other) const
	{
		return (other.min.array() - max.array()).maxCoeff() <= 0 && (other.max.array() - min.array()).minCoeff() >= 0;

	};
	inline void overlapWith(const Bounds<Scalar,N> other)
	{
		min = min.cwiseMax(other.min);
		max = max.cwiseMin(other.max);
	}
	inline bool includes(const Bounds<Scalar,N> other) const
	{
		return (other.max.array() - max.array()).maxCoeff() <= 0 && (other.min.array() - min.array()).minCoeff() >= 0;
	};
	inline bool includes(const VEC point) const
	{
		return (point.array() - max.array()).maxCoeff() < 0 && (point.array() - min.array()).minCoeff() >= 0;
	};
	inline void include(const VEC point)
	{
		min = min.cwiseMin(point);
		max = max.cwiseMax(point);
	};
	inline void include(const Bounds<Scalar,N> other)
	{
		min = min.cwiseMin(other.min);
		max = max.cwiseMax(other.max);
	}
	inline VEC clamp(const VEC point)
	{
		return point.cwiseMax(min).cwiseMin(max);
	}
	inline void extendBy(const VEC size)
	{
		min -= size;
		max += size;
	};
	inline void extendBy(Scalar size)
	{
		min -= VEC::Constant(size);
		max += VEC::Constant(size);
	};
	inline Bounds extendedBy(const VEC size) const
	{
		Bounds other = *this;
		other.extendBy(size);
		return other;
	};
	inline Bounds extendedBy(Scalar size) const
	{
		Bounds other = *this;
		other.extendBy(size);
		return other;
	};
	inline bool operator==(const Bounds<Scalar,N> other) const
	{
		return min == other.min && max == other.max;
	};
	inline Scalar size() const
	{
		return extends().prod();
	};
};

template<typename Scalar>
using Bounds2 = Bounds<Scalar,2>;

typedef Bounds2<int> Bounds2i;
typedef Bounds2<float> Bounds2f;

template<typename Scalar>
using Bounds3 = Bounds<Scalar,3>;

typedef Bounds3<int> Bounds3i;
typedef Bounds3<float> Bounds3f;


/* Constants */

static const double PI = 3.14159265358979323846;

/**
 * Pixel Scale Factor used for logging and as parameter units for pixel values
 * Only used in subsystems that scale values with CameraCalib::resFactor
 * So this value should be arbitrary, but that is not the case yet
 */
static const float PixelFactor = 1280/2.0f, PixelSize = 2.0f/1280;

/**
 * Pixel Scale Factor used as parameter units invariant to resolution changes
 * Some subsystems do not scale values with CameraCalib::resFactor
 * So these parameters rely on this value not changing
 */
static const float InvariantPixelSize = 2.0f/1280;

#endif // EIGEN_DEF_H