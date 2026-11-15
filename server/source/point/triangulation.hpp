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

#ifndef POINT_TRIANGULATION_H
#define POINT_TRIANGULATION_H

#include "util/eigendef.hpp"

#include <vector>

/**
 * Triangulation of 3D points from 2D blobs
 */


/* Structures */

typedef uint16_t CamIndex;
typedef uint16_t BlobIndex;

struct TriSample
{
	CamIndex camera;
	BlobIndex blob;
};

/**
 * A triangulated point with reference to the blobs it was triangulated from
 */
template<typename Scalar>
struct TriangulatedPoint_t
{
	Vector3<Scalar> pos;
	Scalar error; // Mean distance to involved rays 
	Scalar confidence; // Validity score
	Scalar size;
	std::vector<TriSample> samples;

	TriangulatedPoint_t () {}
	TriangulatedPoint_t (Vector3<Scalar> pos, Scalar error, Scalar confidence)
		: pos(pos), error(error), confidence(confidence) {}
};
typedef TriangulatedPoint_t<float> TriangulatedPoint;

/**
 * Observation of a marker (either tracked with transient ID or just triangulated in this frame with ID 0)
 */
struct MarkerObservation
{
	uint32_t id;
	Eigen::Vector3f pos;
	float error2D;
	float uncertainty3D;
	float size;
	int samples;
	float confidence;

	MarkerObservation(uint32_t id) : id(id) {}
	MarkerObservation(Eigen::Vector3f pos, float uncertainty3D)
		: id(0), pos(pos), uncertainty3D(uncertainty3D) {}
	MarkerObservation(uint32_t id, Eigen::Vector3f pos, float error2D, float uncertainty3D, float size, int samples, float confidence)
		: id(id), pos(pos), error2D(error2D), uncertainty3D(uncertainty3D), size(size), samples(samples), confidence(confidence) {}
};

// Forward-declared opaque structs
struct BlobProperty;


/* Functions */

float getTriConfidence(int obsClean, int obsConflicted);
float get3DUncertainty(Eigen::Matrix3f &covariance);

float calculate2DSizeSimple(const CameraCalib &calib, Eigen::Vector3f pos, float size3D);
float estimate3DSizeSimple(const CameraCalib &calib, Eigen::Vector3f pos, float size2D);
float estimate3DSize(const CameraCalib &calib, Eigen::Vector3f pos, Eigen::Vector2f raw2D, float size2D);

/**
 * Calculate triangulatedPoints as the intersection points between rays of each camera 
 * Calculates mean error of triangulated points to rays and confidence based on rays involved
 * With unconflicted (NC) and conflicted (C) involved rays, point confidence is 2*nc^2 + c
 * Stores intersection data internally for later use in conflict resolving
 */
void triangulateRayIntersections(const std::vector<CameraCalib> &cameras,
	const std::vector<std::vector<Eigen::Vector2f> const *> &points2D, const std::vector<std::vector<int>> &relevantPoints2D,
	std::vector<TriangulatedPoint> &points3D, float maxError, float minError);

/**
 * Pick best points for each blob conflict and reevaluate point confidences
 * Drop such blobs and any point that is below the given confidence threshold
 * Leaves points3D in a semi-sorted order, highest confidence (sec. error) first
 * Requires internally stored intersection data from previous triangulateRayIntersections call
 */
void resolveTriangulationConflicts(const std::vector<CameraCalib> &cameras, std::vector<TriangulatedPoint> &points3D, float maxError, float confidenceThreshold);

/**
 * Calculate reprojection RMSE of triangulation
 * NOTE: Relies on TriangulatedPoint::TriSample::camera indexing into given subset of cameras
 */
template<typename Scalar, typename PointScalar, typename CalibScalar, typename TriScalar>
Scalar getTriReprojectionRMSE(const std::vector<std::vector<Eigen::Matrix<PointScalar,2,1>> const *> &points2D,
	const std::vector<CameraCalib_t<CalibScalar>> &cameras, TriangulatedPoint_t<TriScalar> &point3D);

/**
 * Refine triangulation accuracy of point by minimising the reprojection error iteratively (nearly projection invariant)
 * NOTE: Relies on TriangulatedPoint::TriSample::camera indexing into given subset of cameras
 */
template<typename Scalar, typename PointScalar, typename CalibScalar = CVScalar, typename TriScalar = float>
Eigen::Matrix<Scalar,3,1> refineTriangulationIterative(const std::vector<std::vector<Eigen::Matrix<PointScalar,2,1>> const *> &points2D,
	const std::vector<std::vector<BlobProperty> const *> &properties, const std::vector<CameraCalib_t<CalibScalar>> &cameras,
	TriangulatedPoint_t<TriScalar> &point3D, int maxIterations = 20, float threshold3D = 0.000001f);

/**
 * Refine triangulation accuracy of point by minimising the reprojection error iteratively (nearly projection invariant)
 * NOTE: Relies on TriangulatedPoint::TriSample::camera indexing into given subset of cameras
 */
template<typename Scalar, typename PointScalar, typename CalibScalar = CVScalar, typename TriScalar = float>
Eigen::Matrix<Scalar,3,1> refineTriangulationIterative(const std::vector<std::vector<Eigen::Matrix<PointScalar,2,1>> const *> &points2D,
	const std::vector<CameraCalib_t<CalibScalar>> &cameras,
	TriangulatedPoint_t<TriScalar> &point3D, int maxIterations = 20, float threshold3D = 0.000001f)
{
	return refineTriangulationIterative<Scalar>(points2D, {}, cameras, point3D, maxIterations, threshold3D);
}

/**
 * Refine triangulation accuracy of point by minimising the reprojection error (not projection invariant)
 * NOTE: Relies on TriangulatedPoint::TriSample::camera indexing into given subset of cameras
 */
template<typename Scalar, typename PointScalar, typename CalibScalar = CVScalar, typename TriScalar = float>
Eigen::Matrix<Scalar,3,1> refineTriangulation(const std::vector<std::vector<Eigen::Matrix<PointScalar,2,1>> const *> &points2D,
	const std::vector<CameraCalib_t<CalibScalar>> &cameras,
	TriangulatedPoint_t<TriScalar> &point3D)
{
	return refineTriangulationIterative<Scalar>(points2D, {}, cameras, point3D, 0, 0); // Not refining iterations
}

/**
 * Refine triangulation accuracy of point by minimising the reprojection error (not projection invariant)
 * NOTE: Relies on TriangulatedPoint::TriSample::camera indexing into given subset of cameras
 */
template<typename Scalar, typename PointScalar, typename CalibScalar = CVScalar, typename TriScalar = float>
Eigen::Matrix<Scalar,3,1> refineTriangulation(const std::vector<std::vector<Eigen::Matrix<PointScalar,2,1>> const *> &points2D,
	const std::vector<std::vector<BlobProperty> const *> &properties, const std::vector<CameraCalib_t<CalibScalar>> &cameras,
	TriangulatedPoint_t<TriScalar> &point3D)
{
	return refineTriangulationIterative<Scalar>(points2D, properties, cameras, point3D, 0, 0); // Not refining iterations
}

#endif // POINT_TRIANGULATION_H