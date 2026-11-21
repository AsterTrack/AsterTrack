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

#ifndef OBS_DATA_H
#define OBS_DATA_H

#include "util/trackdef.hpp"
#include "util/eigendef.hpp"
#include "util/blocked_vector.hpp"
#include "util/util.hpp" // TimePoint_t

#include <map>

struct ObsPointSample
{
	Eigen::Vector2f point;
	float value;
	uint16_t camera;

	ObsPointSample(uint16_t camera, Eigen::Vector2f point, float value)
		: point(point), value(value), camera(camera) {}
};
struct ObsPoint
{
	std::vector<ObsPointSample> samples;
	FrameNum frame;
	float error = NAN;
	bool outlier = false;
};
struct ObsPointData
{
	BlockedVector<ObsPoint, 128> points;
	int totalSamples = 0; // Temp value summing all points::observations::size()
	int outlierPoints = 0, outlierSamples = 0; // Temp value of all points marked as outlier
};

class IMU; // imu/imu.hpp
/* Continuous frame span used for IMU integration during optimisation */
struct ObsFrameSpan
{
	int frameBegin;								// Begin Frame in ObsTarget::frames
	std::vector<TimePoint_t> times;				// Timestamps of all frames in span
	std::vector<Eigen::Vector3f> velocities;	// Velocities of all frames in span
};

struct ObsTargetSample
{
	Eigen::Vector2f point;
	float value;
	int32_t marker; // Negative (from -2) indicates tracked marker, positive a sequence2D marker
	uint16_t camera;

	ObsTargetSample(int32_t marker, uint16_t camera, Eigen::Vector2f point, float value)
		: point(point), value(value), marker(marker), camera(camera) {}
};
struct ObsTargetFrame
{
	Pose3f pose;
	FrameNum frame;
	std::vector<ObsTargetSample> samples;
	float error = NAN;
	bool tracked; // Whether data comes from tracking or sequence2D
	bool inIMUSpan; // Whether data is part of a span for IMU optimisation
};
struct ObsTarget
{
	int trackerID;
	std::vector<ObsTargetFrame> frames;
	std::vector<ObsFrameSpan> frameSpans;
	std::map<int32_t,uint32_t> markerMap;
	std::vector<Eigen::Vector3f> markers;
	int totalSamples = 0; // Temp value summing all frames::samples::size()
	int outlierSamples = 0; // Temp value of all outliers that have been removed (not included in totalSamples)
	std::shared_ptr<IMU> imu; // IMU associated to target (for relevant frame spans)
};

struct ObsData
{
	ObsPointData points = {};
	std::vector<ObsTarget> targets;

	inline std::size_t getValidSamples() const
	{ // NOT equal to the total samples used in optimisation due to differences in how point & target outliers are handled
		std::size_t samples = points.totalSamples - points.outlierSamples;
		for (auto &target : targets)
			samples += target.totalSamples;
		return samples;
	}
};

#endif // OBS_DATA_H