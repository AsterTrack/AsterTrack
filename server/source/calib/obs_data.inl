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

#ifndef OBS_DATA_INL
#define OBS_DATA_INL

#include "obs_data.hpp"

#ifdef POINT_TRIANGULATION_H

/**
 * Adds triangulated points of the current frame to the point database.
 */
void addTriangulations(ObsPointData &data, const std::vector<TriangulatedPoint> &triPoints, FrameNum frame);

#endif

#ifdef SEQUENCE_DATA_H

/**
 * Adds triangulatable points in the frame range to the point database.
 */
void addTriangulatableObservations(ObsPointData &data, const std::vector<MarkerSequences> &observations, FrameNum frameStart = 0, FrameNum frameEnd = std::numeric_limits<FrameNum>::max());

/**
 * Fill target observation database with observations from existing frames and markers (specified by target.frames and target.markerMap)
 */
void updateTargetObservations(ObsTarget &target, const std::vector<MarkerSequences> &observations);

/**
 * Fill target observation database with observations from given frames and markers (specified by target.markerMap)
 */
void addTargetObservations(ObsTarget &target, const std::vector<MarkerSequences> &observations, const std::vector<FrameNum> frames);

#endif

#ifdef TARGET_TRACKING_2D_H

/**
 * Initialises given observed target with calib
 */
void initObservedTarget(ObsTarget &target, int trackerID, const TargetCalibration3D &calib);

/**
 * Finds observed target with given trackerID, or initialises it with calib if it does not exist first
 */
ObsTarget& ensureObservedTarget(ObsData &data, int trackerID, const TargetCalibration3D &calib);

/**
 * Adds observations of a target for the current frame
 * Used for iterative addition of tracked targets
 */
ObsTargetFrame& addTargetObservation(ObsTarget &target, const TargetMatch2D &match2D, const FrameRecord &frame);

#endif

#endif // OBS_DATA_INL