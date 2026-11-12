/**
AsterTrack Optical Tracking System
Copyright (C)  2026 Seneral <seneral@seneral.dev> and contributors

This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#ifndef SEQUENCE_DATA_INL
#define SEQUENCE_DATA_INL

#include "point/sequence_data.hpp"

#include <cassert>
#include <map>


/* Structures */


struct OverlapRange
{
	int startA;
	int startB;
	int length;
};


/* Function Declarations */


/**
 * Filter out frames without any observations in between. FrameMap contains mappings from frame index to continuous index
 */
std::size_t getObservationFrameMap(const MarkerSequences &marker, std::map<FrameNum, std::size_t> &frameMap, FrameNum frameStart = 0, FrameNum frameEnd = std::numeric_limits<FrameNum>::max());

/**
 * Filter out frames without at least 2 observations in between. FrameMap contains mappings from frame index to continuous index
 */
std::size_t getTriangulationFrameMap(const MarkerSequences &marker, std::map<FrameNum, std::size_t> &frameMap, FrameNum frameStart = 0, FrameNum frameEnd = std::numeric_limits<FrameNum>::max());

/**
 * Iterate over all sequences observing the marker that are mapped using frameMap
 */
void handleMappedSequences(const MarkerSequences &marker, const std::map<FrameNum, std::size_t> &frameMap,
	const std::function<void(const PointSequence&, int, int, int, int, int)> &handleSequence);

/**
 * Returns the observations of all points shared between the two cameras camA and camB in the given frame range
 */
std::size_t getSharedObservations(const std::vector<MarkerSequences> &markers, FrameNum startFrame, FrameNum endFrame, int camA, int camB,
	std::vector<Eigen::Vector2f>  &pointsA, std::vector<Eigen::Vector2f> &pointsB);

/**
 * Calls the handleShared function for any shared range of observations between the two cameras camA and camB in the given frame range
 */
void handleSharedObservations(const std::vector<MarkerSequences> &markers, int startFrame, int endFrame, int camA, int camB,
	const std::function<void(int, CameraSequences::range_iterator, CameraSequences::range_iterator, int, int)> &handleShared);

/**
 * Calls the handleShared function for shared ranges between observations of markerA in cameraA and observations of markerB in cameraB
 */
void handleSharedObservations(const MarkerSequences &markerA, const MarkerSequences &markerB, int startFrame, int endFrame, int camA, int camB,
	const std::function<void(CameraSequences::range_iterator, CameraSequences::range_iterator, int, int)> &handleShared);

/**
 * Checks for any overlap in the [camera, time] domain.
 * If there is, one camera observe each marker as a distinct sequence at some point, and the markers are distinct.
 * Returns the first frame that overlaps, or -1 if they don't overlap
 */
OptFrameNum canProveMarkerDistinct(const MarkerSequences &markerA, const MarkerSequences &markerB);

/**
 * Returns two ranges in each sequence that overlap temporarily
 */
static OverlapRange determineOverlap(const PointSequence &sequenceA, const PointSequence &sequenceB)
{
	OverlapRange overlap = {};
	FrameNum overlapStart = std::max(sequenceA.startFrame, sequenceB.startFrame);
	FrameNum overlapEnd = std::min(sequenceA.startFrame + sequenceA.length(), sequenceB.startFrame + sequenceB.length());
	if (overlapStart < overlapEnd)
	{ // Overlap
		overlap.startA = overlapStart - sequenceA.startFrame;
		overlap.startB = overlapStart - sequenceB.startFrame;
		overlap.length = overlapEnd - overlapStart;
	}
	return overlap;
}


/* Inline Function Definitions */

inline PointSequence::PointSequence(FrameNum StartFrame, Eigen::Vector2f point2D, Eigen::Vector2f raw2D, float value, float radius)
	: startFrame(StartFrame), marker(-1), radius(radius), avgPos(point2D)
{
	add(point2D, raw2D, value);
}

inline void PointSequence::add(Eigen::Vector2f point2D, Eigen::Vector2f raw2D, float value)
{ // NOTE: Does not update radius, done externally
	points.push_back(point2D);
	rawPoints.push_back(raw2D);
	values.push_back(value);
	if (inactiveLength > 0)
		inactiveLength = points.size();
}

/**
 * Get the total number of recorded observations for the marker by this camera
 */
inline std::size_t CameraSequences::getSampleCount()
{
	std::size_t count = 0;
	for (auto &seq : sequences)
		count += seq.length(); // NOTE: This includes 
	return count;
}

/**
 * Get the total number of recorded observations for this marker
 */
inline std::size_t MarkerSequences::getSampleCount()
{
	std::size_t count = 0;
	for (auto &camera : cameras)
		count += camera.getSampleCount();
	return count;
}

/**
 * Get the total number of recorded markers
 */
inline std::size_t SequenceData::getSampleCount()
{
	std::size_t count = 0;
	for (auto &marker : markers)
		count += marker.getSampleCount();
	return count;
}

inline std::pair<int, float> MarkerSequences::resolveGTMarker() const
{ // Resolve most likely GT marker
	std::map<int, int> gtCandidates;
	for (auto &camera : cameras)
		for (auto &sequence : camera.sequences)
			gtCandidates[sequence.lastGTMarker] += sequence.length();
	int totalWeight = 0;
	std::pair<int, int> best;
	for (auto &cand : gtCandidates)
	{
		totalWeight += cand.second;
		if (best.second < cand.second)
			best = cand;
	}
	return { best.first, (float)best.second/totalWeight };
}

inline std::pair<FrameNum,FrameNum> MarkerSequences::getFrameRange() const
{
	std::pair<FrameNum,FrameNum> range = { std::numeric_limits<FrameNum>::max(), std::numeric_limits<FrameNum>::lowest() };
	for (int c = 0; c < cameras.size(); c++)
	{
		if (cameras[c].sequences.empty()) continue;
		range.first = std::min(range.first, cameras[c].sequences.front().startFrame);
		range.second = std::max(range.second, cameras[c].sequences.back().endFrame());
	}
	assert(range.first < range.second); // MarkerSequences should always have data
	return range;
}


/* Implementation Details */


class CameraSequences::const_iterator {
private:
	CameraSequences *base;
public:
	int seq, index;

	const_iterator(const CameraSequences &obs, int Seq, int Index)
	{
		base = (CameraSequences*)&obs;
		seq = Seq;
		index = Index;
	}
	const_iterator& operator--() { return operator+=(-1); }
	const_iterator& operator++() { return operator+=(1); }
	const_iterator operator--(int) { const_iterator retval = *this; operator+=(-1); return retval; }
	const_iterator operator++(int) { const_iterator retval = *this; operator+=(1); return retval; }
	const_iterator operator-(int n) { const_iterator retval = *this; retval -= n; return retval; }
	const_iterator operator+(int n) { const_iterator retval = *this; retval += n; return retval; }
	const_iterator& operator-=(int n) { return operator+=(n); }
	const_iterator& operator+=(int n)
	{
		index += n;
		if (index < 0)
		{
			while (seq > 0 && index < 0)
			{ // Handle sequence break
				seq--;
				index += base->sequences[seq].length();
			}
			if (index < 0)
				index = -1; // Handle rend
		}
		else
		{
			while (seq < base->sequences.size() && base->sequences[seq].length() <= index)
			{ // Handle sequence break
				index -= base->sequences[seq].length();
				seq++;
			}
			if (seq >= base->sequences.size())
				index = 0; // Handle end
		}
		return *this;
	}
	bool operator<(const_iterator other) const { return seq < other.seq || (seq == other.seq && index < other.index); }
	bool operator<=(const_iterator other) const { return seq < other.seq || (seq == other.seq && index <= other.index); }
	bool operator>(const_iterator other) const { return seq > other.seq || (seq == other.seq && index > other.index); }
	bool operator>=(const_iterator other) const { return seq > other.seq || (seq == other.seq && index >= other.index); }
	bool operator==(const_iterator other) const { return seq == other.seq && index == other.index; }
	bool operator!=(const_iterator other) const { return !(*this == other); }
	bool operator()() const { return seq >= 0 && seq < base->sequences.size(); }

	// Accessors current pos
	using value_type = const Eigen::Vector2f;
	const value_type operator*() const { return base->sequences[seq].getPoint(index); }
	const value_type raw() const { return base->sequences[seq].getRaw(index); }
	const float value() const { return base->sequences[seq].getValue(index); }

	FrameNum frame() const { return base->sequences.size() <= seq? (base->sequences.empty()? -1 : base->sequences.back().endFrame()) : (base->sequences[seq].startFrame + index); }
	// Access continuous ranges
	CameraSequences::range_iterator rangeStart() const { return base->sequences[seq].points.begin()+index; } 
	CameraSequences::range_iterator rangeRawStart() const { return base->sequences[seq].rawPoints.begin()+index; } 
	std::size_t rangeLength() const
	{
		assert(base->sequences[seq].length() >= index);
		return base->sequences[seq].length() - index;
	} 
	// iterator traits
	using pointer = const value_type*;
	using reference = const value_type&;
	using difference_type = int;
	using iterator_category = std::bidirectional_iterator_tag;
};

inline CameraSequences::const_iterator CameraSequences::begin() const { return const_iterator(*this, 0, 0); }
inline CameraSequences::const_iterator CameraSequences::end() const { return const_iterator(*this, sequences.size(), 0); }
inline CameraSequences::const_iterator CameraSequences::rbegin() const { return const_iterator(*this, sequences.size()-1, sequences.back().length()-1); }
inline CameraSequences::const_iterator CameraSequences::rend() const { return const_iterator(*this, -1, 0); }

/**
 * Return iterator of frame - if not possible, end
 */
inline CameraSequences::const_iterator CameraSequences::frame(int frame) const
{
	for (int s = (int)sequences.size()-1; s >= 0; s--)
	{
		if (sequences[s].endFrame() <= frame)
			return end();
		if (sequences[s].startFrame <= frame)
			return const_iterator(*this, s, frame-sequences[s].startFrame);
	}
	return end();
}

/**
 * Return iterator of frame or higher - if not available, end
 */
inline CameraSequences::const_iterator CameraSequences::upper(int frame) const
{
	for (int s = (int)sequences.size()-1; s >= 0; s--)
	{
		if (sequences[s].endFrame() <= frame)
			return const_iterator(*this, s+1, 0); // may be end
		if (sequences[s].startFrame <= frame)
			return const_iterator(*this, s, frame-sequences[s].startFrame);
	}
	return begin(); // may be end
}

/**
 * Return iterator of frame or lower - if not available, begin
 */
inline CameraSequences::const_iterator CameraSequences::lower(int frame) const
{
	for (int s = (int)sequences.size()-1; s >= 0; s--)
	{
		if (sequences[s].endFrame() <= frame)
			return const_iterator(*this, s, sequences[s].length()-1);
		if (sequences[s].startFrame <= frame)
			return const_iterator(*this, s, frame-sequences[s].startFrame);
	}
	return begin();
}

#endif // SEQUENCE_DATA_INL