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

#include "ui.hpp"

#include "pipeline/pipeline.hpp"
#include "calib_target/assembly.hpp"

#include "ui/system/vis.hpp"

#include "util/debugging.hpp"

#include "ctpl/ctpl.hpp"
extern ctpl::thread_pool threadPool;

#include <numeric>
#include <set>

static void ShowTrackingResults();

void InterfaceState::UpdatePipeline(InterfaceWindow &window)
{
	auto discardTargetSelection = []
	{
		if (GetUI().visState.target.inspectingSource == 'O')
			GetUI().visState.resetVisTarget();
	};
	if (!window.open)
	{
		discardTargetSelection();
		return;
	}
	if (!ImGui::Begin(window.title.c_str(), &window.open))
	{
		discardTargetSelection();
		ImGui::End();
		return;
	}
	ServerState &state = GetState();
	PipelineState &pipeline = state.pipeline;

	{ // Display information on calibration state
		ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(0xDD, 0x88, 0x44, 0xFF));
		if (calibState.numUncalibrated)
		{
			ImGui::TextWrapped("%d / %d cameras are still uncalibrated",
				calibState.numUncalibrated, calibState.numUncalibrated+calibState.numCalibrated);
		}
		if (calibState.relUncertain)
		{
			ImGui::TextWrapped("%d / %d calibrated camera relations still need verification",
				calibState.relUncertain, calibState.relUncertain+calibState.relCertain);
			ImGui::SetItemTooltip("Simply wave some ball markers around so that cameras can build confidence in their calibration between each other.");
		}
		ImGui::PopStyleColor();

		if (calibState.relUncertain && ImGui::Button("Assume calibrations to be valid", SizeWidthFull()))
		{ // Skip manual verification (by providing samples) and instead write bogus values
			AssumeCalibrationsValid(*pipeline.calibration.contextualLock(), pipeline.sequenceParams, *pipeline.cameras.contextualRLock(), pipeline.frameNum);
			UpdateCalibrations();
		}
	}

	ImGui::BeginDisabled(state.mode == MODE_None);

	BeginSection("Phase");

	const PipelinePhase phaseMap[] = { PHASE_Idle, PHASE_Automatic, PHASE_Calibration_Point, PHASE_Calibration_Target, PHASE_Tracking };
	const char* phaseLabels = "Idle""\0"
		"Automatic""\0"
		"Camera Calibration""\0"
		"Target Calibration""\0"
		"Tracking""\0\0";

	int phaseSelection = pipeline.phase;
	ImGui::SetNextItemWidth(LineWidth() - ImGui::GetFrameHeight() - ImGui::GetStyle().ItemSpacing.x);
	if (ImGui::Combo("##Phase", &phaseSelection, phaseLabels))
	{
		pipeline.phase = phaseMap[phaseSelection];
	}

	ImGui::SameLine();
	if (CrossButton("Return##Phase"))
	{ // Return to automatic or idle
		pipeline.phase = PHASE_Idle;
	}
	EndSection();

	ImGui::EndDisabled();

	if (state.mode == MODE_None)
	{
		discardTargetSelection();
		ImGui::End();
		return;
	}

	if (pipeline.phase == PHASE_Calibration_Point)
	{
		UpdatePipelineCalibSection();
		UpdatePipelineObservationSection();
		UpdatePipelinePointCalib();
	}
	else if (pipeline.phase == PHASE_Calibration_Target)
	{
		UpdatePipelineTargetCalib();
	}

	if (pipeline.phase != PHASE_Tracking)
	{
		discardTargetSelection();
		ImGui::End();
		return;
	}

	ImVec2 ButtonSize = ImVec2(std::min(100.0f, SizeWidthDiv3().x), ImGui::GetFrameHeight());

	ImGui::PushID("Trk");

	auto getTrackerState = [this, &state](int id) -> LazyTrackerState&
	{
		auto existing = trackerStates.insert({ id, {} });
		auto &t = existing.first->second;
		if (existing.second)
		{ // Setup tracked target for the first time
			auto trackConfig = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
				[&](auto &t){ return t.id == id; });
			assert(trackConfig != state.trackerConfigs.end());
			t.label = trackConfig->label;
			t.imuSampleInterval = StatFloatingf(1000);
		}
		return t;
	};

	// Gather tracked targets from latest frame and update UI-local record of tracked targets
	OptFrameNum frameNum = pipeline.frameNum;
	VisFrameLock visFrame = visState.lockVisFrame(pipeline, false, false);
	if (visFrame)
	{
		frameNum = visFrame.frameIt.index();
		auto &frameRecord = *visFrame.frameIt->get();
		for (auto &trackRecord : frameRecord.trackers)
		{
			if (trackRecord.result.isProbe()) continue;
			LazyTrackerState &t = getTrackerState(trackRecord.id);
			if (trackRecord.result.isTracked())
				t.lastTrackedFrame = frameNum;
			t.trackState = trackRecord.result;
			t.imuState = trackRecord.imuState;
		}
		for (auto &marker : frameRecord.markers3D)
		{
			if (marker.id == 0) continue; // Just triangulated or tracked but not yet validated
			auto existing = markerStates.insert({ marker.id, { (FrameNum)frameNum } });
			auto &mk = existing.first->second;
			if (!existing.second)
				mk.lastTrackedFrame = frameNum;
		}
		for (auto marker = markerStates.begin(); marker != markerStates.end();)
		{
			if (marker->second.lastTrackedFrame + 50 > frameNum)
			{ // 50 frames is generous
				marker++;
				continue;
			}
			// Dropped, remove from selection, too
			visState.markers.selectedIDs.erase(marker->first);
			marker = markerStates.erase(marker);
		}
	}
	// Keep stats of IMU samples (even while not streaming)
	for (auto &tracker : state.trackerConfigs)
	{
		if (!tracker.imu) continue;
		LazyTrackerState &t = getTrackerState(tracker.id);
		auto updateStats = [&](const auto &samples)
		{
			if (samples.empty() || t.imuSampleLastStat == samples.endIndex()-1) return;
			t.imuSampleLastStat = std::max(samples.beginIndex()+1, std::max(std::max<std::size_t>(samples.endIndex(), 50) - 50, std::min(samples.endIndex(), t.imuSampleLastStat)));
			auto last = samples.pos(t.imuSampleLastStat-1);
			for (auto sample = samples.pos(t.imuSampleLastStat); sample != samples.end(); sample++)
			{
				float dtSample = dtS(last->timestamp, sample->timestamp);
				if (dtSample > 0.1f || dtSample < 0.0f)
					t.imuSampleInterval.reset();
				else
					t.imuSampleInterval.update(dtSample);
				last = sample;
			}
			t.imuSampleLastStat = samples.endIndex()-1;
			t.imuSampleLastTime = samples.back().timestamp;
		};
		if (tracker.imu->isFused)
			updateStats(tracker.imu->samplesFused.getView<true>());
		else
			updateStats(tracker.imu->samplesRaw.getView<true>());
	}
	// Update references to ongoing inertial calibrations
	for (auto &calibMap : *pipeline.imuCalib.trackerInertialCalibs.contextualRLock())
		getTrackerState(calibMap.first).inertialCalib = calibMap.second;

	bool foundFocused = false;
	auto SelectableTracker = [&](int id, std::string label)
	{
		bool selected = visState.tracker.focusedID == id;
		if (ImGui::Selectable(label.c_str(), &selected,
			ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap))
		{
			visState.tracker.focusedID = selected? id : 0;
			visState.tracker.focusTrackingInsights = selected;
		}
		if (selected) foundFocused = true;
	};

	auto ShowIMUStatus = [&](const auto &tracker)
	{
		if (tracker.imuState == TrackerInertialState::NO_IMU)
			return false;
		SameLineTrailing(iconSize().x + ImGui::GetStyle().ItemSpacing.x + ImGui::GetFrameHeight());
		ImGui::SetCursorPosY(ImGui::GetCursorPosY()+ImGui::GetStyle().FramePadding.y);
		if (tracker.imuState == TrackerInertialState::IMU_CALIBRATING)
		{
			ImGui::Image(icons().imu_calib, iconSize());
			ImGui::SetItemTooltip("Calibrating with %dHz sample rate", (int)(1.0f/tracker.imuSampleInterval.floating));
		}
		else if (tracker.imuState == TrackerInertialState::IMU_TRACKING)
		{
			ImGui::Image(icons().imu_track, iconSize());
			ImGui::SetItemTooltip("Tracking with %dHz sample rate", (int)(1.0f/tracker.imuSampleInterval.floating));
		}
		else if (tracker.imuState == TrackerInertialState::IMU_LOST)
		{
			ImGui::Image(icons().imu_lost, iconSize());
			ImGui::SetItemTooltip("No IMU samples received for %.1fs", dtS(tracker.imuSampleLastTime, sclock::now()));
		}
		else return false;
		return true;
	};

	bool hasDormant = false, hasTracked = false;
	for (auto &tracker : state.trackerConfigs)
	{
		if (!tracker.triggered) continue;
		auto trackerRec = trackerStates.find(tracker.id);
		if (trackerRec == trackerStates.end()) { hasDormant = true; continue; }
		OptFrameNum trackedAgo = frameNum - trackerRec->second.lastTrackedFrame;
		if (trackedAgo >= 500) { hasDormant = true; continue; }
		hasTracked = true;

		ImGui::PushID(tracker.id);
		ImGui::AlignTextToFramePadding();

		std::string label;
		if (trackedAgo < 10)
			label = asprintf_s("Tracking '%s' (%d)###TgtTrk", tracker.label.c_str(), tracker.id);
		else
			label = asprintf_s("Lost '%s' (%d), %ld frames ago###TgtTrk", tracker.label.c_str(), tracker.id, trackedAgo);
		SelectableTracker(tracker.id, label);

		bool showIMU = ShowIMUStatus(trackerRec->second);
		if (tracker.isVirtualCamera)
		{ // Append before
			SameLineTrailing((showIMU? iconSize().x : 0) + (showIMU? 2 : 1) * ImGui::GetStyle().ItemSpacing.x + ImGui::GetFrameHeight()*2);
			bool set = view3D.virtualCameraTrackerID == tracker.id;
			if (set && IconButton(ICON_LA_EYE_SLASH "###VirtCam"))
				view3D.resetVirtualCamera();
			if (!set && IconButton(ICON_LA_EYE "###VirtCam"))
				view3D.setVirtualCamera(tracker);
		}

		SameLineTrailing(ImGui::GetFrameHeight());
		if (ImGui::ArrowButton("Unset", ImGuiDir_Down))
			ServerUpdateTrackerConditions(state, tracker, false, -1, 0);
		ImGui::SetItemTooltip("Manually reset trigger to remove tracker from tracking.");
		ImGui::PopID();
	}

	if (hasDormant && hasTracked)
		ImGui::Separator();

	for (auto &tracker : state.trackerConfigs)
	{
		if (!tracker.triggered) continue;
		auto trackerRec = trackerStates.find(tracker.id);
		if (trackerRec != trackerStates.end())
		{ // Skip recently tracked trackers
			OptFrameNum trackedAgo = frameNum - trackerRec->second.lastTrackedFrame;
			if (trackedAgo < 500)
				continue;
		}
		ImGui::PushID(tracker.id);
		ImGui::AlignTextToFramePadding();
		SelectableTracker(tracker.id, asprintf_s("Dormant '%s' (%d)", tracker.label.c_str(), tracker.id));
		if (trackerRec != trackerStates.end())
			ShowIMUStatus(trackerRec->second);
		SameLineTrailing(ImGui::GetFrameHeight());
		if (ImGui::ArrowButton("Unset", ImGuiDir_Down))
			ServerUpdateTrackerConditions(state, tracker, false, -1, 0);
		ImGui::SetItemTooltip("Manually reset trigger to remove tracker from tracking.");
		ImGui::PopID();
	}

	if (!foundFocused)
		visState.tracker.focusedID = 0;

	[&]()
	{
		if (visState.tracker.focusedID == 0)
			return;
		auto trackConfig = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
			[&](auto &t){ return t.id == visState.tracker.focusedID; });
		if (trackConfig == state.trackerConfigs.end())
			return;

		ImGui::Separator();

		if (ImGui::Button("Show Tracker Config", SizeWidthFull()))
		{
			visState.tracker.selectedID = visState.tracker.focusedID;
			windows[WIN_TRACKERS].open = true;
			ImGui::SetWindowFocus(windows[WIN_TRACKERS].title.c_str());
		}

		if (trackConfig->type == TrackerConfig::TRACKER_VIRTUAL && trackConfig->pins.alignUpVector)
			ManualUpCalibrationControl(state, *trackConfig, false);
		if (trackConfig->type == TrackerConfig::TRACKER_TARGET && trackConfig->pins.applyOrientation)
			ApplyOrientationControl(state, *trackConfig, false);
		if (trackConfig->type == TrackerConfig::TRACKER_TARGET && trackConfig->pins.forwardAlignment)
			ForwardAlignmentControl(state, *trackConfig, false);

		auto trackState = trackerStates.find(visState.tracker.focusedID);
		if (trackState == trackerStates.end())
			return;

		if (trackState->second.inertialCalib)
			TrackerInertialCalibrationControl(pipeline, trackState->second.inertialCalib);

		ImGui::Separator();
	}();

	if (ImGui::CollapsingHeader("Unused Trackers"))
	{
		bool hasUnused = false;
		for (auto &tracker : state.trackerConfigs)
		{
			if (tracker.triggered) continue;
			hasUnused = true;
			ImGui::PushID(tracker.id);
			ImGui::AlignTextToFramePadding();
			ImGui::Text("'%s' (%d)", tracker.label.c_str(), tracker.id);
			SameLineTrailing(ImGui::GetFrameHeight());
			if (ImGui::ArrowButton("Trigger", ImGuiDir_Up))
				ServerUpdateTrackerConditions(state, tracker, false, 1, 0);
			ImGui::SetItemTooltip("Manually trigger tracker to consider it for tracking.");
			ImGui::PopID();
		}
		if (!hasUnused)
		{
			ImGui::TextWrapped("No unused trackers, all are expected to be in the tracking volume.\n"
				"You may set trigger conditions based on cues that they are in use.");
			if (ImGui::Button("Open Tracker Configuration", SizeWidthFull()))
			{
				windows[WIN_TRACKERS].open = true;
				ImGui::SetWindowFocus(windows[WIN_TRACKERS].title.c_str());
			}
		}
	}

	if (ImGui::CollapsingHeader("Transient Markers"))
	{
		auto SelectableMarker = [&](int id, std::string label)
		{
			ImGui::PushID(id);
			bool selected = visState.markers.selectedIDs.contains(id);
			if (ImGui::Selectable(label.c_str(), &selected,
				ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap))
			{
				if (!ImGui::GetIO().KeyShift && !ImGui::GetIO().KeyCtrl)
				{
					if (visState.markers.selectedIDs.size() > 1)
						selected = true;
					visState.markers.selectedIDs.clear();
				}
				if (selected)
					visState.markers.selectedIDs.insert(id);
				if (!selected && ImGui::GetIO().KeyCtrl)
					visState.markers.selectedIDs.erase(id);
			}
			ImGui::PopID();
		};
		for (auto &marker : markerStates)
		{
			OptFrameNum trackedAgo = frameNum - marker.second.lastTrackedFrame;
			if (trackedAgo > 10) continue;
			SelectableMarker(marker.first, asprintf_s("Tracking Marker %u###Mk", marker.first));
		}
		for (auto &marker : markerStates)
		{
			OptFrameNum trackedAgo = frameNum - marker.second.lastTrackedFrame;
			if (trackedAgo <= 10) continue;
			SelectableMarker(marker.first, asprintf_s("Lost Marker %u, %ld frames ago###Mk", marker.first, trackedAgo));
		}
	}

	ImGui::PopID();

	bool displayInternalDebug = (state.mode == MODE_Replay || state.mode == MODE_Simulation) && (state.sideline.advance.mode.load() == 0 || dbg_isBreaking);

	if (displayInternalDebug && visState.tracker.focusedID != 0 &&
		(visFrame = visState.lockVisFrame(pipeline, false, true)))
	{ // Re-locking frame to allow debug of older focused frames, not just most recent
	
		// Temporary debug tools, data, etc.

		auto &frameRecord = *visFrame.frameIt->get();
		auto trackRecord = std::find_if(frameRecord.trackers.begin(), frameRecord.trackers.end(),
					[&](auto &t){ return t.id == visState.tracker.focusedID; });
		auto trackConfig = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
					[&](auto &t){ return t.id == visState.tracker.focusedID; });
		if (trackRecord != frameRecord.trackers.end() && trackConfig != state.trackerConfigs.end()
			&& !trackRecord->result.isProbe() && trackConfig->type == TrackerConfig::TRACKER_TARGET
			&& trackRecord->match2D && trackRecord->ext
			&& BeginCollapsingRegion("Target Tracking Debug"))
		{
			auto &debugVis = visState.targetMatching.debug;
			// Might be less than pipeline cameras if more cameras where added in a future frame
			// E.g. appended replays may add pipeline cameras but don't need to modify past records
			// Device mode may do the same when hardware is added, but this is ofc not relevant here
			int cameraCount = frameRecord.cameras.size();

			std::vector<std::vector<Eigen::Vector2f> const *> points2D(cameraCount);
			std::vector<std::vector<BlobProperty> const *> properties(cameraCount);
			std::vector<std::vector<int>> remainingPoints2D(cameraCount);
			for (int c = 0; c < cameraCount; c++)
			{
				points2D[c] = &frameRecord.cameras[c].points2D;
				properties[c] = &frameRecord.cameras[c].properties;
				// Consider all points for tracking, as would the original target tracking
				remainingPoints2D[c].resize(points2D[c]->size());
				std::iota(remainingPoints2D[c].begin(), remainingPoints2D[c].end(), 0);
			}

			if (ImGui::Button("Debug target matching", SizeWidthFull()))
			{ // Manually trigger update - might also be automatic
				debugVis.needsUpdate = true;
			}
			if (debugVis.needsUpdate)
			{
				debugVis.needsUpdate = false;
				debugVis.showInitial = trackRecord->match2D->error.samples > 0 && trackRecord->result.isProbe();
				debugVis.initialMatch2D = *trackRecord->match2D;
				debugVis.internalData.init(cameraCount);
				auto calibs = pipeline.getCalibs();
				calibs.resize(cameraCount);
				debugVis.targetMatch2D = {};
				std::vector<std::vector<int>> conflictedMatches2D; // Unused
				trackTarget2D(pipeline.params.track, trackConfig->calib,
					trackRecord->ext->predicted, trackRecord->ext->predictedCov.cast<float>(),
					calibs, cameraCount, points2D, properties, remainingPoints2D,
					conflictedMatches2D, debugVis.targetMatch2D, debugVis.internalData);
				debugVis.editedMatch2D = debugVis.targetMatch2D;
				debugVis.trackerID = visState.tracker.focusedID;
				debugVis.calib = &trackConfig->calib;
				debugVis.frameNum = frameNum;
			}

			if (debugVis.frameNum == frameNum)
			{
				ImGui::Text("Original tracking error: %.2fpx +- %.2fpx, %.2fpx max, %d matches",
					trackRecord->error.mean*PixelFactor, trackRecord->error.stdDev*PixelFactor, trackRecord->error.max*PixelFactor, trackRecord->error.samples);
				ImGui::Text("Redone tracking error: %.2fpx +- %.2fpx, %.2fpx max, %d matches",
					debugVis.targetMatch2D.error.mean*PixelFactor, debugVis.targetMatch2D.error.stdDev*PixelFactor, debugVis.targetMatch2D.error.max*PixelFactor, debugVis.targetMatch2D.error.samples);
				ImGui::Text("Edited tracking error: %.2fpx +- %.2fpx, %.2fpx max, %d matches",
					debugVis.editedMatch2D.error.mean*PixelFactor, debugVis.editedMatch2D.error.stdDev*PixelFactor, debugVis.editedMatch2D.error.max*PixelFactor, debugVis.editedMatch2D.error.samples);

				if (trackRecord->result.isProbe())
					ImGui::TextUnformatted("Detection attempt!");
				ImGui::BeginDisabled(debugVis.showEdited);
				ImGui::Checkbox(debugVis.showInitial?
					"Showing Initial Matching###DetectToggle" :
					"Showing Redone Matching###DetectToggle",
					&debugVis.showInitial);
				ImGui::EndDisabled();

				if (ImGui::Button(debugVis.showEdited? "Hide" : "Edit", SizeWidthDiv4()))
				{
					debugVis.showEdited = !debugVis.showEdited;
					debugVis.showEditTools = false;
				}
				ImGui::SameLine();
				ImGui::BeginDisabled(!debugVis.showEdited);
				if (ImGui::Button("Matches", SizeWidthDiv4()))
				{
					debugVis.showEditTools = !debugVis.showEditTools;
				}
				ImGui::SameLine();
				if (ImGui::Button("Optimise", SizeWidthDiv4()))
				{
					auto calibs = pipeline.getCalibs();
					calibs.resize(cameraCount);
					debugVis.editedMatch2D.error = optimiseTargetPose<true>(calibs, points2D, properties,
						debugVis.editedMatch2D, *debugVis.calib, trackRecord->ext->predicted, pipeline.params.track.opt);
				}
				ImGui::SameLine();
				if (ImGui::Button("Reset", SizeWidthDiv4()))
				{
					debugVis.editedMatch2D = debugVis.targetMatch2D;
				}
				ImGui::EndDisabled();
			}

			EndCollapsingRegion();
		}
	}

	if (BeginCollapsingRegion("Optimisation Database"))
	{
		auto getTargetCalib = [&](const ObsTarget &target, TargetCalibration3D &calib) -> TargetCalibration3D&
		{
			auto track = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
				[&](auto &t){ return t.id == target.trackerID; });
			if (track == state.trackerConfigs.end())
			{ // Not used right now since all targets in obsDatabase should already be fully calibrated
				calib = initialiseTargetCalib(pipeline.getCalibs(), target, pipeline.targetCalib.params.post);
				return calib;
			}
			return track->calib;
		};

		auto db_lock = pipeline.obsDatabase.lock();
		{
			ImGui::AlignTextToFramePadding();
			ImGui::Text("%d points, %d samples (%d outliers)", (int)db_lock->points.points.size(), db_lock->points.totalSamples, db_lock->points.outlierSamples);
			// Button to delete
			SameLineTrailing(ImGui::GetFrameHeight());
			if (CrossButton("Del"))
				db_lock->points = {};
		}
		for (auto tgtIt = db_lock->targets.begin(); tgtIt != db_lock->targets.end();)
		{
			const auto &tgt = *tgtIt;
			ImGui::PushID(tgt.trackerID);
			std::string label = asprintf_s("Target %d: %d frames, %d samples, %d outliers###TgtCont",
				tgt.trackerID, (int)tgt.frames.size(), tgt.totalSamples, tgt.outlierSamples);
			bool selected = visState.target.inspectingID == tgt.trackerID;
			ImGui::AlignTextToFramePadding();
			if (ImGui::Selectable(label.c_str(), &selected, ImGuiSelectableFlags_AllowOverlap))
			{
				if (visState.resetVisTarget(false) && selected)
				{ // Set new selected target ID
					visState.target.inspectingCalib = {};
					getTargetCalib(tgt, visState.target.inspectingCalib);
					visState.target.inspectingID = tgt.trackerID;
					visState.target.inspectingSource = 'O';
					auto unlock = db_lock.scopedUnlock(); // for lockVisTarget
					visState.updateVisTarget();
				}
			}
			// Button to delete
			SameLineTrailing(ImGui::GetFrameHeight());
			bool del = CrossButton("Del");
			if (del)
			{
				if (visState.target.inspectingID == tgt.trackerID)
					visState.resetVisTarget(false);
				tgtIt = db_lock->targets.erase(tgtIt);
			}
			else tgtIt++;
			ImGui::PopID();
		}

		auto &ptCalib = pipeline.pointCalib;
		auto &tgtCalib = pipeline.targetCalib;
		ImGui::BeginDisabled(ptCalib.control && ptCalib.control->running());
		if (ImGui::Button("Optimise Cameras", SizeWidthDiv2()))
		{
			ptCalib.settings.typeFlags = 0b1000;
			ptCalib.settings.maxSteps = ptCalib.state->numSteps + 10;
			ptCalib.planned = true;
		}
		ImGui::EndDisabled();
		ImGui::SameLine();
		ImGui::BeginDisabled(visState.target.inspectingID == 0 || tgtCalib.optPlannedForTargetID != 0);
		if (ImGui::Button("Optimise Target", SizeWidthDiv2()))
		{
			auto tgtOptLock = tgtCalib.targetOptimisations.contextualRLock();
			auto trackerIt = std::find_if(tgtOptLock->begin(), tgtOptLock->end(),
				[&](auto &t){ return t->targetID == visState.target.inspectingID; });
			if (trackerIt == tgtOptLock->end())
				tgtCalib.optPlannedForTargetID = visState.target.inspectingID;
			else
				SignalErrorToUser("Already optimising the selected target!");
		}
		ImGui::EndDisabled();

		ImGui::BeginDisabled(visState.target.inspectingID == 0);

		if (ImGui::Button("Edit Target", SizeWidthDiv2()))
		{
			auto trackerIt = std::find_if(db_lock->targets.begin(), db_lock->targets.end(),
				[&](auto &t){ return t.trackerID == visState.target.inspectingID; });
			auto stages_lock = pipeline.targetCalib.assemblyStages.contextualLock(); 
			if (trackerIt == db_lock->targets.end())
				SignalErrorToUser("Selected tracker not found in target database!");
			else if (!stages_lock->empty())
				SignalErrorToUser("Target Calibration already has stages from prior calibration.");
				// TODO: Could ask user whether to Cancel, Clear, or Append
			else
			{
				auto &data = *trackerIt;
				LOG(LGUI, LInfo, "Setting tracking data as stage with %d frames, %d markers, %d sequences",
					(int)data.frames.size(), (int)data.markers.size(), (int)data.markerMap.size());
				TargetAssemblyBase base = {};
				base.initialViewID = -1;
				base.assignedTrackerID = data.trackerID;
				base.target = data; // Copy
				base.errors = getTargetErrorDist(pipeline.getCalibs(), base.target);
				base.targetCalib = getTargetCalib(base.target, base.targetCalib);
				stages_lock->push_back(std::make_shared<TargetAssemblyStage>(std::move(base), STAGE_LOADED, 1, "Edit Tracked"));
				visState.targetCalib.stage = stages_lock->back();
				pipeline.targetCalib.assignedTrackerID = data.trackerID;
				pipeline.phase = PHASE_Calibration_Target;
			}
		}

		ImGui::SameLine();

		if (ImGui::Button("Update View Cones", SizeWidthDiv2()))
		{
			auto trackerIt = std::find_if(db_lock->targets.begin(), db_lock->targets.end(),
				[&](auto &t){ return t.trackerID == visState.target.inspectingID; });
			auto track = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
				[&](auto &t){ return t.id == visState.target.inspectingID; });
			if (trackerIt == db_lock->targets.end())
				SignalErrorToUser("Selected tracker not found in target database!");
			else if (track == state.trackerConfigs.end())
				SignalErrorToUser("Selected tracker not found in trackers!");
			else threadPool.push([&](int, int id, TargetCalibration3D calib, ObsTarget obsTarget)
			{
				updateMarkerViewAngles(calib.markers, pipeline.getCalibs(), obsTarget, pipeline.targetCalib.params.post);
				SignalTargetCalibUpdate(id, calib);
			}, track->id, track->calib, *trackerIt);
		}
		ImGui::SetItemTooltip("Automatically recalculate view cones using new tracking samples (use as many as possible).");

		ImGui::EndDisabled();

		db_lock.unlock();

		if (SaveButton("Save Cameras", SizeWidthDiv2(), state.cameraCalibsDirty))
		{
			auto error = storeCameraCalibrations(permanentStoreFolder + "/camera_calib.json", state.cameraCalibrations);
			if (error) SignalErrorToUser(error.value());
			else state.cameraCalibsDirty = false;
		}
		ImGui::SameLine();
		bool trackersDirty = false;
		for (auto &tracker : state.trackerConfigs)
			trackersDirty |= tracker.configDirty | tracker.targetDirty;
		if (SaveButton("Save Targets", SizeWidthDiv2(), trackersDirty))
		{
			auto error = storeTrackerConfigurations(trackerConfigFolder, state.trackerConfigs);
			if (error) SignalErrorToUser(error.value());
		}

		if (ptCalib.control && ptCalib.control->running())
		{ // Shared with main point calibration
			if (ImGui::Button(ptCalib.control->stopping()? "Stopping..." : "Stop", ButtonSize))
			{
				ptCalib.control->stop_source.request_stop();
			}
			ImGui::SameLine();
			if (ptCalib.settings.typeFlags & 0b0001)
			{
				ImGui::TextUnformatted("Reconstructing Camera Geometry...");
			}
			else if (ptCalib.settings.typeFlags & 0b0010)
			{
				ImGui::Text("Optimising Cameras %d/%d...", ptCalib.state->numSteps, ptCalib.settings.maxSteps);
			}
			else if (ptCalib.settings.typeFlags & 0b1000)
			{ // Target-specific, started from tracking database optimisation
				ImGui::Text("Optimising Cameras %d/%d...", ptCalib.state->numSteps, ptCalib.settings.maxSteps);
			}
		}
		{
			auto tgtOptLock = tgtCalib.targetOptimisations.contextualRLock();
			for (auto &tgt : *tgtOptLock)
			{
				ImGui::PushID(tgt->targetID);
				if (ImGui::Button(tgt->control.stopping()? "Stopping..." : "Stop", ButtonSize))
					tgt->control.stop_source.request_stop();
				ImGui::SameLine();
				auto trackerIt = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
					[&](auto &t){ return t.id == tgt->targetID; });
				if (trackerIt != state.trackerConfigs.end())
					ImGui::Text("Optimising '%s' %d/%d...", trackerIt->label.c_str(), tgt->numSteps, tgt->maxSteps);
				ImGui::PopID();
			}
		}

		EndCollapsingRegion();
	}
	else
		discardTargetSelection();

	if (state.mode == MODE_Replay && BeginCollapsingRegion("Tracking Results"))
	{
		auto &recording = state.sideline.recording;
		if (ImGui::Button("Update on disk", SizeWidthDiv3()))
		{
			assert(recording.segments.size() == recording.tracking.size());
			for (int i = 0; i < recording.segments.size(); i++)
			{
				auto &segment = recording.segments[i];
				if (segment.frameCount == 0) continue; // Invalid or missing segment
				if (recording.tracking[i].empty())
					recording.tracking[i] = recording.captures[i];
				auto error = saveTrackingResults(recording.tracking[i], pipeline.record,
					segment.frameStart, segment.frameStart+segment.frameCount, segment.frameOffset);
				if (error) SignalErrorToUser(error.value());
			}
		}
		ImGui::SameLine();
		if (ImGui::Button("Load from disk", SizeWidthDiv3()))
		{
			assert(recording.segments.size() == recording.tracking.size());
			for (int i = 0; i < recording.segments.size(); i++)
			{
				auto &segment = recording.segments[i];
				if (segment.frameCount == 0) continue; // Invalid or missing segment
				if (recording.tracking[i].empty())
					recording.tracking[i] = recording.captures[i];
				auto error = parseTrackingResults(recording.tracking[i], state.sideline.record, segment.frameOffset);
				if (error) SignalErrorToUser(error.value());
			}
		}
		ImGui::SameLine();
		if (ImGui::Button("Set temporarily", SizeWidthDiv3()))
		{
			auto framesRecord = pipeline.record.frames.getView();
			auto framesStored = state.sideline.record.frames.getView();
			for (auto &frameStored : framesStored)
			{
				if (!frameStored) continue;
				frameStored->trackers.clear();
				frameStored->markers3D.clear();
			}
			for (const auto &frameRecord : framesRecord)
			{
				if (!frameRecord) continue;
				if (framesStored.size() <= frameRecord->num) break;
				framesStored[frameRecord->num]->finishedProcessing = frameRecord->finishedProcessing;
				framesStored[frameRecord->num]->trackers = frameRecord->trackers;
				framesStored[frameRecord->num]->markers3D = frameRecord->markers3D;
				framesStored[frameRecord->num]->dtMarkerTrack = frameRecord->dtMarkerTrack;
				framesStored[frameRecord->num]->dtTriangulation = frameRecord->dtTriangulation;
				framesStored[frameRecord->num]->dtMarkerCluster = frameRecord->dtMarkerCluster;
			}
		}

		ShowTrackingResults();

		EndCollapsingRegion();
	}
	else if (state.mode == MODE_Simulation && BeginCollapsingRegion("Tracking Results"))
	{
		ShowTrackingResults();
		EndCollapsingRegion();
	}

	ImGui::End();
}

static void ShowTrackingResults()
{
	ServerState &state = GetState();
	PipelineState &pipeline = state.pipeline;

	struct EventChange
	{
		uint32_t loaded, current, added, removed;
	};
	auto updateEventChange = [](EventChange &event, uint32_t loaded, uint32_t current)
	{
		event.loaded += loaded;
		event.current += current;
		event.added += current > loaded? current - loaded : 0;
		event.removed += loaded > current? loaded - current : 0;
	};

	struct StatChange
	{
		StatValue<float, StatExtremas | StatDistribution> loaded, current, added, removed;
	};
	auto updateStatChange = [](StatChange &stats, float lVal, float cVal, bool lCond, bool cCond, bool gate)
	{
		if (lCond) stats.loaded.update(lVal);
		if (cCond) stats.current.update(cVal);
		if (gate && !(lCond && cCond)) return;
		if (cVal > lVal) stats.added.update(cVal-lVal);
		if (cVal < lVal) stats.removed.update(lVal-cVal);
	};

	struct Marker3DSamples
	{
		EventChange count, triCount, trkCount, idEvent;
		StatChange samples, error, uncertainty;
		struct
		{
			float markerTrack, triangulation, markerCluster;
		} dtLoaded, dtCurrent;
	};
	static Marker3DSamples markers;

	struct TrackingSamples
	{
		std::string label;
		TrackerConfig::TrackerType type;
		EventChange tracked;
		StatChange samples, error, time;
	};
	static std::map<int, TrackingSamples> trackers;
	static EventChange losses, search2D, detect2D, detect3D, tracked;
	static uint32_t coveredFrames; // All following code relies on frame number
	static bool ignoreVirtualTrackers = true;

	// Trim implementation
	static bool trimTrackers = true;
	static float trimRatio = 0.01f;
	struct TrackerObservations
	{
		uint32_t loaded, current;
	};
	std::map<int, TrackerObservations> trackerObservations;
	auto trimObservedTrackers = [&](auto framesRecord, auto framesStored, FrameNum start, FrameNum end)
	{
		trackerObservations.clear();
		FrameNum framesCovered = 0;
		// First accumulate tracked frames for each tracker
		for (FrameNum f = start; f < end; f++)
		{
			if (!framesRecord[f] || !framesRecord[f]->finishedProcessing) continue;
			framesCovered++;
			for (auto &trackRecord : framesRecord[f]->trackers)
			{
				if (!trackRecord.result.isTracked() && !trackRecord.result.isDetected()) continue;
				trackerObservations[trackRecord.id].current++;
			}
			for (auto &trackStored : framesStored[f]->trackers)
			{
				if (!trackStored.result.isTracked() && !trackStored.result.isDetected()) continue;
				trackerObservations[trackStored.id].loaded++;
			}
		}
		// Then filter out trackers who were likely falsely detected
		for (auto trackerIt = trackerObservations.begin(); trackerIt != trackerObservations.end();)
		{
			if (trackerIt->second.current < framesCovered*trimRatio && trackerIt->second.loaded < framesCovered*trimRatio)
				trackerIt = trackerObservations.erase(trackerIt);
			else trackerIt++;
		}
	};

	// Filter implementation
	static bool filterBadDetections = true;
	static int filterMinStableTrack = 10;
	std::set<int> filterTrackerCurrent, filterTrackerStored;
	auto filterTrackerOccurences = [](const auto &framesRecord, int detect, int end, const TrackerRecord &trackRecord, std::set<int> &ignoreTracker)
	{
		auto lookAheadForStableTrack = [&]()
		{
			int trackedFor = 0;
			for (FrameNum f = detect+1; f < end; f++)
			{
				if (!framesRecord[f] || !framesRecord[f]->finishedProcessing) continue;
				bool tracked = false;
				for (auto &futureRecord : framesRecord[f]->trackers)
				{
					if (futureRecord.id != trackRecord.id) continue;
					//tracked = futureRecord.result.isTracked();
					tracked = !futureRecord.result.hasFlag(TrackingResult::REMOVED);
					break;
				}
				if (!tracked) return false;
				if (trackedFor++ >= filterMinStableTrack) return true;
			}
			return false;
		};
		if (ignoreTracker.contains(trackRecord.id))
		{ // Filter tracker until it is removed again 
			if (trackRecord.result.hasFlag(TrackingResult::REMOVED))
				ignoreTracker.erase(trackRecord.id);
			return false;
		}
		if (filterBadDetections && trackRecord.result.isDetected())
		{ // Look ahead to ensure the detection actually resulted in stable tracking
			if (!lookAheadForStableTrack())
			{
				ignoreTracker.insert(trackRecord.id);
				return false;
			}
		}
		return true;
	};

	// Events implementation
	struct { uint32_t losses, search2D, detect2D, detect3D, tracked; } eventsStored, eventsCurrent;
	auto handleTrackerEvents = [](const TrackerRecord &trackRecord, auto &events)
	{
		if (trackRecord.result.isState(TrackingResult::NO_TRACK)) events.losses++;
		else if (trackRecord.result.isState(TrackingResult::SEARCHED_2D)) events.search2D++;
		else if (trackRecord.result.isState(TrackingResult::DETECTED_S2D)) events.detect2D++;
		else if (trackRecord.result.isState(TrackingResult::DETECTED_P2D)) events.detect2D++;
		else if (trackRecord.result.isState(TrackingResult::DETECTED_M3D)) events.detect3D++;
		if (!trackRecord.result.isTracked() && !trackRecord.result.isDetected()) return false;
		events.tracked++;
		return true;
	};

	auto gatherTrackingSamples = [&](auto framesRecord, auto framesStored, FrameNum start, FrameNum end)
	{
		if (trimTrackers)
			trimObservedTrackers(framesRecord, framesStored, start, end);
		for (FrameNum f = start; f < end; f++)
		{
			if (!framesRecord[f] || !framesRecord[f]->finishedProcessing) continue;
			coveredFrames++;
			// Accumulate results for each tracker for this frame from loaded and current results
			struct FrameTrackers {
				uint32_t samplesLoaded = 0, samplesCurrent = 0;
				float errorLoaded = 0, errorCurrent = 0;
				float timeLoaded = 0.0f, timeCurrent = 0.0f;
			};
			std::map<int, FrameTrackers> frameTrackers;
			eventsStored = {};
			eventsCurrent = {};
			for (auto &trackRecord : framesRecord[f]->trackers)
			{
				if (ignoreVirtualTrackers && trackers[trackRecord.id].type == TrackerConfig::TRACKER_VIRTUAL) continue;
				if (trimTrackers && !trackerObservations.contains(trackRecord.id)) continue;
				if (!filterTrackerOccurences(framesRecord, f+1, end, trackRecord, filterTrackerCurrent)) continue;
				if (!handleTrackerEvents(trackRecord, eventsCurrent)) continue;
				auto &trkFrame = frameTrackers[trackRecord.id];
				trkFrame.samplesCurrent = trackRecord.error.samples;
				trkFrame.errorCurrent = trackRecord.error.mean;
				trkFrame.timeCurrent = trackRecord.result.isTracked()? trackRecord.procTimeMS : 0.0f;
			}
			for (auto &trackRecord : framesStored[f]->trackers)
			{
				if (ignoreVirtualTrackers && trackers[trackRecord.id].type == TrackerConfig::TRACKER_VIRTUAL) continue;
				if (trimTrackers && !trackerObservations.contains(trackRecord.id)) continue;
				if (!filterTrackerOccurences(framesStored, f+1, end, trackRecord, filterTrackerStored)) continue;
				if (!handleTrackerEvents(trackRecord, eventsStored)) continue;
				auto &trkFrame = frameTrackers[trackRecord.id];
				trkFrame.samplesLoaded = trackRecord.error.samples;
				trkFrame.errorLoaded = trackRecord.error.mean;
				trkFrame.timeLoaded = trackRecord.result.isTracked()? trackRecord.procTimeMS : 0.0f;
			}
			// Update changes to all relevant tracking events
			updateEventChange(losses, eventsStored.losses, eventsCurrent.losses);
			updateEventChange(search2D, eventsStored.search2D, eventsCurrent.search2D);
			updateEventChange(detect2D, eventsStored.detect2D, eventsCurrent.detect2D);
			updateEventChange(detect2D, eventsStored.detect2D, eventsCurrent.detect2D);
			updateEventChange(detect3D, eventsStored.detect3D, eventsCurrent.detect3D);
			updateEventChange(tracked, eventsStored.tracked, eventsCurrent.tracked);
			// Update changes to each targets tracking results
			for (auto &trk : frameTrackers)
			{
				auto &tracker = trackers[trk.first];
				auto &trkFrame = trk.second;
				updateEventChange(tracker.tracked, std::min(1u, trkFrame.samplesLoaded), std::min(1u, trkFrame.samplesCurrent));
				updateStatChange(tracker.samples, trkFrame.samplesLoaded, trkFrame.samplesCurrent, trkFrame.samplesLoaded, trkFrame.samplesCurrent, false);
				updateStatChange(tracker.error, trkFrame.errorLoaded, trkFrame.errorCurrent, trkFrame.samplesLoaded, trkFrame.samplesCurrent, true);
				updateStatChange(tracker.time, trkFrame.timeLoaded, trkFrame.timeCurrent, trkFrame.samplesLoaded, trkFrame.samplesCurrent, true);
			}
			// Accumulate and update changes in markers
			uint32_t mkSamplesStored = 0, mkSamplesCurrent = 0;
			float mkErrorStored = 0, mkErrorCurrent = 0;
			float mkUncertaintyStored = 0, mkUncertaintyCurrent = 0;
			int trkCountStored = 0, trkCountCurrent = 0;
			int triCountStored = 0, triCountCurrent = 0;
			uint32_t mkIDsStored = 0, mkIDsCurrent = 0;
			for (auto &mk : framesStored[f]->markers3D)
			{
				mkSamplesStored += mk.samples;
				mkErrorStored += mk.error2D / framesStored[f]->markers3D.size();
				mkUncertaintyStored += mk.uncertainty3D / framesStored[f]->markers3D.size();
				if (mk.id > 0) trkCountStored++;
				else triCountStored++;
				mkIDsStored = std::max(mkIDsStored, mk.id);
			}
			for (auto &mk : framesRecord[f]->markers3D)
			{
				mkSamplesCurrent += mk.samples;
				mkErrorCurrent += mk.error2D / framesRecord[f]->markers3D.size();
				mkUncertaintyCurrent += mk.uncertainty3D / framesRecord[f]->markers3D.size();
				if (mk.id > 0) trkCountCurrent++;
				else triCountCurrent++;
				mkIDsCurrent = std::max(mkIDsCurrent, mk.id);
			}
			updateEventChange(markers.count, framesStored[f]->markers3D.size(), framesRecord[f]->markers3D.size());
			updateEventChange(markers.trkCount, trkCountStored, trkCountCurrent);
			updateEventChange(markers.triCount, triCountStored, triCountCurrent);
			updateEventChange(markers.idEvent,
				mkIDsStored > markers.idEvent.loaded? mkIDsStored-markers.idEvent.loaded : 0,
				mkIDsCurrent > markers.idEvent.current? mkIDsCurrent-markers.idEvent.current : 0);
			updateStatChange(markers.samples, mkSamplesStored, mkSamplesCurrent, mkSamplesStored, mkSamplesCurrent, false);
			updateStatChange(markers.error, mkErrorStored, mkErrorCurrent, mkSamplesStored, mkSamplesCurrent, true);
			updateStatChange(markers.uncertainty, mkUncertaintyStored, mkUncertaintyCurrent, mkSamplesStored, mkSamplesCurrent, true);
			markers.dtLoaded.markerTrack += framesStored[f]->dtMarkerTrack;
			markers.dtLoaded.triangulation += framesStored[f]->dtTriangulation;
			markers.dtLoaded.markerCluster += framesStored[f]->dtMarkerCluster;
			markers.dtCurrent.markerTrack += framesRecord[f]->dtMarkerTrack;
			markers.dtCurrent.triangulation += framesRecord[f]->dtTriangulation;
			markers.dtCurrent.markerCluster += framesRecord[f]->dtMarkerCluster;
		}
	};

	if (ImGui::Button("Update Tracking Results", SizeWidthFull()))
	{
		markers = {};
		losses = {};
		search2D = {};
		detect2D = {};
		detect3D = {};
		tracked = {};
		trackers.clear();
		coveredFrames = 0;

		// Initially add trackers with label and type
		for (auto &tracker: state.trackerConfigs)
			trackers[tracker.id] = { tracker.label, tracker.type };

		auto framesRecord = pipeline.record.frames.getView();
		if (state.mode == MODE_Replay)
		{
			auto framesStored = state.sideline.record.frames.getView();

			// Handle each appended recording (if multiple) separately
			// This allows us to filter out erroneous trackers per recording
			FrameNum lastFrame = std::min(framesRecord.endIndex(), framesStored.endIndex());
			for (auto &recording : state.sideline.recording.recordings)
			{
				if (recording.frameStart >= lastFrame) break;
				FrameNum end = std::min(recording.frameStart + recording.frameCount, lastFrame);
				gatherTrackingSamples(framesRecord, framesStored, recording.frameStart, end);
			}
		}
		else if (state.mode == MODE_Simulation)
		{
			auto framesStored = pipeline.simulated.frames.getView();

			gatherTrackingSamples(framesRecord, framesStored, framesStored.beginIndex(), framesStored.endIndex());
		}

		// Filter out any trackers without data
		std::erase_if(trackers, [](auto &tracker){ return tracker.second.tracked.loaded == 0 && tracker.second.tracked.current == 0; });
	}

	if (BeginCollapsingSubsection("Filtering Options"))
	{
		ImGui::BeginGroup();
		ImGui::Checkbox("Trim Trackers", &trimTrackers);
		ImGui::BeginDisabled(!trimTrackers);
		ImGui::SameLine();
		ImGui::SetNextItemWidth(LineWidthRemaining());
		ImGui::SliderFloat("##ratio", &trimRatio, 0, 0.1);
		ImGui::EndDisabled();
		ImGui::EndGroup();

		ImGui::Checkbox("Filter Bad Detections", &filterBadDetections);
		ImGui::SetItemTooltip("Some detections might fail to regain a stable tracking state.\n"
			"Especially when tracking is copied from tracked records, this makes interpreting results difficult.\n"
			"This option filters those out to a) prevent unfair new tracking losses and\n"
			"b) prevent unfair added tracking samples that would not actually manifest");
		ImGui::BeginDisabled(!filterBadDetections);
		ImGui::SameLine();
		ImGui::SetNextItemWidth(LineWidthRemaining());
		ImGui::InputInt("##length", &filterMinStableTrack);
		ImGui::EndDisabled();

		ImGui::Checkbox("Ignore Virtual Trackers", &ignoreVirtualTrackers);

		EndCollapsingSubsection();
	}

	#define FMT_SUM(label, stat, t, fac, fmt) ImGui::Text(label fmt "  [" fmt "]  +" fmt " -" fmt "", (t)stat.current.sum*fac, (t)stat.loaded.sum*fac, (t)stat.added.sum*fac, (t)stat.removed.sum*fac)
	#define FMT_AVG(label, stat, fac, fmt) ImGui::Text(label fmt " +- " fmt "  [" fmt " +- " fmt "]", stat.current.avg*fac, stat.current.stdDev()*2*fac, stat.loaded.avg*fac, stat.loaded.stdDev()*2*fac)
	#define FMT_DIF(label, stat, fac, fmt) ImGui::Text(label "+" fmt " (%u) -" fmt " (%u), %u unchanged", stat.added.avg*fac, stat.added.num, stat.removed.avg*fac, stat.removed.num, coveredFrames-(stat.added.num+stat.removed.num))
	#define FMT_EXT(label, stat, t, fac, fmtMin, fmtMax) ImGui::Text(label fmtMin "/" fmtMax "  [" fmtMin "/" fmtMax "]", (t)stat.current.min*fac, (t)stat.current.max*fac, (t)stat.loaded.min*fac, (t)stat.loaded.max*fac)
	#define FMT_DIST(stat, tVal, fac, fmtAvg, fmtMin, fmtMax) {\
		FMT_AVG("     avg: ", stat, fac, fmtAvg);\
		FMT_DIF("	 diff: ", stat, fac, fmtAvg);\
		FMT_EXT("      >/<: ", stat, tVal, fac, fmtMin, fmtMax);\
	}

	if (markers.count.current > 0 || markers.count.loaded > 0)
	{
		if (BeginCollapsingSubsection("Markers"))
		{
			ImGui::Text("Total Points: %u  [%u]  +%u -%u", markers.count.current, markers.count.loaded, markers.count.added, markers.count.removed);
			ImGui::Text("Triangulations: %u  [%u]  +%u -%u", markers.triCount.current, markers.triCount.loaded, markers.triCount.added, markers.triCount.removed);
			ImGui::Text("Tracked Markers: %u  [%u]  +%u -%u", markers.trkCount.current, markers.trkCount.loaded, markers.trkCount.added, markers.trkCount.removed);
			ImGui::Text("Number of Marker IDs: %u  [%u]  +%u -%u", markers.idEvent.current, markers.idEvent.loaded, markers.idEvent.added, markers.idEvent.removed);
			FMT_SUM("Samples: ", markers.samples, uint32_t, 1, "%u");
			FMT_DIST(markers.samples, uint32_t, 1, "%.2f", "%u", "%u");
			ImGui::Text("Reprojection Errors:");
			FMT_DIST(markers.error, float, PixelFactor, "%.2fpx", "%.3fpx", "%.2fpx")
			ImGui::Text("Uncertainty 3D:");
			FMT_DIST(markers.uncertainty, float, 1000, "%.2fmm", "%.3fmm", "%.2fmm")
			//ImGui::Text("Times  :");
			//FMT_DIST(markers.time, false, float, 1000, "%.2fms", "%.2fms", "%.3fms", "%.2fms")
			ImGui::Text("Times:");
			ImGui::Text("    Marker Tracking: %.2fms  [%.2fms]", markers.dtCurrent.markerTrack, markers.dtLoaded.markerTrack);
			ImGui::Text("    Triangulation: %.2fms  [%.2fms]", markers.dtCurrent.triangulation, markers.dtLoaded.triangulation);
			ImGui::Text("    Marker Clustering: %.2fms  [%.2fms]", markers.dtCurrent.markerCluster, markers.dtLoaded.markerCluster);
			EndCollapsingSubsection();
		}
	}

	if (trackers.empty())
		return;

	ImGui::Text("Tracking Losses: %d  [%d]  +%d -%d", losses.current, losses.loaded, losses.added, losses.removed);
	ImGui::Text("2D Searches: %d  [%d]  +%d -%d", search2D.current, search2D.loaded, search2D.added, search2D.removed);
	ImGui::Text("2D Detections: %d  [%d]  +%d -%d", detect2D.current, detect2D.loaded, detect2D.added, detect2D.removed);
	ImGui::Text("3D Detections: %d  [%d]  +%d -%d", detect3D.current, detect3D.loaded, detect3D.added, detect3D.removed);
	ImGui::Text("Tracked Tgt/Frame: %d  [%d]  +%d -%d", tracked.current, tracked.loaded, tracked.added, tracked.removed);

	for (auto &trackedTarget : trackers)
	{
		ImGui::PushID(trackedTarget.first);
		bool open = BeginCollapsingSubsection(trackedTarget.second.label.c_str());
		SameLineTrailing(ImGui::CalcTextSize("Compare").x + ImGui::GetStyle().FramePadding.x*2);
		if (ImGui::Button("Compare"))
		{
			TrackerCompareRecord record { trackedTarget.first, trackedTarget.second.label, trackedTarget.second.type };
			auto framesRecord = pipeline.record.frames.getView<true>();
			for (const auto &frameRecord : framesRecord)
			{ // Filter frame records down to just tracking records used by insights
				if (!frameRecord || !frameRecord->finishedProcessing) continue;
				auto trackRecord = std::find_if(frameRecord->trackers.begin(), frameRecord->trackers.end(),
					[&](auto &t){ return t.id == trackedTarget.first; });
				if (trackRecord == frameRecord->trackers.end()) continue;
				auto copyFrame = std::make_shared<FrameRecord>();
				copyFrame->num = copyFrame->ID = frameRecord->num;
				copyFrame->time = sclock::now();
				copyFrame->trackers = { *trackRecord };
				copyFrame->finishedProcessing = true;
				record.frames.insert(frameRecord->num, std::move(copyFrame));
			}
			state.sideline.compareTrackers.push_back(std::move(record));
			GetUI().visState.tracker.focusTrackerCompare = true;
		}
		if (open)
		{
			auto &tgt = trackedTarget.second;
			auto type = trackedTarget.second.type; 
			ImGui::Text("Frames: %u  [%u]  +%u -%u", tgt.tracked.current, tgt.tracked.loaded, tgt.tracked.added, tgt.tracked.removed);
			//ImGui::Text("Times: %.2fms +- %.2f  [%.2fms +- %.2f]", tgt.time.current.avg, tgt.time.current.stdDev()*2, tgt.time.loaded.avg, tgt.time.loaded.stdDev()*2);
			if (type == TrackerConfig::TRACKER_VIRTUAL)
				FMT_SUM("Trackers: ", tgt.samples, uint32_t, 1, "%u");
			else
				FMT_SUM("Samples: ", tgt.samples, uint32_t, 1, "%u");
			FMT_DIST(tgt.samples, uint32_t, 1, "%.2f", "%u", "%u");
			ImGui::Text("Errors :");
			if (type == TrackerConfig::TRACKER_VIRTUAL)
				FMT_DIST(tgt.error, float, 1000, "%.2fmm", "%.3fmm", "%.2fmm")
			else
				FMT_DIST(tgt.error, float, PixelFactor, "%.2fpx", "%.3fpx", "%.2fpx")
			ImGui::Text("Times :");
			FMT_DIST(tgt.time, float, 1, "%.2fms", "%.3fms", "%.2fms")
			EndCollapsingSubsection();
		}
		ImGui::PopID();
	}
}