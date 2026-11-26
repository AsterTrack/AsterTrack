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

#define IMGUI_DEFINE_MATH_OPERATORS
#include "ui.hpp"

#include "pipeline/pipeline.hpp"

#include "system/vis.hpp"

#include "imgui/imgui_onDemand.hpp"
#include "ui/util/nfd.hpp"

#include "dbscan/dbscan.hpp"

#include <filesystem>
#include <numeric>

const char* objImportExportGuide =
	"Import/Export this .obj in e.g. Blender with Y as Forward Axis and Z as Up Axis.\n"
	"Mind the Vertex Groups, they mark which faces to use and store the label.\n"
	"That way, you can demark individual faces of a tracker model as markers.";
static void OpenObjImportPopup(ImGuiID popup, int trackerID);
static void HandleObjImportObj(ImGuiID popup);


void InterfaceState::UpdateTrackers(InterfaceWindow &window)
{
	// Dialogue independent from main view but related
	UpdateQuickTargetCalib();

	static int lastSelected = 0;
	static bool newlySelected = false;
	auto discardSelection = []
	{
		lastSelected = 0;
		newlySelected = false;
		GetUI().visState.tracker.selectedID = 0;
		if (GetUI().visState.target.inspectingSource == 'T')
			GetUI().visState.resetVisTarget();
	};
	if (!window.open)
	{
		discardSelection();
		return;
	}
	if (!ImGui::Begin(window.title.c_str(), &window.open))
	{
		discardSelection();
		ImGui::End();
		return;
	}
	ServerState &state = GetState();

	const ImGuiID loadObjPopupID = ImGui::GetID("ImportTargetObj");
	if (ImGui::Button("Import OBJ", SizeWidthDiv3()))
	{
		OpenObjImportPopup(loadObjPopupID, 0);
	}
	HandleObjImportObj(loadObjPopupID);
	ImGui::SameLine();

	if (ImGui::Button("Add Virtual", SizeWidthDiv3()))
	{ // Import as new target
		int newID = ++state.maxTrackerID;
		state.trackerConfigs.push_back(TrackerConfig(newID, asprintf_s("Target %d", newID), TrackerConfig::TRACKER_VIRTUAL));
		visState.tracker.selectedID = newID;
	}
	ImGui::SameLine();

	bool isDirty = false;
	for (auto &tracker : state.trackerConfigs)
		isDirty |= tracker.configDirty | tracker.targetDirty;
	if (SaveButton("Save All", SizeWidthDiv3(), isDirty))
	{
		auto error = storeTrackerConfigurations(trackerConfigFolder, state.trackerConfigs);
		if (error) SignalErrorToUser(error.value());
	}

	if (!ImGui::BeginChild("EditChild", ImVec2(0, 0), ImGuiChildFlags_AlwaysUseWindowPadding))
	{
		discardSelection();
		ImGui::EndChild();
		ImGui::End();
		return;
	}

	// Popup to delete tracker from database
	const ImGuiID delTrackerPopupID = ImGui::GetID("ConfirmDeleteTracker");
	static int delTrackerID = 0;
	static std::string delTrackerLabel;

	int flags = ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoClip | ImGuiTableFlags_PadOuterX | ImGuiTableFlags_ScrollY;
	if (visState.tracker.selectedID != 0) flags |= ImGuiTableFlags_BordersOuterH;
	float childSize = visState.tracker.selectedID == 0? -1 : CalcTableHeight(3);
	if (ImGui::BeginTable("Tracker", 5, flags, ImVec2(0, childSize)))
	{
		ImGui::TableSetupColumn("ID", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
		ImGui::TableSetupColumn("Label", ImGuiTableColumnFlags_WidthStretch, 1);
		ImGui::TableSetupColumn("Detail", ImGuiTableColumnFlags_WidthStretch, 1);
		ImGui::TableSetupColumn("Change", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
		ImGui::TableSetupColumn("Del", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
		//ImGui::TableHeadersRow();

		for (auto &tracker : state.trackerConfigs)
		{
			ImGui::PushID(tracker.id);
			ImGui::TableNextRow();
			ImGui::TableNextColumn();
			ImGui::AlignTextToFramePadding();

			bool select = visState.tracker.selectedID == tracker.id;
			if (ImGui::Selectable("", &select, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap))
			{
				if (visState.target.inspectingSource == 'T' && visState.target.inspectingID == visState.tracker.selectedID)
					visState.resetVisTarget();
				if (visState.tracker.selectedID == tracker.id)
					visState.tracker.selectedID = 0;
				else
					visState.tracker.selectedID = tracker.id;
			}
			if (visState.tracker.selectedID == tracker.id)
			{ // Scroll to item if newly selected, useful if externally selected
				if (newlySelected)
					ImGui::ScrollToItem();
				newlySelected = false;
				if (lastSelected != tracker.id)
					newlySelected = true;
				lastSelected = tracker.id;
			}
			ImGui::SameLine(0, 0);

			ImGui::Text("%d", tracker.id);
			ImGui::TableNextColumn();

			ImGui::Text("'%s'", tracker.label.c_str());
			ImGui::TableNextColumn();

			if (tracker.type == TrackerConfig::TRACKER_TARGET)
				ImGui::Text("Target with %d markers", (int)tracker.calib.markers.size());
			else if (tracker.type == TrackerConfig::TRACKER_MARKER)
				ImGui::Text("Marker of size %.1fmm", tracker.markerSize*1000.0f);
			else if (tracker.type == TrackerConfig::TRACKER_VIRTUAL)
				ImGui::Text("Virtual Tracker (%d)", (int)tracker.virtConfig.ids.size());
			else
			 	ImGui::TextUnformatted("Tracker of unknown type.");

			ImGui::TableNextColumn();

			if (tracker.configDirty || tracker.targetDirty)
			{
				if (BeginIconDropdown(ICON_LA_FILE, "TrkCfg", ImGuiComboFlags_PopupAlignLeft))
				{
					if (ImGui::MenuItem("Reload Tracker Config"))
					{
						std::optional<TrackerConfig> trackerConfig;
						auto error = parseTrackerConfiguration(trackerConfigFolder, tracker.id, trackerConfig);
						if (error) SignalErrorToUser(error.value());
						else if (trackerConfig)
						{
							tracker = trackerConfig.value();
							bool updatedIMU = ServerUpdateTrackerIMU(state, tracker);
							ServerUpdateTrackerConditions(state, tracker, true);
							ServerUpdateTrackerConfig(state, tracker, updatedIMU);
						}
					}
					if (ImGui::MenuItem("Save Tracker Config"))
					{
						auto error = storeTrackerConfiguration(trackerConfigFolder, tracker);
						if (error) SignalErrorToUser(error.value());
					}
					ImGui::EndCombo();
				}
				if (ImGui::BeginItemTooltip())
				{
					ImGui::TextUnformatted("Options to reload/save this tracker only:");
					if (tracker.configDirty)
						ImGui::TextUnformatted("The Tracker Configuration has been changed.");
					if (tracker.targetDirty)
						ImGui::TextUnformatted("The Tracker Calibration has been changed.");
					ImGui::EndTooltip();
				}
			}
			ImGui::TableNextColumn();

			if (CrossButton("Del"))
			{
				delTrackerID = tracker.id;
				delTrackerLabel = tracker.label;
				ImGui::OpenPopup(delTrackerPopupID);
			}
			ImGui::PopID();
		}

		ImGui::EndTable();
	}

	if (BeginPopup(delTrackerPopupID))
	{
		ImGui::Text("Delete tracker '%s' (%d) from disk immediately (No Undo)?", delTrackerLabel.c_str(), delTrackerID);
		if (SaveButton("Delete", SizeWidthDiv2(), true))
		{
			if (visState.target.inspectingID == delTrackerID)
				visState.resetVisTarget(false);
			ServerDeleteTrackerConfig(state, delTrackerID);
			ImGui::CloseCurrentPopup();
		}
		ImGui::SameLine();
		if (ImGui::Button("Cancel", SizeWidthDiv2()))
		{
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndPopup();
	}
	else
	{
		delTrackerID = 0;
		delTrackerLabel.clear();
	}

	auto trackerIt = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
		[&](auto &t){ return t.id == visState.tracker.selectedID; });
	if (trackerIt == state.trackerConfigs.end())
	{
		discardSelection();
		ImGui::EndChild();
		ImGui::End();
		return;
	}
	auto &tracker = *trackerIt;

	if (newlySelected)
		ImGui::SetKeyboardFocusHere();

	if (BeginCollapsingSection("General"))
	{
		bool changed = false;

		ImGui::SetNextItemWidth(LineWidthRemaining());
		changed |= ImGui::InputText("###TrkLabel", &tracker.label);

		BeginLabelledGroup("Role");
		std::array<const char*,4> roleLabel;
		roleLabel[TrackerConfig::ROLE_TRACKER] = "Tracker";
		roleLabel[TrackerConfig::ROLE_HMD] = "HMD";
		roleLabel[TrackerConfig::ROLE_CONTROLLER] = "Controller";
		roleLabel[TrackerConfig::ROLE_CAMERA] = "Camera";
		int roleEnum = tracker.role;
		if (ImGui::Combo("##Role", &roleEnum, roleLabel.data(), roleLabel.size()))
		{
			tracker.role = (TrackerConfig::TrackerRole)roleEnum;
			changed = true;
		}
		ImGui::EndGroup();
		ImGui::SetItemTooltip("Role to use when interfacing with integrations.");

		BeginLabelledGroup("Trigger Conditions");
		std::array<const char*,7> triggerLabels;
		triggerLabels.fill("Invalid State");
		triggerLabels[TrackerConfig::TRIGGER_BY_DEFAULT] = "By Default";
		triggerLabels[TrackerConfig::TRIGGER_ONLY_MANUALLY] = "Only Manually";
		triggerLabels[TrackerConfig::TRIGGER_ON_IMU_CONNECT] = "On IMU Connect";
		triggerLabels[TrackerConfig::TRIGGER_ON_IO_CONNECT] = "On IO Connect";
		triggerLabels[TrackerConfig::TRIGGER_ON_IMU_CONNECT | TrackerConfig::TRIGGER_ON_IO_CONNECT] = "On IMU or IO Connect";
		if (ImGui::BeginCombo("##TrgCond", triggerLabels[tracker.trigger]))
		{
			bool updated = false;
			if (ImGui::Selectable("By Default", tracker.trigger == TrackerConfig::TRIGGER_BY_DEFAULT))
			{
				updated = tracker.trigger != TrackerConfig::TRIGGER_BY_DEFAULT;
				tracker.trigger = TrackerConfig::TRIGGER_BY_DEFAULT;
			}
			if (ImGui::Selectable("Only Manually", tracker.trigger == TrackerConfig::TRIGGER_ONLY_MANUALLY))
			{
				updated = tracker.trigger != TrackerConfig::TRIGGER_ONLY_MANUALLY;
				tracker.trigger = TrackerConfig::TRIGGER_ONLY_MANUALLY;
			}
			bool triggerIMU = tracker.trigger & TrackerConfig::TRIGGER_ON_IMU_CONNECT;
			if (ImGui::Selectable("On IMU Connect", triggerIMU))
			{
				updated = !triggerIMU;
				if (triggerIMU)
					tracker.trigger = (TrackerConfig::TrackerTrigger)((tracker.trigger & TrackerConfig::TRIGGER_FLAG_MASK) & ~TrackerConfig::TRIGGER_ON_IMU_CONNECT);
				else
					tracker.trigger = (TrackerConfig::TrackerTrigger)((tracker.trigger & TrackerConfig::TRIGGER_FLAG_MASK) | TrackerConfig::TRIGGER_ON_IMU_CONNECT);
			}
			bool triggerIO = tracker.trigger & TrackerConfig::TRIGGER_ON_IO_CONNECT;
			if (ImGui::Selectable("On IO Connect", triggerIO))
			{
				updated = !triggerIO;
				if (triggerIO)
					tracker.trigger = (TrackerConfig::TrackerTrigger)((tracker.trigger & TrackerConfig::TRIGGER_FLAG_MASK) & ~TrackerConfig::TRIGGER_ON_IO_CONNECT);
				else
					tracker.trigger = (TrackerConfig::TrackerTrigger)((tracker.trigger & TrackerConfig::TRIGGER_FLAG_MASK) | TrackerConfig::TRIGGER_ON_IO_CONNECT);
			}
			ImGui::EndCombo();
			changed |= updated;
		}
		ImGui::EndGroup();
		ImGui::SetItemTooltip("Conditions to trigger a tracker. After that it is expected to be in the tracking volume and actively searched for.");

		BeginLabelledGroup("Expose Conditions");
		std::array<const char*,3> exposeLabel;
		exposeLabel[TrackerConfig::EXPOSE_BY_DEFAULT] = "By Default";
		exposeLabel[TrackerConfig::EXPOSE_ONCE_TRIGGERED] = "Once Triggered";
		exposeLabel[TrackerConfig::EXPOSE_ONCE_TRACKED] = "Once Tracked";
		int exposeCond = tracker.expose;
		if (ImGui::Combo("##ExpCond", &exposeCond, exposeLabel.data(), exposeLabel.size()))
		{
			tracker.expose = (TrackerConfig::TrackerExpose)exposeCond;
			changed = true;
		}
		ImGui::EndGroup();
		ImGui::SetItemTooltip("Conditions to expose the tracker on IO. After that, external clients can see/connect to the tracker.");

		if (state.isStreaming)
		{ // Could remove these, this can be done in the integrations window and pipeline tracking UI, too
			ImGui::BeginDisabled(tracker.triggered);
			if (ImGui::Button("Trigger Manually", SizeWidthDiv2()))
			{ // Manually trigger tracker and notify pipeline
				ServerUpdateTrackerConditions(state, tracker, false, 1, 0);
			}
			ImGui::EndDisabled();
			ImGui::SameLine();
			ImGui::BeginDisabled(tracker.exposed);
			if (ImGui::Button("Expose Manually", SizeWidthDiv2()))
			{ // Manually expose tracker, CheckTrackingIO will update integrations accordingly
				ServerUpdateTrackerConditions(state, tracker, false, 0, 1);
			}
			ImGui::EndDisabled();
		}

		if (changed)
		{
			tracker.configDirty = true;
			ServerUpdateTrackerConfig(state, tracker);
		}

		EndCollapsingSection();
	}

	auto trackerLabel = [&state](int trackerID, const char* none = nullptr)
	{
		auto trackerIt = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
				[&](auto &t){ return t.id == trackerID; });
		return trackerIt == state.trackerConfigs.end()? (none? none : "None") : trackerIt->label;
	};

	auto targetSelector = [&](const char* label, int &trackerID, const char* noneOption = nullptr)
	{
		bool changed = false;
		if (BeginLabelledCombo(label, trackerLabel(trackerID, noneOption).c_str()))
		{
			if (noneOption && ImGui::Selectable(noneOption, trackerID < 0))
			{
				changed = true;
				trackerID = -1;
			}
			for (const auto &trackerConfig : state.trackerConfigs)
			{
				if (trackerConfig.type != TrackerConfig::TRACKER_TARGET) continue;
				if (!ImGui::Selectable(trackerConfig.label.c_str(), trackerID == trackerConfig.id)) continue;
				changed = true;
				trackerID = trackerConfig.id;
			}
			EndLabelledCombo();
		}
		return changed;
	};

	auto subtrackerSelector = [&](const char* label, int &subtrackerIdx, const std::vector<int> &subtrackers, const char* noneOption = nullptr)
	{
		int trackerID = subtrackerIdx < 0 || subtrackerIdx >= subtrackers.size()? -1 : subtrackers[subtrackerIdx];

		bool changed = false;
		if (BeginLabelledCombo(label, trackerLabel(trackerID, noneOption).c_str()))
		{
			if (noneOption && ImGui::Selectable(noneOption, subtrackerIdx < 0))
			{
				changed = true;
				subtrackerIdx = -1;
			}
			for (int t = 0; t < subtrackers.size(); t++)
			{
				if (!ImGui::Selectable(trackerLabel(subtrackers[t]).c_str(), subtrackerIdx == t)) continue;
				changed = true;
				subtrackerIdx = t;
			}
			EndLabelledCombo();
		}
		return changed;
	};

	auto axisLabel = [](const TrackerAxis axis)
	{
		const char *axisLabel[] = { "X", "Y", "Z", "INVALID" };
		return asprintf_s("Axis %s%s", axis & TrackerAxis::AXIS_SIGN? "-" : "+", axisLabel[axis & TrackerAxis::AXIS_MASK]);;
	};

	auto axisSelector = [&](const char* label, TrackerAxis &axis)
	{
		bool changed = false;
		if (BeginLabelledCombo(label, axisLabel(axis).c_str()))
		{
			for (int s = 0; s <= TrackerAxis::AXIS_SIGN; s += TrackerAxis::AXIS_SIGN)
			{
				for (int a = 0; a < 3; a++)
				{
					TrackerAxis axisOpt = (TrackerAxis)(a | s);
					if (ImGui::Selectable(axisLabel(axisOpt).c_str(), axis == axisOpt))
					{
						changed = true;
						axis = axisOpt;
					}
				}
			}
			EndLabelledCombo();
		}
		return changed;
	};

	if (tracker.type == TrackerConfig::TRACKER_VIRTUAL && BeginCollapsingSection("Virtual Target"))
	{
		bool virtConfigChanged = false;
		auto &config = tracker.virtConfig;

		ImGui::AlignTextToFramePadding();
		ImGui::Text("Subtrackers");
		SameLineTrailing();
		if (PlusButton("AddSubTrk"))
		{
			config.ids.push_back(-1);
			virtConfigChanged = true;
		}
		ImGui::SetItemTooltip("Add a new subtracker entry.");

		if (ImGui::BeginTable("Subtrackers", 2))
		{
			ImGui::TableSetupColumn("Select", ImGuiTableColumnFlags_WidthStretch, 1);
			ImGui::TableSetupColumn("Edit", ImGuiTableColumnFlags_WidthFixed, GetBarWidth(ImGui::GetFrameHeight(), 1));

			for (int i = 0; i < config.ids.size(); i++)
			{
				ImGui::PushID(i); // May technically be used already if last entry was deleted
				ImGui::PushID(config.ids[i]);
				ImGui::TableNextRow();
				ImGui::TableNextColumn();

				ImGui::SetNextItemWidth(LineWidthRemaining());
				virtConfigChanged |= targetSelector("##Tracker", config.ids[i]);

				ImGui::TableNextColumn();

				if (CrossButton("Delete"))
				{
					config.ids.erase(config.ids.begin()+i);
					virtConfigChanged = true;
					i--;
				}
				ImGui::SetItemTooltip("Delete the subtracker entry.");

				ImGui::PopID();
				ImGui::PopID();
			}
			ImGui::EndTable();
		}

		if (ImGui::TreeNode("Position (Center)"))
		{
			ImGui::SeparatorText("Weighted Average Center");
			float defaultWeight = 1;
			config.centerWeights.resize(config.ids.size(), defaultWeight);
			std::vector<float> defaultWeights(config.ids.size(), defaultWeight);
			for (int i = 0; i < config.ids.size(); i++)
			{
				std::string label = asprintf_s("%s###%d", trackerLabel(config.ids[i]).c_str(), i);
				virtConfigChanged |= ScalarProperty<float>(label.c_str(), nullptr, &config.centerWeights[i], &defaultWeight, 0, 100, 0);
			}

			ImGui::SeparatorText("Offset");
			virtConfigChanged |= ScalarFieldsN<float>("##Offset", "mm", 3, config.centerOffset.data(), nullptr, -1000, 1000, 1000, "%.1f");

			ImGui::TreePop();	
		}

		if (ImGui::TreeNode("Rotation (Alignment)"))
		{
			{
				ImGui::SeparatorText("Copy Rotation");
				virtConfigChanged |= subtrackerSelector("Copy From", config.copyRotationFromTracker, config.ids, "Don't Copy");
			}

			ImGui::BeginDisabled(config.copyRotationFromTracker >= 0);

			{
				ImGui::SeparatorText("Copy Axis (Average)");
				SameLineTrailing();
				if (PlusButton("AddAxis"))
				{
					config.copyAxis.sources.push_back({});
					virtConfigChanged = true;
				}

				if (ImGui::BeginTable("CopyAxis", 2))
				{
					ImGui::TableSetupColumn("Select", ImGuiTableColumnFlags_WidthStretch, 1);
					ImGui::TableSetupColumn("Edit", ImGuiTableColumnFlags_WidthFixed, GetBarWidth(ImGui::GetFrameHeight(), 1));

					for (int i = 0; i < config.copyAxis.sources.size(); i++)
					{
						ImGui::PushID(i); // May technically be used already if last entry was deleted
						ImGui::TableNextRow();
						ImGui::TableNextColumn();

						ImGui::SetNextItemWidth(SizeWidthDiv2().x);
						virtConfigChanged |= subtrackerSelector("##Trk", config.copyAxis.sources[i].tracker, config.ids);

						ImGui::SameLine();

						ImGui::SetNextItemWidth(SizeWidthDiv2().x);
						virtConfigChanged |= axisSelector("##Axis", config.copyAxis.sources[i].axis);

						ImGui::TableNextColumn();

						if (CrossButton("Delete"))
						{
							config.copyAxis.sources.erase(config.copyAxis.sources.begin()+i);
							virtConfigChanged = true;
							i--;
						}

						ImGui::PopID();
					}
					ImGui::EndTable();
				}

				ImGui::BeginDisabled(config.copyAxis.sources.empty());
				virtConfigChanged |= axisSelector("Target Axis", config.copyAxis.axis);
				ImGui::EndDisabled();
			}

			{
				ImGui::SeparatorText("Align Axis");

				ImGui::SetNextItemWidth(SizeWidthFull().x);
				virtConfigChanged |= subtrackerSelector("Align Target", config.alignAxis.tracker, config.ids, "Don't Align");

				ImGui::BeginDisabled(config.alignAxis.tracker < 0);
				virtConfigChanged |= axisSelector("Aligned Axis", config.alignAxis.axis);
				ImGui::EndDisabled();
			}

			{
				ImGui::SeparatorText("Manual Up Direction");

				virtConfigChanged |= axisSelector("Up Axis", config.calibrateUp.axis);

				ManualUpCalibrationControl(state, tracker);
			}

			ImGui::EndDisabled();

			ImGui::TreePop();
		}

		if (virtConfigChanged)
		{
			tracker.configDirty = true;
			ServerUpdateTrackerConfig(state, tracker);
		}

		EndCollapsingSection();
	}

	bool showTracking = false;
	if (tracker.type == TrackerConfig::TRACKER_TARGET)
	{
		showTracking = BeginCollapsingSection("Target Calibration");
		SameLineTrailing(ImGui::GetFrameHeight());

		if (visState.target.inspectingID == tracker.id)
		{
			if (IconButton(ICON_LA_EYE_SLASH "###Inspect"))
				visState.resetVisTarget();
		}
		else if (IconButton(ICON_LA_EYE "###Inspect"))
		{
			if (visState.resetVisTarget())
			{
				visState.target.inspectingID = tracker.id;
				visState.target.inspectingIMU = &tracker.imuCalib;
				visState.target.inspectingSource = 'T';
				visState.updateVisTarget();
			}
		}
	}
	if (showTracking)
	{
		static float adjustScale = 1.0f;
		ImGui::SetNextItemWidth(SizeWidthDiv2().x);
		ImGui::InputFloat("##Scale", &adjustScale, 0.0f, 0.0f, "%.8f");
		ImGui::SameLine();
		if (ImGui::Button("Adjust scale", SizeWidthDiv2()))
		{
			LOG(LTargetCalib, LInfo, "Adjusting scale of target '%s' by %f!", tracker.label.c_str(), adjustScale);
			// Update tracker calibration
			TargetCalibration3D calib = tracker.calib;
			for (auto &mk : calib.markers)
				mk.pos *= adjustScale;
			calib.updateMarkers();
			SignalTargetCalibUpdate(tracker.id, calib);
			// Update copy in observation database
			auto obs_lock = state.pipeline.obsDatabase.contextualLock();
			for (auto &tgt : obs_lock->targets)
			{
				if (tgt.trackerID != visState.target.inspectingID) continue;
				for (auto &mk : tgt.markers)
					mk *= adjustScale;
			}
			// Invert value for easy reversal
			adjustScale = 1.0f/adjustScale;
		}

		ImGui::SetNextItemWidth(SizeWidthDiv2().x);
		ImGui::SliderFloat("##ViewAngle", &visState.target.adjViewAngle, -2.0f, 2.0f);
		ImGui::SameLine();
		if (ImGui::Button("Adjust View Angle", SizeWidthDiv2()))
		{
			LOG(LTargetCalib, LInfo, "Adjusting marker view angle of target '%s' by %f!", tracker.label.c_str(), visState.target.adjViewAngle);
			TargetCalibration3D calib = tracker.calib;
			for (auto &mk : calib.markers)
				mk.viewAngle = std::min(1.0f, std::max(-1.0f, mk.viewAngle + visState.target.adjViewAngle));
			calib.updateMarkers();
			visState.target.adjViewAngle = 0;
			// Signal server to update calib
			SignalTargetCalibUpdate(tracker.id, calib);
		}

		if (ImGui::Button("Import OBJ", SizeWidthDiv2()))
		{
			OpenObjImportPopup(loadObjPopupID, tracker.id);
		}
		ImGui::SameLine();
		if (ImGui::Button("Export OBJ", SizeWidthDiv2()))
		{
			std::string tgtPathFmt = asprintf_s("/target_%s_%%d.obj", tracker.label.c_str());
			int tgtPathID = findLastFileEnumeration(temporaryStoreFolder + tgtPathFmt)+1;
			std::string tgtPath = temporaryStoreFolder + asprintf_s(tgtPathFmt.c_str(), tgtPathID);
			auto error = writeTargetObjFile(tgtPath, tracker.label, TargetCalibration3D(tracker.calib));
			if (error) SignalErrorToUser(error.value());
		}
		if (ImGui::BeginItemTooltip())
		{
			ImGui::Text("Export target calibration to '%s' folder as target_%s_X.obj.", temporaryStoreFolder.c_str(), tracker.label.c_str());
			ImGui::TextUnformatted(objImportExportGuide);
			ImGui::EndTooltip();
		}

		ApplyOrientationControl(state, tracker);

		ForwardAlignmentControl(state, tracker);

		EndCollapsingSection();
	}

	if (tracker.type == TrackerConfig::TRACKER_TARGET && BeginCollapsingSection("Detection Config"))
	{
		TargetDetectionConfig defaultConfig = {};
		bool changed = false;

		changed |= BooleanProperty("3D Matching with Triangulations", &tracker.detectionConfig.match3D, &defaultConfig.match3D);
		ImGui::SetItemTooltip("Quick 3D detection, but may not work on targets with primarily flat markers");

		ImGui::BeginDisabled(!tracker.detectionConfig.match3D);
		changed |= ScalarProperty<float>("Match Tolerance", "x", &tracker.detectionConfig.matchTolerance, &defaultConfig.matchTolerance, 0, 100, 0.1f);
		ImGui::SetItemTooltip("A factor to modify the tolerance for match3D. Useful for semi-rigid targets.");
		changed |= ScalarProperty<float>("Marker Uncertainty", "mm", &tracker.detectionConfig.matchUncertainty, &defaultConfig.matchUncertainty, 0, 100, 0.1f, 1000);
		ImGui::SetItemTooltip("Additional uncertainty for markers in match3D. Useful for semi-rigid targets.");
		ImGui::EndDisabled();

		changed |= BooleanProperty("2D Brute-Force Searching", &tracker.detectionConfig.search2D, &defaultConfig.search2D);
		ImGui::SetItemTooltip("Somewhat slow 2D search, may not work on targets with few markers visible at once");

		changed |= BooleanProperty("2D Brute-Force Probing", &tracker.detectionConfig.probe2D, &defaultConfig.probe2D);
		ImGui::SetItemTooltip("2D probing which should work well on all targets, but slower than 2D searching like-for-like\nTune probe number to get optimal speed/detection ratio for each target.");

		ImGui::BeginDisabled(!tracker.detectionConfig.probe2D);
		changed |= ScalarProperty<int>("Probe Count", "", &tracker.detectionConfig.probeCount, &defaultConfig.probeCount, 10, 10000);
		ImGui::SetItemTooltip("Determines the number of rotations probed. A higher number increases processing time, but also increases reliability of detection - up until a point.");
		ImGui::EndDisabled();

		if (changed)
		{
			tracker.configDirty = true;
			ServerUpdateTrackerConfig(state, tracker);
		}

		EndCollapsingSection();
	}

	TrackerInertialCalibRef calibRef = nullptr;
	{
		auto imuCalib_lock = GetState().pipeline.imuCalib.trackerInertialCalibs.contextualRLock();
		auto imuCalibIt = imuCalib_lock->find(visState.tracker.selectedID);
		if (imuCalibIt != imuCalib_lock->end())
			calibRef = imuCalibIt->second;
	}

	bool showInertial = BeginCollapsingSection("IMU Config", calibRef? ImGuiTreeNodeFlags_DefaultOpen : 0);
	if (calibRef)
	{
		SameLineTrailing(ImGui::GetFrameHeight());
		ImGui::TextUnformatted(ICON_LA_SPINNER);
	}
	if (showInertial)
	{
		std::string NoIMULabel = "No IMU";
		auto getIMULabel = [](const IMU &imu)
		{
			return asprintf_s("IMU %s (%d) [%d] - %s", imu.id.string.c_str(), imu.id.driver, imu.index, imu.isFused? "fused" : "raw");
		};
		auto getIMUIdentLabel = [&](const IMUIdent &imu)
		{
			if (imu)
				return asprintf_s("IMU %s (%d)", imu.string.c_str(), imu.driver);
			else
				return NoIMULabel;
		};
		auto updateIMUCalib = [&](IMUIdent ident, IMUCalib calib)
		{
			tracker.imuIdent = ident;
			tracker.imuCalib = calib;
			tracker.configDirty = true;
			// Update pipeline - this update may have come from pipeline, still
			bool updatedIMU = ServerUpdateTrackerIMU(state, tracker);
			ServerUpdateTrackerConditions(state, tracker);
			ServerUpdateTrackerConfig(state, tracker, updatedIMU);
		};
		BeginLabelledGroup("IMU");
		if (ImGui::BeginCombo("##IMUSel", getIMUIdentLabel(tracker.imuIdent).c_str()))
		{
			if (ImGui::Selectable(NoIMULabel.c_str(), !tracker.imuIdent))
			{
				if (tracker.imuIdent)
					updateIMUCalib({}, {});
			}
			for (auto &imu : state.pipeline.record.imus)
			{
				ImGui::PushID(imu->index);
				if (ImGui::Selectable(getIMULabel(*imu).c_str(), imu->id == tracker.imuIdent))
				{
					if (tracker.imuIdent != imu->id)
						updateIMUCalib(imu->id, {});
				}
				ImGui::PopID();
			}
			ImGui::EndCombo();
		}
		ImGui::EndGroup();

		if (calibRef)
		{
			TrackerInertialCalibrationControl(state.pipeline, calibRef);
		}
		else if (tracker.imuIdent)
		{
			if (tracker.imuCalib.orientation.coeffs().hasNaN())
			{
				ImGui::TextUnformatted("IMU not calibrated!");
				ImGui::SetItemTooltip("IMU orientation and offset to optical tracker have to be calibrated.\n"
					"Use the tracker (and/or place it in various static positions) to calibrate.");
			}
			else if (tracker.imuCalib.offset.isZero())
			{
				ImGui::TextUnformatted("IMU partially calibrated!");
				ImGui::SetItemTooltip("IMU orientation to optical tracker is calibrated, but offset is not yet.\n"
					"Keep using the tracker to continue calibration.");
			}
			else
			{
				ImGui::TextUnformatted("IMU fully calibrated!");
				ImGui::SetItemTooltip("IMU orientation and offset to optical tracker have been fully calibrated.");
			}
			SameLineTrailing(ImGui::GetFrameHeight());
			if (CrossButton("##DelCalib"))
			{
				updateIMUCalib(tracker.imuIdent, {});
			}
			ImGui::SetItemTooltip("Reset stored IMU calibration.");
		}

		EndCollapsingSection();
	}

	if (BeginCollapsingSection("Output Settings"))
	{
		const static TrackerOutputConfig defaultConfig = {};
		bool changed = false;

		changed |= BooleanProperty("Always Extrapolate", &tracker.output.extrapolateAlways, &defaultConfig.extrapolateAlways);
		ImGui::BeginDisabled(tracker.output.extrapolateAlways);
		changed |= BooleanProperty("Extrapolate with IMU", &tracker.output.extrapolateWithIMU, &defaultConfig.extrapolateWithIMU);
		ImGui::EndDisabled();

		changed |= ComboProperty("Apply Filter",
			(int*)&tracker.output.applyFiltering, (int*)&defaultConfig.applyFiltering,
			"None\0One Euro Filter\0\0");

		if (tracker.output.applyFiltering == TrackerOutputConfig::ONE_EURO_FILTER)
		{
			auto &params = tracker.output.oneEuroFilter;
			const auto &standard = defaultConfig.oneEuroFilter;
			changed |= ScalarProperty("Pos Freq Cutoff Base", "", &params.posCutoffBase, &standard.posCutoffBase, 0.0f, 100.0f);
			changed |= ScalarProperty("Pos Freq Cutoff Beta", "", &params.posCutoffBeta, &standard.posCutoffBeta, 0.0f, 100.0f);
			changed |= ScalarProperty("Pos Freq Cutoff Delta", "", &params.posCutoffDelta, &standard.posCutoffDelta, 0.0f, 100.0f);
			changed |= ScalarProperty("Rot Freq Cutoff Base", "", &params.rotCutoffBase, &standard.rotCutoffBase, 0.0f, 100.0f);
			changed |= ScalarProperty("Rot Freq Cutoff Beta", "", &params.rotCutoffBeta, &standard.rotCutoffBeta, 0.0f, 100.0f);
			changed |= ScalarProperty("Rot Freq Cutoff Delta", "", &params.rotCutoffDelta, &standard.rotCutoffDelta, 0.0f, 100.0f);
		}

		if (changed)
		{
			tracker.configDirty = true;
			ServerUpdateTrackerConfig(state, tracker);
		}

		EndCollapsingSection();
	}

	bool showVirtCam = BeginCollapsingSection("Virtual Camera");
	if (tracker.isVirtualCamera)
	{
		SameLineTrailing(ImGui::GetFrameHeight());
		bool set = view3D.virtualCameraTrackerID == tracker.id;
		if (set && IconButton(ICON_LA_EYE_SLASH "###VirtCam"))
			view3D.resetVirtualCamera();
		if (!set && IconButton(ICON_LA_EYE "###VirtCam"))
			view3D.setVirtualCamera(tracker);
	}
	if (showVirtCam)
	{
		bool updated = false;
		updated |= BooleanProperty("Use as Virtual Camera", &tracker.isVirtualCamera);
		ImGui::BeginDisabled(!tracker.isVirtualCamera);

		updated |= SliderInput("Field of View", &tracker.cameraFoV, 10.0f, 160.0f);

		updated |= axisSelector("Optical Axis", tracker.cameraOpticalAxis);
		updated |= axisSelector("Upwards Axis", tracker.cameraUpwardsAxis);

		if (updated)
		{
			if (tracker.isVirtualCamera && view3D.virtualCameraTrackerID == tracker.id)
				view3D.setVirtualCamera(tracker);
			else if (view3D.virtualCameraTrackerID == tracker.id)
				view3D.resetVirtualCamera();
			tracker.configDirty = true;
		}

		ImGui::EndDisabled();

		EndCollapsingSection();
	}

	ImGui::EndChild();

	ImGui::End();
}


/**
 * Quick Target Calibration from selected markers
 */

void InterfaceState::StartQuickTargetCalib(float expandRadius)
{
	ServerState &state = GetState();

	// Get current frame
	VisFrameLock visFrame = visState.lockVisFrame(state.pipeline);
	auto frame = *visFrame.frameIt;

	// Collect markers
	std::vector<Eigen::Vector3f> markers;
	if (expandRadius > 0)
	{
		// Consider all, even just triangulated points? Or limit to tracked ones?
		markers.reserve(frame->markers3D.size());
		for (auto &mk : frame->markers3D)
			markers.push_back(mk.pos);
		// Include full cluster they are part of
		float eps = expandRadius;
		auto clusters = dbscan<3,float,int>(markers, eps, state.pipeline.params.cluster.tri3DCluster.minPoints);
		markers.clear();
		int found = 0;
		for (auto &cluster : clusters)
		{
			bool add = std::any_of(cluster.begin(), cluster.end(),
				[&](int p){ return frame->markers3D[p].id > 0 && visState.markers.selectedIDs.contains(frame->markers3D[p].id); });
			if (!add) continue;
			found++;
			for (int p : cluster)
				markers.push_back(frame->markers3D[p].pos);
		}
		if (found > 1)
			SignalErrorToUser(asprintf_s("Expanded to %d clusters!", found));
		LOG(LTargetCalib, LInfo, "Expanded from %d selected markers to %d clusters of %d total markers!",
			(int)visState.markers.selectedIDs.size(), found, (int)markers.size());
	}
	else
	{
		markers.reserve(visState.markers.selectedIDs.size());
		for (auto &mk : frame->markers3D)
			if (mk.id > 0 && visState.markers.selectedIDs.contains(mk.id))
				markers.push_back(mk.pos);
	}
	visState.markers.selectedIDs.clear();

	// Recenter markers
	Eigen::Vector3f COM = Eigen::Vector3f::Zero();
	for (auto &marker : markers)
		COM += marker;
	COM /= markers.size();
	for (auto &marker : markers)
		marker -= COM;

	// Add as new target
	int newID = ++state.maxTrackerID;
	state.trackerConfigs.emplace_back(newID, asprintf_s("New Target %d", newID),
		TargetCalibration3D(markers), TargetDetectionConfig(true, false, false));
	ServerUpdateTrackerConditions(state, GetState().trackerConfigs.back(), true);

	quickCalibTargetID = newID;
	autoOptTarget = true;
	visState.tracker.selectedID = newID;
}

void InterfaceState::UpdateQuickTargetCalib()
{
	if (quickCalibTargetID == 0)
	{
		if (visState.target.inspectingSource == 'Q')
			visState.resetVisTarget();
		return;
	}
	bool open = true;
	ImGui::SetNextWindowSize(ImVec2(0,0), ImGuiCond_Appearing);
	if (!ImGui::Begin("Quick Target Calibration", &open) || !open)
	{
		if (!open) quickCalibTargetID = 0;
		ImGui::End();
		return;
	}

	ServerState &state = GetState();

	auto trackConfig = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
		[&](auto &t){ return t.id == quickCalibTargetID; });
	if (trackConfig == state.trackerConfigs.end())
	{ // Deleted before quick calib guide was completed
		quickCalibTargetID = 0;
		ImGui::End();
		return;
	}
	auto &tracker = *trackConfig;

	bool changed = false;

	ImGui::SetNextItemWidth(LineWidthRemaining());
	changed |= ImGui::InputText("##TrkLabel", &tracker.label);

	if (changed)
	{
		tracker.configDirty = true;
		ServerUpdateTrackerConfig(state, tracker);
	}

	std::size_t frames = 0;
	float meanError = 0;
	{
		auto db_lock = state.pipeline.obsDatabase.contextualRLock();
		auto targetData = std::find_if(db_lock->targets.begin(), db_lock->targets.end(),
			[&](auto &t){ return t.trackerID == quickCalibTargetID; });
		if (targetData != db_lock->targets.end())
		{
			auto &tgt = *targetData;
			frames = tgt.frames.size();
			for (auto &frame : tgt.frames)
				meanError += frame.error;
			meanError /= frames;
			ImGui::Text("%d markers, %d frames, %d samples", (int)trackConfig->calib.markers.size(), (int)tgt.frames.size(), tgt.totalSamples);
			ImGui::Text("%.2fpx error, %d outliers", meanError*PixelFactor, tgt.outlierSamples);
		}
		else
		{
			ImGui::Text("%d markers, no tracking samples for new target to optimise!", (int)trackConfig->calib.markers.size());
			ImGui::Text(" "); // For initial window size estimation
		}
	}

	{
		auto tgtOptLock = state.pipeline.targetCalib.targetOptimisations.contextualRLock();
		auto targetOpt = std::find_if(tgtOptLock->begin(), tgtOptLock->end(),
			[&](auto &t){ return t->targetID == quickCalibTargetID; });
		if (targetOpt != tgtOptLock->end())
		{
			auto &tgt = *targetOpt;
			ImVec2 ButtonSize = ImVec2(std::min(100.0f, SizeWidthDiv3().x), ImGui::GetFrameHeight());
			if (ImGui::Button(tgt->control.stopping()? "Stopping...###Calib" : "Stop###Calib", ButtonSize))
			{
				tgt->control.stop_source.request_stop();
				autoOptTarget = false;
			}
			ImGui::SameLine();
			ImGui::Text("Optimising %d/%d...", tgt->numSteps, tgt->maxSteps);
		}
		else
		{
			bool curCalib = state.pipeline.targetCalib.optPlannedForTargetID != 0;
			bool autoCalib = !curCalib && autoOptTarget && frames > 1000 && (frames < 1100 || meanError > 0.2f*PixelSize);
			ImGui::BeginDisabled(curCalib);
			if (ImGui::Button("Optimise Target Calib###Calib", SizeWidthFull()) || autoCalib)
				state.pipeline.targetCalib.optPlannedForTargetID = quickCalibTargetID;
			ImGui::EndDisabled();
		}
	}

	if (visState.target.inspectingID == quickCalibTargetID)
	{
		if (ImGui::Button("Stop Inspecting###Inspect", SizeWidthFull()))
			visState.resetVisTarget();
	}
	else if (ImGui::Button("Inspect Target Calib", SizeWidthFull()))
	{
		if (visState.resetVisTarget())
		{
			visState.target.inspectingCalib = tracker.calib;
			visState.target.inspectingID = quickCalibTargetID;
			visState.target.inspectingSource = 'Q';
			visState.updateVisTarget(); // NOTE: Locks state.pipeline.obsDatabase
		}
	}

	if (ImGui::Button("Show Tracker Config", SizeWidthFull()))
	{
		visState.tracker.selectedID = quickCalibTargetID;
		windows[WIN_TRACKERS].open = true;
		ImGui::SetWindowFocus(windows[WIN_TRACKERS].title.c_str());
	}

	if (IconButton(ICON_LA_TRASH "##Delete"))
	{
		if (visState.target.inspectingID == quickCalibTargetID)
			visState.resetVisTarget(false);
		ServerDeleteTrackerConfig(state, quickCalibTargetID);
		quickCalibTargetID = 0;
	}
	ImGui::SameLine();
	if (SaveButton("Save Tracker Config", SizeWidthRemaining(), tracker.configDirty || tracker.targetDirty))
	{
		auto error = storeTrackerConfigurations(trackerConfigFolder, state.trackerConfigs);
		if (error) SignalErrorToUser(error.value());
	}

	ImGui::End();
}


/**
 * Quick Actions For Trackers
 */

void InterfaceState::ManualUpCalibrationControl(ServerState &state, TrackerConfig &tracker, bool showPin)
{ // Manual up vector alignment for virtual trackers
	if (quickActions.type == ACTION_VIRT_CALIB_UP_VECTOR)
	{
		if (!state.isStreaming)
			quickActions.type = ACTION_NONE; // Stopped streaming
		else if (state.pipeline.frameNum < quickActions.startFrame)
			quickActions.type = ACTION_NONE; // Restarted streaming
		else if (sclock::now() > quickActions.startTime + std::chrono::seconds(4))
			quickActions.type = ACTION_NONE; // Timeout, UI for that tracker was inactive
	}

	if (quickActions.type == ACTION_VIRT_CALIB_UP_VECTOR && quickActions.trackerID == tracker.id)
	{ // Action currently active
		auto startTime = quickActions.startTime + std::chrono::seconds(3);
		ImGui::AlignTextToFramePadding();
		ImGui::Text("Calibrating up direction in %.1f seconds...", dtS(sclock::now(), startTime));
		if (sclock::now() > startTime)
		{
			quickActions.type = ACTION_NONE;
			tracker.virtConfig.calibrateUp.trigger = true;
			ServerUpdateTrackerConfig(state, tracker);
			tracker.virtConfig.calibrateUp.trigger = false;
		}
		return;
	}

	float width = LineWidthRemaining();
	width -= ImGui::GetStyle().ItemSpacing.x + ImGui::GetFrameHeight();
	if (showPin) width -= ImGui::GetStyle().ItemSpacing.x + ImGui::GetFrameHeight();

	ImGui::BeginDisabled(!state.isStreaming || quickActions.type != ACTION_NONE);
	if (ImGui::Button("Manually Align Up Direction", ImVec2(width,0)))
	{
		quickActions.type = ACTION_VIRT_CALIB_UP_VECTOR;
		quickActions.trackerID = tracker.id;
		quickActions.startTime = sclock::now();
		quickActions.startFrame = state.pipeline.frameNum;
	}
	ImGui::EndDisabled();

	ImGui::SameLine();
	if (CrossButton("ClearAlign"))
	{
		tracker.virtConfig.calibrateUp.clear = true;
		ServerUpdateTrackerConfig(state, tracker);
		tracker.virtConfig.calibrateUp.clear = false;
	}
	ImGui::SetItemTooltip("Clear any manually calibrated up direction.");

	if (showPin)
	{
		ImGui::SameLine();
		if (IconButton(tracker.pins.alignUpVector? ICON_LA_DOT_CIRCLE "###AlignUp" : ICON_LA_CIRCLE "###AlignUp"))
		{
			tracker.pins.alignUpVector = !tracker.pins.alignUpVector;
			tracker.configDirty = true;
		}
		ImGui::SetItemTooltip("Pin action to tracker UI in pipeline when selected.");
	}
}

static bool ApplyOrientation(ServerState &state, TrackerConfig &tracker, FrameNum startFrame)
{
	auto frames = state.pipeline.record.frames.getView();
	if (startFrame < frames.beginIndex() || startFrame+100 > frames.endIndex())
	{ // Unexpected lack of frame data
		SignalErrorToUser("Frames are unexpectedly not available anymore!");
		return false;
	}

	Matrix3<double> accum = Matrix3<double>::Zero();
	int samples = 0;
	for (auto frame = frames.pos(startFrame); frame.index() < frames.endIndex() && samples < 100; frame++)
	{
		auto &trackers = frame->get()->trackers;
		auto trackRecord = std::find_if(trackers.begin(), trackers.end(),
			[&](auto &t){ return t.id == tracker.id; });
		if (trackRecord == trackers.end() || !trackRecord->result.isTracked())
			continue;
		accum += trackRecord->pose.filtered.rotation().cast<double>();
		samples++;
	}
	if (samples < 80)
	{
		SignalErrorToUser(asprintf_s("Only found %d tracked frames of tracker '%s'!\n"
			"Ensure you are tracking, the tracker is well visible,\n"
			"and you aren't dropping an excessive number of frames.",
			samples, tracker.label.c_str()));
		return false;
	}

	// Average rotation (and ensure it really is a rotation matrix)
	Eigen::Matrix3f restRot = (accum / samples).cast<float>();
	auto svd = restRot.jacobiSvd<Eigen::ComputeFullU | Eigen::ComputeFullV>();
	restRot = svd.matrixU() * svd.matrixV().transpose();

	LOG(LTargetCalib, LInfo, "Adjusting target orientation of tracker '%s' to align with current pose!", tracker.label.c_str());
	TargetCalibration3D calib = tracker.calib;
	for (auto &mk : calib.markers)
	{
		mk.pos = restRot * mk.pos;
		mk.nrm = restRot * mk.nrm;
	}
	calib.updateMarkers();
	// Signal server to update calib
	SignalTargetCalibUpdate(tracker.id, calib);
	// Due to sudden change in calibration tracking will likely get lost, but hard to interfere
	return true;
}

void InterfaceState::ApplyOrientationControl(ServerState &state, TrackerConfig &tracker, bool showPin)
{ // Apply tracked orientation to target calibration
	if (quickActions.type == ACTION_TARGET_APPLY_ORIENTATION)
	{
		if (!state.isStreaming)
			quickActions.type = ACTION_NONE; // Stopped streaming
		else if (state.pipeline.frameNum < quickActions.startFrame)
			quickActions.type = ACTION_NONE; // Restarted streaming
		else if (state.pipeline.frameNum >= quickActions.startFrame + 200)
			quickActions.type = ACTION_NONE; // Timeout, UI for that tracker was inactive
	}

	if (quickActions.type == ACTION_TARGET_APPLY_ORIENTATION && quickActions.trackerID == tracker.id)
	{ // Action is active
		ImGui::AlignTextToFramePadding();
		ImGui::Text("Collecting tracked orientation samples...");
		if (state.pipeline.frameNum >= quickActions.startFrame + 100)
		{
			quickActions.type = ACTION_NONE;
			ApplyOrientation(state, tracker, quickActions.startFrame);
		}
		return;
	}

	float width = LineWidthRemaining();
	if (showPin) width -= ImGui::GetStyle().ItemSpacing.x + ImGui::GetFrameHeight();

	ImGui::BeginDisabled(!state.isStreaming || quickActions.type != ACTION_NONE);
	if (ImGui::Button("Apply current orientation", ImVec2(width,0)))
	{
		quickActions.type = ACTION_TARGET_APPLY_ORIENTATION;
		quickActions.trackerID = tracker.id;
		quickActions.startTime = sclock::now();
		quickActions.startFrame = state.pipeline.frameNum;
	}
	ImGui::EndDisabled();
	ImGui::SetItemTooltip("Place the tracker so that it is level with the floor.\n"
		"This button will sample that orientation and apply it.\n"
		"The forward axis is not clearly defined.");

	if (showPin)
	{
		ImGui::SameLine();
		if (IconButton(tracker.pins.applyOrientation? ICON_LA_DOT_CIRCLE "###PinOrient" : ICON_LA_CIRCLE "###PinOrient"))
		{
			tracker.pins.applyOrientation = !tracker.pins.applyOrientation;
			tracker.configDirty = true;
		}
		ImGui::SetItemTooltip("Pin action to tracker UI in pipeline when selected.");
	}
}

static bool AlignForwardMovement(ServerState &state, TrackerConfig &tracker, FrameNum startFrame)
{
	auto frames = state.pipeline.record.frames.getView();
	if (startFrame < frames.beginIndex() || state.pipeline.frameNum >= frames.endIndex())
	{ // Unexpected lack of frame data
		SignalErrorToUser("Frames are unexpectedly not available anymore!");
		return false;
	}
	auto first = frames.pos(startFrame), last = frames.pos(state.pipeline.frameNum);
	Eigen::Vector3f firstPos, lastPos;
	Eigen::Matrix3f firstRot, lastRot;

	bool allTracked = true;
	for (auto frame = first; frame != last; frame++)
	{
		auto &trackers = frame->get()->trackers;
		auto trackRecord = std::find_if(trackers.begin(), trackers.end(),
			[&](auto &t){ return t.id == tracker.id; });
		if (trackRecord == trackers.end() || !trackRecord->result.isTracked())
		{
			allTracked = false;
			continue;
		}
		if (frame.index() == startFrame)
		{
			firstPos = trackRecord->pose.filtered.translation();
			firstRot = trackRecord->pose.filtered.rotation();
		}
		else
		{
			lastPos = trackRecord->pose.filtered.translation();
			lastRot = trackRecord->pose.filtered.rotation();
		}
	}
	if (!allTracked)
	{
		SignalErrorToUser(asprintf_s("Tracker '%s' wasn't fully tracked during movement!\n"
			"Please ensure the tracker is well visible and retry.",
			tracker.label.c_str()));
		return false;
	}

	// TODO: Detect and average wait at first and last position
	// Stop using time to determine start and end, use detection of movement
	// Then take more accurate measurement of first and last by averaging periods of no movement

	Eigen::Vector3f forwardMovement = lastPos - firstPos;
	//forwardMovement.z() = 0; // Disregard any vertical movement, that can be calibrated another way

	// Average rotation (and ensure it really is a rotation matrix)
	Eigen::Matrix3f forwardRot = (firstRot + lastRot) / 2;
	auto svd = forwardRot.jacobiSvd<Eigen::ComputeFullU | Eigen::ComputeFullV>();
	forwardRot = svd.matrixU() * svd.matrixV().transpose();

	// Bring movement direction into tracker space
	Eigen::Vector3f newForwardAxis = forwardRot.transpose() * forwardMovement;

	// Original forward axis to modify
	Eigen::Vector3f forwardAxis = Eigen::Vector3f::UnitY();

	// Correction from observed to desired forward axis
	Eigen::Quaternionf corrRot = Eigen::Quaternionf::FromTwoVectors(newForwardAxis, forwardAxis);

	LOG(LTargetCalib, LInfo, "Adjusting target orientation of tracker '%s' to align with forward axis given by movement!", tracker.label.c_str());
	TargetCalibration3D calib = tracker.calib;
	for (auto &mk : calib.markers)
	{
		mk.pos = corrRot * mk.pos;
		mk.nrm = corrRot * mk.nrm;
	}
	calib.updateMarkers();
	// Signal server to update calib
	SignalTargetCalibUpdate(tracker.id, calib);
	// Due to sudden change in calibration tracking will likely get lost, but hard to interfere
	return true;
}

void InterfaceState::ForwardAlignmentControl(ServerState &state, TrackerConfig &tracker, bool showPin)
{ // Align forward axis of target calibration to forward movement
	if (quickActions.type == ACTION_TARGET_FORWARD_ALIGNMENT)
	{
		if (!state.isStreaming)
			quickActions.type = ACTION_NONE; // Stopped streaming
		else if (dtS(quickActions.startTime, sclock::now()) > 10)
			quickActions.type = ACTION_NONE; // Timeout
		else if (quickActions.startFrame != 0)
		{ // Already started collection
			if (state.pipeline.frameNum < quickActions.startFrame)
				quickActions.type = ACTION_NONE; // Restarted streaming
		}
	}
	if (quickActions.type == ACTION_TARGET_FORWARD_ALIGNMENT && quickActions.trackerID == tracker.id)
	{ // Action is active
		auto startTime = quickActions.startTime + std::chrono::seconds(3);
		auto endTime = quickActions.startTime + std::chrono::seconds(6);
		ImGui::AlignTextToFramePadding();
		if (sclock::now() < startTime)
			ImGui::Text("Start forward movement in %.1f seconds...", dtS(sclock::now(), startTime));
		else
		{
			ImGui::Text("Stop forward movement in %.1f seconds...", dtS(sclock::now(), endTime));
			if (quickActions.startFrame == 0)
				quickActions.startFrame = state.pipeline.frameNum;

			if (sclock::now() > endTime)
			{
				quickActions.type = ACTION_NONE;
				AlignForwardMovement(state, tracker, quickActions.startFrame);
			}
		}
		return;
	}

	float width = LineWidthRemaining();
	if (showPin) width -= ImGui::GetStyle().ItemSpacing.x + ImGui::GetFrameHeight();

	ImGui::BeginDisabled(!state.isStreaming || quickActions.type != ACTION_NONE);
	if (ImGui::Button("Align with forward movement", ImVec2(width,0)))
	{
		quickActions.type = ACTION_TARGET_FORWARD_ALIGNMENT;
		quickActions.trackerID = tracker.id;
		quickActions.startTime = sclock::now();
		quickActions.startFrame = 0;
	}
	ImGui::EndDisabled();
	ImGui::SetItemTooltip("Place the tracker so that it is level with the floor.\n"
		"This button will sample that orientation and apply it.\n"
		"The forward axis is not clearly defined.");

	if (showPin)
	{
		ImGui::SameLine();
		if (IconButton(tracker.pins.forwardAlignment? ICON_LA_DOT_CIRCLE "###PinForward" : ICON_LA_CIRCLE "###PinForward"))
		{
			tracker.pins.forwardAlignment = !tracker.pins.forwardAlignment;
			tracker.configDirty = true;
		}
		ImGui::SetItemTooltip("Pin action to tracker UI in pipeline when selected.");
	}
}

void InterfaceState::TrackerInertialCalibrationControl(PipelineState &pipeline, TrackerInertialCalibRef &calibRef)
{
	auto calib_lock = calibRef->contextualLock();
	ImGui::AlignTextToFramePadding();
	if (calib_lock->phase == IMU_CALIB_DONE)
		ImGui::Text("Completed Inertial Calibration:");
	else
		ImGui::Text("Ongoing Inertial Calibration:");
	SameLineTrailing(ImGui::GetFrameHeight());
	ImGui::BeginDisabled(calib_lock->optimisation != nullptr);
	if (RetryButton("##DelCalib"))
	{
		calib_lock->phase = IMU_CALIB_ALIGNMENT;
		calib_lock->calib = {};
		calib_lock->samples.clear();
		calib_lock->samplingAlignment = false;
		calib_lock->samplingOptimisation = false;
	}
	ImGui::SetItemTooltip("Reset ongoing IMU calibration.\nRestart with alignment, but keep optimisation samples.");
	ImGui::EndDisabled();
	if (calib_lock->phase == IMU_CALIB_ALIGNMENT)
	{
		ImGui::Checkbox("##Auto", &calib_lock->autoCalib);
		ImGui::SameLine();
		ImGui::Text("Collecting Alignment Samples: %d...", (int)calib_lock->samples.size());
	}
	else
	{
		ImGui::AlignTextToFramePadding();
		ImGui::Text("Optimisation Data: %d frames over %d spans", (int)calib_lock->obsTarget.frames.size(), (int)calib_lock->obsTarget.frameSpans.size());
		SameLineTrailing(ImGui::GetFrameHeight());
		if (CrossButton("##DelSamples"))
		{
			calib_lock->samplingOptimisation = false;
			calib_lock->obsTarget.frames.clear();
			calib_lock->obsTarget.frameSpans.clear();
			calib_lock->obsTarget.totalSamples = 0;
			calib_lock->obsTarget.outlierSamples = 0;
		}
		ImGui::SetItemTooltip("Delete currently collected optimisation samples.");

		ImGui::Checkbox("##Auto", &calib_lock->autoCalib);
		ImGui::SameLine();
		if (calib_lock->optimisation)
		{
			ImVec2 ButtonSize = ImVec2(std::min(100.0f, SizeWidthDiv3().x), ImGui::GetFrameHeight());
			ImGui::BeginDisabled(calib_lock->optimisation->stop.stop_requested());
			if (ImGui::Button(calib_lock->optimisation->stop.stop_requested()? "Stopping...###Calib" : "Stop###Calib", ButtonSize))
			{
				calib_lock->autoCalib = false;
				calib_lock->optimisation->stop.request_stop();
			}
			ImGui::SameLine();
			if (calib_lock->optimisation->stop.stop_requested())
				ImGui::Text("Stopping...");
			else
				ImGui::Text("Optimising Step %d...", calib_lock->optimisation->numSteps);
			ImGui::EndDisabled();
		}
		else if (ImGui::Button("Start Optimisation###Calib", SizeWidthRemaining()))
		{
			auto unlock = calib_lock.scopedUnlock();
			handleInertialCalibration(pipeline, calibRef, IMU_CALIB_START_OPT, pipeline.params.inertial);
		}
	}
}


/**
 * OBJ Import Flow
 */

const static float defaultMarkerFoV = 145, defaultMarkerSize = 6;
struct MarkerParams
{
	float markerFoV = defaultMarkerFoV, markerSize = defaultMarkerSize;
};
static struct
{
	int trackerID = 0;
	bool markerMerge = true;
	std::string path;
	bool requireReload;
	std::map<std::string, TargetCalibration3D> groups;
	std::string groupSelected;
	std::map<std::string, MarkerParams> groupParams;
} loadObj;

static void OpenObjImportPopup(ImGuiID popup, int trackerID)
{
	loadObj.trackerID = trackerID;
	loadObj.requireReload = true;
	ImGui::OpenPopup(popup);
}

static void HandleObjImportObj(ImGuiID popup)
{
	ImGui::SetNextWindowSize(ImVec2(30*ImGui::GetFontSize(), -1), ImGuiCond_Appearing);
	if (!BeginPopup(popup))
		return;
	ServerState &state = GetState();

	ImGui::AlignTextToFramePadding();
	if (std::filesystem::path(loadObj.path).has_filename())
		ImGui::Text("%s", std::filesystem::path(loadObj.path).filename().generic_string().c_str());
	else
		ImGui::Text("%s", loadObj.path.c_str());
	ImGui::SetItemTooltip("%s", loadObj.path.c_str());
	SameLineTrailing(SizeWidthDiv4().x + ImGui::GetStyle().ItemSpacing.x + ImGui::GetFrameHeight());
	if (ImGui::Button("Select", SizeWidthDiv4()))
	{
		threadPool.push([](int id)
		{
			NFD_Context context{};
			if (!context) return;

			const int filterLen = 1;
			nfdfilteritem_t filterList[filterLen] = {
				{"Object Target", "obj"},
			};
			nfdchar_t *outPath;
			std::string defPath = std::filesystem::absolute(temporaryStoreFolder).string();
			nfdopendialogu8args_t args;
			args.filterList = filterList;
			args.filterCount = filterLen;
			args.defaultPath = defPath.c_str();
			ConvertGLFWHandleToNFD(GetUI().glfwWindow, &args.parentWindow);
			nfdresult_t result = NFD_OpenDialogU8_With(&outPath, &args);
			if (result == NFD_OKAY)
			{
				loadObj.path = outPath;
				loadObj.requireReload = true;
				NFD_FreePath(outPath);
			}
			else if (result == NFD_ERROR)
			{
				SignalErrorToUser(asprintf_s("Failed to use File Picker: %s", NFD_GetError()));
			}
			GetUI().RequestUpdates();
		});
	}
	ImGui::SameLine();
	if (RetryButton("Reload"))
	{
		loadObj.requireReload = true;
	}
	ImGui::SetItemTooltip("Reload the object file.");

	if (loadObj.trackerID != 0)
	{
		BooleanProperty("Retain Existing Parameters", &loadObj.markerMerge, nullptr);
		ImGui::SetItemTooltip("If the loaded target is broadly the same target (e.g. after manually aligning it externally),\n"
			"then you may want to keep existing learned parameters such as marker view angles.\n"
			"This will also work with minor modifications of markers or addition of new markers.");
	}

	if (loadObj.requireReload && !loadObj.path.empty())
	{
		loadObj.requireReload = false;
		loadObj.groups.clear();
		auto error = parseTargetObjFile(loadObj.path, loadObj.groups, defaultMarkerFoV, defaultMarkerSize, false);
		if (error)
			SignalErrorToUser(error.value());

		// Keep params only if groups match
		for (auto &group : loadObj.groupParams)
		{
			if (loadObj.groups.contains(group.first)) continue;
			loadObj.groupParams.clear();
			break;
		}
		if (!loadObj.groupParams.contains(loadObj.groupSelected))
			loadObj.groupSelected = "";
		if (loadObj.groupParams.empty())
		{
			for (auto &group : loadObj.groups)
			{
				if (group.first.empty() || group.first == "Base" || group.first == "off" || group.first == "(null)" || group.first == "None")
					continue;
				loadObj.groupParams.emplace(group.first, MarkerParams{});
				loadObj.groupSelected = group.first;
			}
		}
	}
	if (!loadObj.groups.empty())
	{
		std::string editing;
		ImGui::Text("Groups:");
		for (auto &group : loadObj.groups)
		{
			ImGui::PushID(group.first.c_str());
			bool enabled = loadObj.groupParams.contains(group.first);
			if (ImGui::Checkbox("##enabled", &enabled))
			{
				if (enabled)
					loadObj.groupParams.emplace(group.first, MarkerParams{});
				else
					loadObj.groupParams.erase(group.first);
			}
			ImGui::SameLine();
			std::string label = asprintf_s("%s (%d faces)", group.first.c_str(), (int)group.second.markers.size());
			if (ImGui::Selectable(label.c_str(), loadObj.groupSelected == group.first, ImGuiSelectableFlags_SpanAvailWidth | ImGuiSelectableFlags_NoAutoClosePopups))
				loadObj.groupSelected = group.first;
			if (enabled && loadObj.groupSelected == group.first)
				editing = loadObj.groupSelected;
			ImGui::PopID();
		}
		if (!editing.empty())
		{
			auto &editParams = loadObj.groupParams[editing];
			ScalarProperty("Marker FoV", "°", &editParams.markerFoV, &defaultMarkerFoV, 0.0f, 360.0f);
			ScalarProperty("Marker Size", "mm", &editParams.markerSize, &defaultMarkerSize, 0.1f, 100.0f);
		}
	}

	ImGui::TextUnformatted(objImportExportGuide);

	if (ImGui::Button("Cancel", SizeWidthDiv2()))
		ImGui::CloseCurrentPopup();
	ImGui::SameLine();
	ImGui::BeginDisabled(loadObj.groups.empty() || loadObj.groupParams.empty());
	if (ImGui::Button(loadObj.trackerID == 0? "Load as New" : "Load and Overwrite", SizeWidthDiv2()))
	{
		TargetCalibration3D target;
		for (auto &group : loadObj.groups)
		{ // Add all selected group faces as markers
			if (!loadObj.groupParams.contains(group.first)) continue;
			auto &params = loadObj.groupParams[group.first];
			float viewAngle = std::cos(params.markerFoV/360*PI);
			target.markers.reserve(target.markers.size() + group.second.markers.size());
			for (auto &marker : group.second.markers)
			{
				marker.size = params.markerSize/1000;
				marker.viewAngle = viewAngle;
				target.markers.push_back(marker);
			}
		}
		target.updateMarkers();
		if (loadObj.trackerID != 0 && loadObj.markerMerge)
		{ // Copy existing learned marker parameters
			auto trackerIt = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
				[&](auto &t){ return t.id == loadObj.trackerID; });
			if (trackerIt == state.trackerConfigs.end())
			{
				SignalErrorToUser(asprintf_s("Could not find tracker by ID %d to import markers into! Added as new.", loadObj.trackerID));
				loadObj.trackerID = 0;
			}
			else
			{
				auto &refCalib = trackerIt->calib;
				auto &params = state.pipeline.targetCalib.params.assembly;

				// Prepare interface for target detection
				std::vector<MarkerObservation> markers;
				markers.reserve(refCalib.markers.size());
				for (const auto &mk : refCalib.markers)
					markers.emplace_back(mk.pos, params.alignPointError/1000);
				std::vector<int> indices(markers.size());
				std::iota(indices.begin(), indices.end(), 0);

				// Match markers between the two targets
				auto match = detectTarget3D(target, markers, indices,
					Detection3DConfig(params.alignPointSigma, params.alignPoseSigma, false));

				// Copy marker parameters for matched markers
				for (int m = 0; m < match.pointMap.size(); m++)
				{
					if (match.pointMap[m] < 0) continue;
					auto &mkRef = refCalib.markers[m];
					auto &mkLoad = target.markers[match.pointMap[m]];
					mkLoad.size = mkRef.size;
					mkLoad.viewAngle = mkRef.viewAngle;
				}
			}
			SignalTargetCalibUpdate(loadObj.trackerID, target);
		}
		if (loadObj.trackerID != 0 && !loadObj.markerMerge)
		{ // Replace existing
			SignalTargetCalibUpdate(loadObj.trackerID, target);
		}
		if (loadObj.trackerID == 0)
		{ // Import as new target
			int newID = ++state.maxTrackerID;
			std::string label = loadObj.groupParams.contains(loadObj.groupSelected)? loadObj.groupSelected : loadObj.groupParams.begin()->first;
			state.trackerConfigs.emplace_back(newID, label, std::move(target), TargetDetectionConfig());
			ServerUpdateTrackerConditions(GetState(), GetState().trackerConfigs.back(), true);
		}
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndDisabled();
	ImGui::EndPopup();
}