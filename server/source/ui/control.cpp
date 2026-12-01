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
#include "config.hpp"
#include "sideline/recording.hpp"
#include "device/tracking_camera.hpp"

#include "imgui/imgui_custom.hpp"
#include "imgui/imgui_onDemand.hpp"

#include "io/c3d.hpp"

#include "util/debugging.hpp" // Provide controls here, even if it's not technically restricted to simulation mode

#include "ctpl/ctpl.hpp"
extern ctpl::thread_pool threadPool;

#include "ui/util/nfd.hpp"

#include <filesystem>

static std::shared_ptr<FrameRecord> GetFrameByNum(ServerState &state, FrameNum num)
{
	{ // Try current record
		auto framesRecord = state.pipeline.record.frames.getView();
		if (num < framesRecord.size() && framesRecord[num])
			return framesRecord[num];
	}
	{ // Try stored record
		auto framesStored = state.sideline.record.frames.getView();
		if (num < framesStored.size() && framesStored[num])
			return framesStored[num];
	}
	return nullptr;
}

void InterfaceState::UpdateControl(InterfaceWindow &window)
{
	if (!window.open)
		return;
	if (!ImGui::Begin(window.title.c_str(), &window.open))
	{
		ImGui::End();
		return;
	}
	ServerState &state = GetState();
	PipelineState &pipeline = state.pipeline;
	SidelineState &sideline = state.sideline;

	if (state.mode == MODE_Device)
	{
		ImGui::Text("Frame %" PRId64, GetState().pipeline.frameNum.load());
	}
	else if (state.mode == MODE_Simulation || state.mode == MODE_Replay)
	{
		auto &advance = sideline.advance;

		{
			ImGui::AlignTextToFramePadding();
			if (state.mode == MODE_Replay)
				ImGui::Text("Replaying Frame %" PRId64 " / %" PRIu64, GetState().pipeline.frameNum.load()+1, GetState().sideline.recording.frames);
			else if (state.mode == MODE_Simulation)
				ImGui::Text("Simulating Frame %" PRId64, GetState().pipeline.frameNum.load());
			SameLineTrailing(SizeWidthDiv3().x);

			ImGui::BeginGroup();
			if (advance.timing < 0 || advance.timing >= SidelineState::ADV_MAX)
				advance.timing = SidelineState::ADV_NORMAL;
			const char *icon = std::array{ ICON_LA_ANGLE_RIGHT, ICON_LA_CARET_RIGHT, ICON_LA_ANGLE_DOUBLE_RIGHT }[advance.timing];
			const char *label = std::array{ "Normal", "Realtime", "Quickly" }[advance.timing];
			if (IconButton(icon))
				advance.timing = (SidelineState::AdvanceTiming)((advance.timing+1) % SidelineState::ADV_MAX);
			ImGui::SameLine();
			ImGui::AlignTextToFramePadding();
			ImGui::Text("%s", label);
			ImGui::EndGroup();
		}

		{
			bool advancing = advance.mode.load() != 0;
			if (ImGui::Button(advancing? "Halt##Halt" : "Continue##Halt", SizeWidthDiv3()))
			{
				advancing = !advancing;
				if (advancing)
				{ // Continue freely (-1) or limited steps (positive integers)
					advance.mode = -1;
					advance.mode.notify_all();
					visState.frame.visFocused = false;
				}
				else
				{ // Halt
					advance.mode = 0;
				}
			}
			ImGui::SameLine();
			ImGui::BeginDisabled(advancing || !state.isStreaming);
			if (ImGui::Button("+1", SizeWidthDiv3_Div2()))
			{
				advance.mode = 1;
				advance.mode.notify_all();
				visState.frame.visFocused = false;
			}
			ImGui::SameLine();
			if (ImGui::Button("+10", SizeWidthDiv3_Div2()))
			{
				advance.mode = 10;
				advance.mode.notify_all();
				visState.frame.visFocused = false;
			}
			ImGui::SameLine();
			if (state.mode == MODE_Replay)
			{ // Show Replay-Specific control
				if (ImGui::Button("Next Image", SizeWidthDiv3()))
				{
					advance.mode = -2;
					advance.mode.notify_all();
					visState.frame.visFocused = false;
				}
			}
			ImGui::EndDisabled();

			ImGui::BeginDisabled(dbg_isBreaking);
			if (state.mode == MODE_Simulation)
			{ // Show Restart here in place of Next Image in Simulation mode, next line is omitted
				if (ImGui::Button("Restart", SizeWidthDiv3()))
				{ // Stop and Start Streaming to restart
					StopStreaming(state);
					StartStreaming(state);
				}
			}
			ImGui::EndDisabled();
		}

		ImGui::BeginDisabled(dbg_isBreaking);
		if (state.mode == MODE_Replay)
		{ // Show Restart and Replay-specific jump control
			ImGui::BeginDisabled(!state.isStreaming);
			if (ImGui::Button("Restart", SizeWidthDiv3()))
			{ // Stop and Start Streaming to restart
				StopStreaming(state);
				StartStreaming(state);
			}
			ImGui::EndDisabled();

			ImGui::SameLine();
			ImGui::BeginDisabled(!state.isStreaming);
			if (ImGui::Button("Jump To", SizeWidthDiv3()))
			{
				// Stop advancing replay
				int prevState = advance.mode;
				advance.mode = 0;
				advance.waiting.wait(false);
				// Jump to frame after last frame has been processed
				std::shared_ptr<FrameRecord> frame = GetFrameByNum(state, visState.frame.focusedNum);
				if (frame)
					AdoptFrameRecordState(pipeline, *frame);
				// Continue advancing
				advance.mode = prevState;
				advance.mode.notify_all();
			}
			ImGui::EndDisabled();
			ImGui::SameLine();
			ImGui::SetNextItemWidth(SizeWidthDiv3().x);
			ImGui::InputScalar("##Frame", ImGuiDataType_U32, &visState.frame.focusedNum);
		}
		ImGui::EndDisabled();

		bool showDebug = ImGui::CollapsingHeader("Debug / Tooling");

		if (showDebug)
		{
			ImGui::AlignTextToFramePadding();
			ImGui::Text("Detection");
			ImGui::SameLine();
			ImGui::Checkbox("Copy", &sideline.copyDetectionsFromStored);
			ImGui::SetItemTooltip("Disables actual detection routines and instead copies detection from stored tracking results.\n"
				"This may significantly speed up testing if detection is assumed to behave the same.\n"
				"NOTE: Interpret the results carefully, whether only copying detections or also tracked.");
			ImGui::SameLine();
			ImGui::BeginDisabled(!sideline.copyDetectionsFromStored);
			ImGui::Checkbox("Tracked", &sideline.copyAlsoFromTracked);
			ImGui::SetItemTooltip("Don't just copy detections, but also reinstate from a tracked state in stored recorss\n."
				"NOTE: This may not result in a stable track itself as filter is not initialised!\n"
				"Use filtering tools when interpreting tracking results.");
			ImGui::SameLine();
			ImGui::BeginDisabled(!sideline.copyAlsoFromTracked);
			ImGui::Checkbox("Limited", &sideline.copyLimitedReinstatement);
			ImGui::SetItemTooltip("Limit copying from tracked records to once per stored detection.\n"
				"So it must have performed better and thus skipped the detection to be allowed to be reinstated.");
			ImGui::EndDisabled();
			ImGui::EndDisabled();
			ImGui::SameLine();
			state.pipeline.params.detect.suspendDetections = state.mode == MODE_Replay && sideline.copyDetectionsFromStored;
			ImGui::BeginDisabled(state.pipeline.params.detect.suspendDetections);
			ImGui::Checkbox("Async", &state.pipeline.params.detect.useAsyncDetection);
			ImGui::EndDisabled();
		}

		if (showDebug)
		{ // Show controls for simulating dropouts
			ImGui::BeginDisabled(sideline.dropoutIndex >= 0);
			if (ImGui::Button("Frame Drop", SizeWidthDiv3()))
			{
				for (int i = 0; i < sideline.dropoutSeverity.size(); i++)
					sideline.dropoutSeverity[i] = 1.0f;
				sideline.dropoutIndex = 0;
			}
			ImGui::SetItemTooltip("Simulate full frame drops (no optical data) for all cameras.\nDrop length adjustable");
			ImGui::SameLine();
			if (ImGui::Button("Occlusion", SizeWidthDiv3()))
			{
				float peak = std::log(1 + sideline.dropoutSeverity.size());
				for (int i = 0; i < sideline.dropoutSeverity.size(); i++)
				{
					float dist = (float)std::abs((int)sideline.dropoutSeverity.size() - 1 - i*2) / sideline.dropoutSeverity.size();
					sideline.dropoutSeverity[i] = std::min(1.0f, (1.0f - dist) * peak);
				}
				sideline.dropoutIndex = 0;
			}
			ImGui::SetItemTooltip("Simulate a severe visual occlusion across all cameras.\nDrop length adjustable, will drop blobs partially at beginning and end.");
			ImGui::SameLine();
			ImGui::SetNextItemWidth(SizeWidthDiv3().x);
			int dropoutLen = sideline.dropoutSeverity.size();
			if (ImGui::InputInt("##DropoutLength", &dropoutLen))
				sideline.dropoutSeverity.resize(std::min(100, dropoutLen));
			ImGui::SetItemTooltip("Sets the length of the dropout.");
			ImGui::EndDisabled();
		}

		if (showDebug)
		{ // Show controls for interactive debugging
			bool debug = dbg_debugging.load(), breaking = dbg_isBreaking.load();
			if (ImGui::Button(debug? "Disable Debug##Debug" : "Enable Debug##Debug", SizeWidthDiv3()))
			{
				dbg_debugging = !dbg_debugging;
				debug = !debug;
				if (!debug && breaking)
				{
					breaking = false;
					dbg_isBreaking = false;
					dbg_isBreaking.notify_all();
				}
			}
			ImGui::SameLine();
			ImGui::BeginDisabled(!debug || !breaking);
			if (ImGui::Button("Step", SizeWidthDiv3()))
			{
				dbg_isBreaking = false;
				dbg_isBreaking.notify_all();
			}
			ImGui::EndDisabled();
			ImGui::SameLine();
			ImGui::SetNextItemWidth(SizeWidthDiv3().x);
			int level = dbg_debugging.load();
			if (ImGui::InputInt("##DbgLvl", &level))
				dbg_debugging = std::clamp(level, 0, 5);
			ImGui::SetItemTooltip("Sets the debug level.");

			if (breaking)
			{ // New line - may add additional info
				ImGui::PushStyleColor(ImGuiCol_Text, isDarkMode? IM_COL32(220, 150, 150, 255) : IM_COL32(150, 50, 50, 255));
				ImGui::TextUnformatted("Debug Break!");
				ImGui::PopStyleColor();
			}
		}

		if (state.mode == MODE_Simulation && ImGui::CollapsingHeader("Simulated Objects", ImGuiTreeNodeFlags_DefaultOpen))
		{
			auto sim_lock = pipeline.simulation.contextualLock();
			
			static PointSimulation defaultPoint = {};

			ScalarProperty<int>("Point Count", "", &sim_lock->pointSim.pointCount, &defaultPoint.pointCount, 0, 100, 1);
			ScalarProperty<float>("Point Size", "mm", &sim_lock->pointSim.pointSize, &defaultPoint.pointSize, 0, 100, 1, 1000);

			if (BeginCollapsingSubsection("Point Simulation"))
			{
				ImGui::BeginDisabled(sim_lock->points.empty());
				ScalarProperty<float>("Attraction", "", &sim_lock->pointSim.pointAttraction, &defaultPoint.pointAttraction, 0, 1, 0.005, 1000000000);
				ScalarProperty<float>("Dampening", "%", &sim_lock->pointSim.pointDampening, &defaultPoint.pointDampening, 0, 1, 0.005, 100);
				ScalarProperty<float>("Center Force", "", &sim_lock->pointSim.centerForce, &defaultPoint.centerForce, 0, 1, 0.005, 100);
				ScalarProperty<float>("Center Attenuation", "", &sim_lock->pointSim.centerAttenuation, &defaultPoint.centerAttenuation, 0, 1, 0.005, 1);
				BooleanProperty("Correct Only", &sim_lock->pointSim.centerCorrectOnly, &defaultPoint.centerCorrectOnly);
				ImGui::EndDisabled();
				EndCollapsingSubsection();
			}

			for (auto &object : sim_lock->objects)
			{
				ImGui::PushID(object.id);
				ImGui::Checkbox(object.label.c_str(), &object.enabled);
				SameLineTrailing(SizeWidthDiv2().x);
				ImGui::SetNextItemWidth(SizeWidthDiv2().x);
				if (ImGui::BeginCombo("##Motion", motionPresets[object.motionPreset].label.c_str()))
				{
					for (int p = 0; p < motionPresets.size(); p++)
					{
						if (ImGui::Selectable(motionPresets[p].label.c_str()))
							object.motionPreset = p;
					}
					ImGui::EndCombo();
				}
				ImGui::PopID();
			}
		}
		else if (state.mode == MODE_Replay && ImGui::CollapsingHeader("Replace Trackers"))
		{
			auto sim_lock = pipeline.simulation.contextualLock();
			BooleanProperty("Keep Unmatched Observerations", &sim_lock->replaceParams.keepUnmatchedObservations, nullptr);
			for (auto &tracker : state.trackerConfigs)
			{
				ImGui::PushID(tracker.id);
				ImGui::Text("Replace %s (%d):", tracker.label.c_str(), tracker.id);
				SameLineTrailing(SizeWidthDiv2().x);
				ImGui::SetNextItemWidth(SizeWidthDiv2().x);
				auto replaceConfig = sim_lock->replace.find(tracker.id);
				std::string replaceLabel = replaceConfig == sim_lock->replace.end()? "Keep" : replaceConfig->second.tgtLabel;
				if (ImGui::BeginCombo("##TrackerReplacement", replaceLabel.c_str()))
				{
					bool replacing = replaceConfig != sim_lock->replace.end();
					int replaceID = replacing? replaceConfig->second.tgtID : 0;
					if (ImGui::Selectable("Keep", !replacing) && replacing)
					{
						replaceID = 0;
						sim_lock->replace.erase(replaceConfig);
					}
					if (ImGui::Selectable("Remove", replacing && replaceID == 0) && !(replacing && replaceID == 0))
					{
						replaceID = 0;
						sim_lock->replace[tracker.id] = ReplacedObject{ tracker.id, tracker.calib, 0, {}, "Remove" };
					}
					for (auto &replace : state.trackerConfigs)
					{
						if (replace.type != TrackerConfig::TRACKER_TARGET) continue;
						ImGui::PushID(replace.id);
						if (ImGui::Selectable(replace.label.c_str(), replaceID == replace.id) && replaceID != replace.id)
						{
							replaceID = replace.id;
							sim_lock->replace[tracker.id] = ReplacedObject{ tracker.id, tracker.calib, replace.id, replace.calib, replace.label };
						}
						ImGui::PopID();
					}
					int id = 0;
					for (const auto &simTarget : state.config.simulation.trackingTargets)
					{
						id--;
						ImGui::PushID(id);
						if (ImGui::Selectable(simTarget.first.c_str(), replaceID == id) && replaceID != id)
						{
							replaceID = id;
							sim_lock->replace[tracker.id] = ReplacedObject{ tracker.id, tracker.calib, id, simTarget.second, simTarget.first };
						}
						ImGui::PopID();
					}
					ImGui::EndCombo();
				}
				ImGui::PopID();
			}
		}
	}

	struct ExportDlg {
		FrameNum frameRange[2];
		std::string path, message;
		bool started = false, done = false;
	};
	static ExportDlg exportDlg;
	const ImGuiID exportDlgID = ImGui::GetID("ExportDialogue");
	if (ImGui::CollapsingHeader("Recording", ImGuiTreeNodeFlags_DefaultOpen))
	{ // Allow recording and storing of frame sections

		ImGui::Checkbox("Frame Images", &sideline.keepFrameImages);
		SameLineTrailing(SizeWidthDiv2().x);
		ImGui::Checkbox("Tracking Results", &sideline.keepTrackingResults);

		if (ImGui::Button(sideline.recordSectionStart < 0? "Start Section##Section" : "Stop Section##Section", SizeWidthDiv2()))
		{
			if (sideline.recordSectionStart < 0)
			{ // TODO: Hold reference to view to prevent frame range from being deleted once garbage collect is implemented? 
				sideline.recordSectionStart = pipeline.record.frames.getView().endIndex();
			}
			else
			{
				sideline.recordSections.emplace_back(sideline.recordSectionStart, pipeline.record.frames.getView().endIndex());
				sideline.recordSectionStart = -1;
			}
		}
		ImGui::SameLine();
		ImGui::BeginDisabled(pipeline.record.frames.getView().empty());
		if (ImGui::Button("Save All Frames", SizeWidthDiv2()))
		{
			auto framesRecord = pipeline.record.frames.getView();
			sideline.recordSections.emplace_back(framesRecord.beginIndex(), framesRecord.endIndex(), true);
		}
		ImGui::EndDisabled();

		if (ImGui::BeginTable("Sections", 5, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoClip | ImGuiTableFlags_PadOuterX))
		{
			ImGui::TableSetupColumn("Start");
			ImGui::TableSetupColumn("Frames");
			ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch, 3);
			ImGui::TableSetupColumn("##Interact", ImGuiTableColumnFlags_WidthFixed, GetBarWidth(ImGui::GetFrameHeight(), 2));
			ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
			ImGui::TableHeadersRow();

			for (int i = 0; i < sideline.recordSections.size(); i++)
			{
				auto &section = sideline.recordSections[i];
				ImGui::PushID(i);
				ImGui::TableNextRow();
				ImGui::TableNextColumn();
				ImGui::AlignTextToFramePadding();
				ImGui::Text("%" PRIu64, section.begin);
				ImGui::TableNextColumn();
				ImGui::AlignTextToFramePadding();
				ImGui::Text("%" PRIu64, section.end-section.begin);

				ImGui::TableNextColumn();
				std::optional<ErrorMessage> labelProblem;
				bool acceptLabel = false;
				if (section.path.empty() || section.editing)
				{
					ImGui::SetNextItemWidth(LineWidth());
					if (ImGui::InputText("##Name", &section.name, ImGuiInputTextFlags_ElideLeft | ImGuiInputTextFlags_EnterReturnsTrue))
						acceptLabel = true;
					// Note: This will keep sanitising every frame while editing as TextInput takes control of string
					labelProblem = sanitiseRecordingLabel(section.name);
					if (labelProblem) acceptLabel = false;
					if (labelProblem)
						ImGui::SetTooltip("%s", labelProblem->c_str());
					else
						ImGui::SetItemTooltip("Optional label for recording.");
				}
				else if (!section.saved)
				{
					ImGui::AlignTextToFramePadding();
					ImGui::TextUnformatted("Saving...");
				}
				else
				{
					ImGui::SetNextItemWidth(LineWidth());
					ImGui::BeginDisabled(true);
					ImGui::InputText("##Path", &section.path, ImGuiInputTextFlags_ElideLeft);
					ImGui::EndDisabled();
					if (ImGui::BeginItemTooltip())
					{
						ImGui::TextUnformatted(section.path.c_str());
						ImGui::EndTooltip();
					}
				}

				ImGui::TableNextColumn();
				bool saved = !section.path.empty(), editing = saved && section.editing;

				if (!saved)
				{
					ImGui::BeginDisabled(labelProblem.has_value());
					if (IconButton(ICON_LA_SAVE "##Save") || section.forceSave || acceptLabel)
					{
						// Find path
						section.index = findHighestFileEnumeration(recordingsFolder.c_str(), "%d_capture", ".json")+1;
						section.path = recordingsFolder + asprintf_s("/%d_capture%s.json", section.index, section.name.empty()? "" : ("_" + section.name).c_str());
						section.images = recordingsFolder + asprintf_s("/%d_capture", section.index);
						// Occupy path now to prevent next save from using same path
						touchFile(section.path);
						// Perform write in a separate thread to prevent blocking UI
						threadPool.push([](int, RecordedSections section)
						{
							PipelineState &pipeline = GetState().pipeline;
							// Copy ids and calibs of involved cameras
							std::vector<CameraConfigRecord> cameras;
							std::vector<CameraCalib> calibs;
							for (auto &cam : *pipeline.cameras.contextualRLock())
							{
								cameras.emplace_back(cam->id, cam->mode.frame.x(), cam->mode.frame.y());
								calibs.push_back(cam->calib);
							}
							{ // Verify frames are available
								auto framesRecord = pipeline.record.frames.getView();
								if (framesRecord.endIndex() < section.end)
								{ // Already deleted in full (index was reset - section should not have survived that)
									SignalErrorToUser("The section to be saved has already been deleted internally!");
									return;
								}
								if (framesRecord.beginIndex() > section.end)
								{ // Already deleted in full (likely culled, ideally should not happen but not protection yet)
									SignalErrorToUser("The section to be saved has already been culled from memory!");
									return;
								}
								if (framesRecord.beginIndex() > section.begin)
								{ // Already culled (partially)
									SignalErrorToUser("The section to be saved has already been partially culled! Saving the rest.");
								}
							}
							// Write to path
							auto error = saveRecording(section.path, section.images, cameras, pipeline.record, section.begin, section.end);
							if (error)
							{
								SignalErrorToUser(error.value());
								std::filesystem::remove(section.path); // Clear occupied path
							}
							else
							{ // Save current tracking results (or simulated baseline) alongside
								auto &record = GetState().mode == MODE_Simulation? pipeline.simulated : pipeline.record;
								error = saveTrackingResults(section.path, record, section.begin, section.end, 0);								
								if (error) SignalErrorToUser(error.value());
								error = storeCameraCalibrations(recordingsFolder + asprintf_s("/%d_calib.json", section.index), calibs);
								if (error) SignalErrorToUser(error.value());
							}

							for (auto &s : GetState().sideline.recordSections)
							{
								if (s.begin != section.begin || s.end != section.end) continue;
								if (error) s.path.clear();
								else s.saved = true;
							}
							GetUI().RequestUpdates();
						}, section);
					}
					ImGui::EndDisabled();
					ImGui::SetItemTooltip("Save as new recording file.");
				}

				if (saved && !editing)
				{
					if (IconButton(ICON_LA_EDIT "##Edit"))
					{
						std::optional<Recording> ex = findRecording(section.index);
						if (!ex) SignalErrorToUser(asprintf_s("Failed to find saved recording with index '%d'!", section.index));
						else
						{
							section.name = ex->label;
							section.editing = true;
						}
					}
					ImGui::SetItemTooltip("Start editing the name of the saved recording on disk.");
				}

				if (editing)
				{
					ImGui::BeginDisabled(labelProblem.has_value());
					if (IconButton(ICON_LA_CHECK "##Apply") || acceptLabel)
					{
						std::optional<Recording> ex = findRecording(section.index);
						std::optional<ErrorMessage> error;
						if (!ex) error = asprintf_s("Failed to find saved recording with index '%d'!", section.index);
						else error = renameRecording(ex.value(), section.name);
						if (error) SignalErrorToUser(error.value());
						else if (!ex->captures.empty())
							section.path = ex->captures.front();
						section.editing = false;
					}
					ImGui::EndDisabled();
					ImGui::SetItemTooltip("Apply edited recording name to saved recording on disk.");
					ImGui::SameLine();
					if (IconButton(ICON_LA_BAN "##Discard"))
					{
						section.editing = false;
					}
					ImGui::SetItemTooltip("Discard editing the name of the saved recording.");
				}

				if (!editing)
				{
					ImGui::SameLine();
					ImGui::BeginDisabled(labelProblem.has_value());
					if (IconButton(ICON_LA_FILE_EXPORT "##Export"))
					{
						int index = findHighestFileEnumeration("dump", "%d_export", ".c3d")+1;
						std::string path = asprintf_s("dump/%d_export%s.c3d", index, section.name.empty()? "" : ("_" + section.name).c_str());
						exportDlg = { section.begin, section.end, path };
						ImGui::OpenPopup(exportDlgID);
					}
					ImGui::EndDisabled();
					ImGui::SetItemTooltip("Show export dialog initialised with this sections frame range.");
				}

				ImGui::TableNextColumn();
				if (CrossButton("Del"))
				{
					sideline.recordSections.erase(std::next(state.sideline.recordSections.begin(), i));
					i--;
				}
				ImGui::SetItemTooltip("Forget about the section.\nDoes not actively delete frame records.\nDoes not delete saved recordings.");
				ImGui::PopID();
			}
			ImGui::EndTable();
		}
	}
	ImGui::SetNextWindowSize(ImVec2(30*ImGui::GetFontSize(), -1), ImGuiCond_Appearing);
	if (BeginPopup(exportDlgID))
	{
		if (exportDlg.done)
		{
			ImGui::Text("%s", exportDlg.message.c_str());
		}
		else
		{
			ImGui::BeginDisabled(exportDlg.started);
			ImGui::Text("Exporting Selected Frames:");

			ImGui::SetNextItemWidth(SizeWidthDiv2().x);
			ImGui::InputScalar("##begin", ImGuiDataType_U64, &exportDlg.frameRange[0]);
			ImGui::SameLine();
			ImGui::SetNextItemWidth(SizeWidthDiv2().x);
			ImGui::InputScalar("##end", ImGuiDataType_U64, &exportDlg.frameRange[1]);

			ImGui::SetNextItemWidth(LineWidth() - ImGui::GetFrameHeight() - ImGui::GetStyle().ItemSpacing.x);
			ImGui::InputText("##path", &exportDlg.path, ImGuiInputTextFlags_ElideLeft);
			ImGui::SameLine();
			if (IconButton(ICON_LA_FOLDER_OPEN "##pick"))
			{
				threadPool.push([](int id)
				{
					NFD_Context context{};
					if (!context) return;

					const int filterLen = 1;
					nfdfilteritem_t filterList[filterLen] = {
						{"C3D File", "c3d"},
					};
					nfdchar_t *outPath;
					nfdsavedialogu8args_t args;
					args.filterList = filterList;
					args.filterCount = filterLen;
					std::filesystem::path abs = std::filesystem::absolute(exportDlg.path);
					std::string file = abs.filename().string();
					std::string path = abs.remove_filename().string();
					args.defaultName = file.c_str();
					args.defaultPath = path.c_str();
					ConvertGLFWHandleToNFD(GetUI().glfwWindow, &args.parentWindow);
					nfdresult_t result = NFD_SaveDialogU8_With(&outPath, &args);
					if (result == NFD_OKAY)
					{
						exportDlg.path = outPath;
						NFD_FreePath(outPath);
					}
					else if (result == NFD_ERROR)
					{
						SignalErrorToUser(asprintf_s("Failed to use File Picker: %s", NFD_GetError()));
					}
					GetUI().RequestUpdates();
				});
			}

			if (ImGui::Button("Export", SizeWidthFull()))
			{
				exportDlg.started = true;
				threadPool.push([](int)
				{
					exportDlg.message = c3d_exportFile(exportDlg.path, exportDlg.frameRange[0], exportDlg.frameRange[1],
						GetState().controllerConfig.framerate, GetState().pipeline.record, GetState().trackerConfigs);
					exportDlg.done = true;
					GetUI().RequestUpdates(1);
				});
			}

			ImGui::EndDisabled();
		}

		ImGui::EndPopup();
	}

	struct FrameRange
	{
		struct Results
		{
			StatDistf frames, samples;
			int losses, detections;
		};
		FrameNum begin;
		FrameNum end;
		bool dirty, updated;
		Results baseline, results;
	};
	static std::vector<FrameRange> frameRanges;
	static std::unique_ptr<std::jthread> controlThread;

	if (state.mode == MODE_Replay && windows[WIN_TRACKING_PARAMS].open
		&& BeginCollapsingRegion("Optimising Tracking Parameters"))
	{
		static std::mutex mutex;

		static auto controlFunction = [](std::stop_token stop_token)
		{
			ServerState &state = GetState();
			PipelineState &pipeline = state.pipeline;

			// Assume control over pipeline processing
			state.sideline.advance.mode = 0;
			state.sideline.advance.waiting.wait(false);

			while (!stop_token.stop_requested())
			{
				if (!state.isStreaming)
				{ // Wait
					std::this_thread::sleep_for(std::chrono::milliseconds(100));
					continue;
				}
				FrameRange range;
				bool gotRange = false;
				{
					std::unique_lock lock(mutex);
					for (auto &r : frameRanges)
					{
						if (r.dirty)
						{
							r.dirty = false;
							r.updated = false;
							range = r;
							gotRange = true;
							break;
						}
					}
				}
				if (!gotRange)
				{ // Wait
					std::this_thread::sleep_for(std::chrono::milliseconds(100));
					continue;
				}
				// Ensure we have decent parameters
				pipeline.params.detect.useAsyncDetection = false;
				// Instruct pipeline to process given frame range
				std::shared_ptr<FrameRecord> frame = GetFrameByNum(state, range.begin);
				if (!frame) continue;
				AdoptFrameRecordState(pipeline, *frame);
				// Quickly advance through frame range
				auto &advance = state.sideline.advance;
				advance.timing = SidelineState::ADV_QUICKLY;
				advance.mode = range.end-range.begin;
				advance.mode.notify_all();
				int count;
				while ((count = advance.mode.load()) > 0 && !stop_token.stop_requested())
					advance.mode.wait(count);
				if (stop_token.stop_requested()) break;
				if (advance.mode.load() < 0) continue;
				// Tracking completed and pipeline is stalled, read results before handling next frame range
				auto framesRecord = pipeline.record.frames.getView();
				auto begin = framesRecord.pos(range.begin), end = framesRecord.pos(range.end);
				FrameRange::Results results = {};
				LOG(LGUI, LDebug, "Updating range from frame %" PRIu64" - %" PRIu64, range.begin, range.end);
				for (auto frame = begin; frame != end; frame++)
				{
					for (auto &trackRecord : frame->get()->trackers)
					{
						if (trackRecord.result.isProbe()) continue;
						results.frames.update(trackRecord.error.mean);
						for (int i = 0; i < trackRecord.error.samples; i++)
							results.samples.update(trackRecord.error.mean);
						LOG(LGUI, LDebug, "    Frame %" PRIu64 ", error %.2fpx", frame->get()->num-range.begin, trackRecord.error.mean*PixelFactor);
						if (trackRecord.result.isFailure())
							results.losses++;
						else if (trackRecord.result.isDetected())
							results.detections++;

					}
				}
				LOG(LGUI, LDebug, "Final error %.2fpx, %d samples, %d frames, %d losses", results.samples.avg*PixelFactor, results.samples.num, results.frames.num, results.losses);
				// Update range
				std::unique_lock lock(mutex);
				for (auto &r : frameRanges)
				{
					if (r.begin == range.begin && r.end == range.end)
					{
						r.updated = true;
						r.results = results;
						break;
					}
				}
			}
			pipeline.params.detect.useAsyncDetection = true;
		};
		if (!controlThread)
			controlThread = std::make_unique<std::jthread>(controlFunction);

		std::unique_lock lock (mutex);

		if (frameRelevantParametersDirty)
		{
			for (auto &range : frameRanges)
				range.dirty = true;
			frameRelevantParametersDirty = false;
		}

		BeginSection("Frame Ranges");

		ImGui::SetNextItemWidth(SizeWidthDiv3().x);
		static FrameNum addFrameRange[2] = { 10, 20 };
		//ImGui::InputScalarN("##Frame", ImGuiDataType_U32, &addFrameRange, 2);
		static std::string frameRangeInput = "10-20";
		ImGui::InputText("##Frame", &frameRangeInput);
		ImGui::SameLine();
		if (ImGui::Button("Add", SizeWidthDiv3()))
		{
			std::stringstream ss(frameRangeInput);
			std::string range;
			while (std::getline(ss, range, ';'))
			{
				if (sscanf(range.c_str(), "%" SCNu64 "-%" SCNu64, addFrameRange+0, addFrameRange+1) != 2) continue;
				if (addFrameRange[0] >= 0 && addFrameRange[0] < addFrameRange[1])
					frameRanges.push_back({ addFrameRange[0], addFrameRange[1], true, false });
			}
			frameRangeInput.clear();
		}
		ImGui::SameLine();
		if (ImGui::Button("Copy", SizeWidthDiv3()))
		{
			std::stringstream ss;
			for (auto &range : frameRanges)
				ss << range.begin << "-" << range.end << ";";
			ImGui::SetClipboardText(ss.str().c_str());
		}
		
		if (ImGui::Button("Add Critical Frame Ranges", SizeWidthFull()))
		{
			const int reach = 10;
			bool inRange = false;
			addFrameRange[1] = 0;
			auto handleFrame = [&](const FrameRecord &frame)
			{
				bool hasFailure = std::any_of(frame.trackers.begin(), frame.trackers.end(),
					[](const auto &tracker){ return tracker.result.isFailure(); });
				if (!hasFailure) return;
				if (inRange && frame.num - addFrameRange[1] > reach*2)
				{ // Separate from last range
					frameRanges.push_back({ addFrameRange[0] >= reach? addFrameRange[0]-reach : 0, addFrameRange[1]+reach, true, false });
					inRange = false;
				}
				if (!inRange) // New range
					addFrameRange[0] = frame.num;
				addFrameRange[1] = frame.num;
				inRange = true;
			};
			auto framesRecord = pipeline.record.frames.getView();
			for (auto &frame : framesRecord)
				if (frame) handleFrame(*frame);
			auto framesStored = state.sideline.record.frames.getView();
			for (int f = addFrameRange[1]+1; f < framesStored.endIndex(); f++)
				if (framesStored[f]) handleFrame(*framesStored[f]);
			if (inRange)
				frameRanges.push_back({ addFrameRange[0] >= reach? addFrameRange[0]-reach : 0, addFrameRange[1]+reach, true, false });
		}

		FrameRange::Results baseline = {}, results = {};
		ImVec4 normal = ImGui::GetStyleColorVec4(ImGuiCol_Text), better = ImVec4(0.33f, 0.66f, 0.4f, 1.0f), worse = ImVec4(0.66f, 0.33f, 0.4f, 1.0f);
		auto more = [&](bool n, double r, double b, double t) { return n? normal : (r+t < b? worse : (r-t > b? better : normal)); };
		auto less = [&](bool n, double r, double b, double t) { return n? normal : (r-t > b? worse : (r+t < b? better : normal)); };
		auto compare = [&](const FrameRange::Results &base, const FrameRange::Results &res)
		{
			bool n = base.samples.num == 0; // No baseline
			auto compare = [&](const char* label, const StatDistf &dist, const StatDistf &cmpDist)
			{
				ImGui::BeginGroup();
				ImGui::TextUnformatted("On average");
				ImGui::SameLine();
				ImGui::TextColored(less(n, dist.avg, cmpDist.avg, 0.01*PixelSize), "%.4fpx +- %.4fpx", dist.avg*PixelFactor, dist.stdDev()*PixelFactor);
				ImGui::SameLine();
				ImGui::TextColored(less(n, dist.max, cmpDist.max, 0.01*PixelSize), "%.4fpx max", dist.max*PixelFactor);
				ImGui::SameLine();
				ImGui::TextUnformatted("across");
				ImGui::SameLine();
				ImGui::TextColored(more(n, dist.num, cmpDist.num, 0), "%d %s", dist.num, label);
				ImGui::EndGroup();
			};
			compare("samples", res.samples, base.samples);
			compare("frames", res.frames, base.frames);
			ImGui::TextColored(less(n, res.losses, base.losses, 0), "%d losses, %d detections", res.losses, res.detections);
			ImGui::TextUnformatted("Baseline:");
			compare("samples", base.samples, res.samples);
			compare("frames", base.frames, res.frames);
			ImGui::TextColored(less(n, base.losses, res.losses, 0), "%d losses, %d detections", base.losses, base.detections);
		};
		if (ImGui::BeginTable("Sections", 4, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoClip | ImGuiTableFlags_PadOuterX))
		{
			ImGui::TableSetupColumn("Start");
			ImGui::TableSetupColumn("End");
			ImGui::TableSetupColumn("Results", ImGuiTableColumnFlags_WidthStretch, 4);
			ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
			ImGui::TableHeadersRow();

			for (int i = 0; i < frameRanges.size(); i++)
			{
				auto &range = frameRanges[i];
				ImGui::PushID(i);
				ImGui::AlignTextToFramePadding();
				ImGui::TableNextRow();
				ImGui::TableNextColumn();
				ImGui::Text("%" PRIu64, range.begin);
				ImGui::TableNextColumn();
				ImGui::Text("%" PRIu64, range.end);
				ImGui::TableNextColumn();
				if (range.dirty)
					ImGui::TextUnformatted("Waiting...");
				else if (!range.updated)
					ImGui::TextUnformatted("Updating...");
				else
				{
					// Update total errors across all ranges
					results.frames.merge(range.results.frames);
					results.samples.merge(range.results.samples);
					baseline.frames.merge(range.baseline.frames);
					baseline.samples.merge(range.baseline.samples);
					results.losses += range.results.losses;
					results.detections += range.results.detections;
					baseline.losses += range.baseline.losses;
					baseline.detections += range.baseline.detections;
					// Evaluate result for this range
					bool n = range.baseline.samples.num == 0; // No baseline
					ImGui::BeginGroup();
					ImGui::TextColored(less(n, range.results.samples.avg, range.baseline.samples.avg, 0.01*PixelSize), "%.2fpx", range.results.samples.avg*PixelFactor);
					ImGui::SameLine();
					ImGui::TextColored(more(n, range.results.samples.num, range.baseline.samples.num, 0.01*PixelSize), "%d samples", range.results.samples.num);
					ImGui::SameLine();
					ImGui::TextColored(more(n, range.results.frames.num, range.baseline.frames.num, 0), "%d frames", range.results.frames.num);
					ImGui::SameLine();
					ImGui::TextColored(less(n, range.results.losses, range.baseline.losses, 0), "%d losses", range.results.losses);
					ImGui::EndGroup();
					if (ImGui::BeginItemTooltip())
					{
						compare(range.baseline, range.results);
						ImGui::EndTooltip();
					}
				}
				ImGui::TableNextColumn();
				if (CrossButton("Del"))
				{
					frameRanges.erase(std::next(frameRanges.begin(), i));
					i--;
				}
				ImGui::PopID();
			}
			ImGui::EndTable();
		}
		EndSection();

		BeginSection("Tracking Results");

		if (ImGui::Button("Update Baseline", SizeWidthFull()))
		{
			for (auto &range : frameRanges)
				range.baseline = range.results;
		}

		ImGui::PushTextWrapPos();
		compare(baseline, results);
		ImGui::PopTextWrapPos();

		EndSection();

		EndCollapsingRegion();
	}
	else if (controlThread)
	{
		controlThread->request_stop();
		state.sideline.advance.mode.notify_all();
		controlThread = nullptr;
		for (auto &range : frameRanges)
			range.dirty = range.updated = true;
		//frameRanges.clear();
	}

	if (ImGui::CollapsingHeader("Disable Cameras"))
	{
		for (auto &camera : state.cameras)
		{
			ImGui::PushID(camera->id);
			std::string label = asprintf_s("#%u (%d)", camera->id, camera->pipeline->index);
			bool selected = camera->embeddedState.interact & INTERACT_SELECTED;
			ImGui::AlignTextToFramePadding();
			if (ImGui::Selectable(label.c_str(), &selected, ImGuiSelectableFlags_AllowOverlap))
			{
				CameraToggleSelectionState(*camera, ImGui::GetIO().KeyShift, ImGui::GetIO().KeyCtrl);
			}
			SameLineTrailing(ImGui::GetFrameHeight());
			ImGui::Checkbox("##CamDisable", &camera->pipeline->disabled);
			ImGui::PopID();
		}
	}

	ImGui::End();
}