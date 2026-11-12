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

#include "app.hpp"
#include "version.hpp"
#include "sideline/recording.hpp"

#include "device/tracking_camera.hpp"

#define GLFW_INCLUDE_NONE
#include "GLFW/glfw3.h"

#include "ctpl/ctpl.hpp"
extern ctpl::thread_pool threadPool;


void InterfaceState::UpdateMainMenuBar()
{
	ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
	ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10,6));
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(10,10));

	if (!ImGui::BeginMainMenuBar())
	{
		ImGui::PopStyleVar(3);
		return;
	}
	// Warning: Only use with useCustomHeader, doesn't play well with libdecor
	bool mouseInHeader = ImGui::IsWindowHovered(); 
	bool focusOnUIElement = false;

	bool openAboutPopup = false, openRenamePopup = false, openDeletePopup = false;
	static struct {
		Recording recording;
		std::string label;
		std::optional<ErrorMessage> error;
	} editRecordingPopup;

	ServerState &state = GetState();
	PipelineState &pipeline = state.pipeline;

	if (ImGui::BeginMenu("AsterTrack"))
	{
		ImGui::SetNextItemShortcut(ImGuiKeyChord(ImGuiMod_Ctrl | ImGuiKey_R));
		if (ImGui::MenuItem("Reload Interface"))
		{
			setCloseInterface = true;
		}
		ImGui::SetItemTooltip("Reload the Interface - allows for updates to astertrack_interface.so to be applied");
		ImGui::Separator();
		bool vrpnEnabled = state.io.vrpn.enabled;
		if (ImGui::MenuItem("Enable VRPN Server", NULL, &vrpnEnabled))
		{
			std::unique_lock io_lock(state.io.mutex);
			state.io.vrpn.enabled = vrpnEnabled;
			IntegrationsReconfigureVRPN(state.io, state.config);
		}
		ImGui::SetItemTooltip("Start/Stop the server for the VRPN interface.");
		bool vmcEnabled = state.io.vmc.enabled;
		if (ImGui::MenuItem("Enable VMC Server", NULL, &vmcEnabled))
		{
			std::unique_lock io_lock(state.io.mutex);
			state.io.vmc.enabled = vmcEnabled;
			IntegrationsReconfigureVMC(state.io, state.config);
		}
		ImGui::SetItemTooltip("Start/Stop connection to the configured VMC server.");
		ImGui::Separator();
		if (ImGui::MenuItem("About"))
		{
			openAboutPopup = true;
		}
		ImGui::SetItemTooltip("About AsterTrack");
		if (ImGui::MenuItem("Quit"))
		{
			GetApp().SignalQuitApp();
		}
		ImGui::SetItemTooltip("Quit the AsterTrack Application");
		ImGui::EndMenu();
	}
	focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
	if (ImGui::BeginMenu("View"))
	{
		auto addWindowMenuItem = [](InterfaceWindow &window, const char* override_name = nullptr)
		{
			if (!ImGui::MenuItem(override_name? override_name : window.title.c_str(), nullptr, &window.open))
				return;
			if (!window.open)
			{
				ImGuiWindow* imgui_window = ImGui::FindWindowByID(window.id);
				if (imgui_window)
					ImGui::DockContextProcessUndockWindow(ImGui::GetCurrentContext(), imgui_window, 0);
				ImGui::SetTabItemClosed(window.title.c_str());
			}
		};
		addWindowMenuItem(windows[WIN_CAMERA_VIEWS]);
		addWindowMenuItem(windows[WIN_3D_VIEW]);
		addWindowMenuItem(windows[WIN_VISUALISATION]);
		ImGui::Separator();
		addWindowMenuItem(windows[WIN_PIPELINE]);
		addWindowMenuItem(windows[WIN_CONTROL]);
		ImGui::Separator();
		addWindowMenuItem(windows[WIN_LOGGING]);
		addWindowMenuItem(windows[WIN_INSIGHTS]);
		ImGui::Separator();
		addWindowMenuItem(windows[WIN_TRACKERS]);
		addWindowMenuItem(windows[WIN_CAMERA_CONFIGS]);
		addWindowMenuItem(windows[WIN_INTEGRATIONS]);
		ImGui::Separator();
		addWindowMenuItem(windows[WIN_DEVICES]);
		addWindowMenuItem(windows[WIN_WIRELESS]);
		ImGui::Separator();
		if (ImGui::BeginMenu(ICON_LA_SLIDERS_H " Parameters"))
		{
			addWindowMenuItem(windows[WIN_SEQUENCE_PARAMS]);
			addWindowMenuItem(windows[WIN_POINT_CALIB_PARAMS]);
			addWindowMenuItem(windows[WIN_TARGET_CALIB_PARAMS]);
			addWindowMenuItem(windows[WIN_TRACKING_PARAMS]);
			addWindowMenuItem(windows[WIN_PIPELINE_PARAMS]);
			addWindowMenuItem(windows[WIN_SIMULATION_PARAMS]);
			ImGui::EndMenu();
		}
		if (ImGui::BeginMenu(ICON_LA_TOOLS " Tools"))
		{
			addWindowMenuItem(windows[WIN_LENS_SELECTION_TOOL]);
			addWindowMenuItem(windows[WIN_TESTING_TOOL]);
			addWindowMenuItem(windows[WIN_PRODUCTION_TOOL]);
			ImGui::EndMenu();
		}
		ImGui::Separator();
		if (ImGui::BeginMenu("Dear ImGUI"))
		{
			addWindowMenuItem(windows[WIN_STYLE_EDITOR]);
			addWindowMenuItem(windows[WIN_IMGUI_DEMO]);
			addWindowMenuItem(windows[WIN_IMPLOT_DEMO]);
			ImGui::EndMenu();
		}
		ImGui::Separator();
		if (ImGui::BeginMenu("Style"))
		{
			addWindowMenuItem(windows[WIN_STYLE_EDITOR]);
			ImGui::Separator();
			if (ImGui::MenuItem("AsterTrack Style"))
				StyleSizingAsterDark();
			if (ImGui::MenuItem("Default Style"))
				StyleSizingDefault();
			ImGui::Separator();
			if (ImGui::MenuItem("AsterTrack Dark Colors"))
				StyleColorsAsterDark();
			if (ImGui::MenuItem("ImGui Dark Colors"))
				ImGui::StyleColorsDark();
			if (ImGui::MenuItem("ImGui Light Colors"))
				ImGui::StyleColorsLight();
			if (ImGui::MenuItem("ImGui Classic Colors"))
				ImGui::StyleColorsClassic();
			ImGui::Separator();
			if (ImGui::MenuItem("Karla Font"))
				mainFont = fonts.karla;
			if (ImGui::MenuItem("NotoSans Font"))
				mainFont = fonts.notoSans;
			if (ImGui::MenuItem("ImGui Default Font"))
				mainFont = fonts.imgui;
			ImGui::EndMenu();
		}
		if (ImGui::MenuItem("Reset Layout"))
			ResetWindowLayout();
		ImGui::EndMenu();
	}
	focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);

	bool cachePaths = false;
	static bool cachingRecordEntries = false;
	static std::map<int,Recording> recordEntries;
	if (ImGui::BeginMenu("Replay"))
	{
		auto showCaptureMenus = [&](bool append, bool separate, bool select = false, bool allowEdit = false)
		{
			cachePaths = true;
			if (!cachingRecordEntries)
			{
				cachingRecordEntries = true;
				recordEntries.clear();
				parseRecordEntries(recordEntries);
			}
			if (recordEntries.empty())
				ImGui::MenuItem("No stored captures", nullptr, nullptr, false);
			for (auto entryIt = recordEntries.rbegin(); entryIt != recordEntries.rend();)
			{
				const auto &entry = entryIt->second;
				std::string label = entry.label.empty()? asprintf_s("Capture %d", entry.number)
					: asprintf_s("Capture %d: %s", entry.number, entry.label.c_str());
				if (!entry.images.empty()) label += " " ICON_LA_IMAGES;
				if (select)
				{ // Just select via recordingTestSet
					auto selectedIt = std::find(state.sideline.testing.recordings.begin(), state.sideline.testing.recordings.end(), entry.number);
					bool selected = selectedIt != state.sideline.testing.recordings.end();
					if (selected) label += asprintf_s(" (%d)", (int)(selectedIt - state.sideline.testing.recordings.begin()) + 1);
					ImGui::PushItemFlag(ImGuiItemFlags_AutoClosePopups, false);
					if (ImGui::MenuItem(label.c_str(), nullptr, selected))
					{
						if (selected) state.sideline.testing.recordings.erase(selectedIt);
						else state.sideline.testing.recordings.insert(state.sideline.testing.recordings.begin(), entry.number);
						ImGui::MarkIniSettingsDirty(); // These are stored in config
					}
					ImGui::PopItemFlag();
					entryIt++;
					continue;
				}
				if (allowEdit) ImGui::SetNextItemAllowOverlap();
				if (ImGui::MenuItem(label.c_str()))
				{ // Perform read in a separate thread to prevent blocking UI
					state.isLoading = true;
					threadPool.push([](int, Recording entry, bool append, bool separate)
					{
						if (!append && GetState().mode != MODE_None)
							StopReplay(GetState());
						auto error = loadRecording(GetState(), std::move(entry), append, separate);
						if (error) SignalErrorToUser(error.value());
						GetState().isLoading = false;
					}, entry, append, separate);
				}
				if (!allowEdit)
				{
					entryIt++;
					continue;
				}
				ImGui::PushID(entry.number);
				ImGui::SameLine();
				if (InlineIconButton(ICON_LA_EDIT "##Rename"))
				{
					editRecordingPopup = { entry, entry.label };
					openRenamePopup = true;
				}
				ImGui::SameLine();
				bool deleted = false;
				if (InlineIconButton(ICON_LA_TIMES "##Delete"))
				{
					editRecordingPopup = { entry };
					openDeletePopup = true;
					if (ImGui::GetIO().KeyShift)
					{
						editRecordingPopup.error = deleteRecording(editRecordingPopup.recording);
						if (!editRecordingPopup.error)
						{
							entryIt = decltype(entryIt)(recordEntries.erase(std::next(entryIt).base()));
							deleted = true;
							openDeletePopup = false;
						}
					}
				}
				ImGui::PopID();
				if (!deleted) entryIt++;
			}
		};
		if (ImGui::BeginMenu("Replay capture", !state.isLoading && (state.mode == MODE_Replay || state.mode == MODE_None)))
		{
			showCaptureMenus(false, false, false, true);
			ImGui::EndMenu();
		}
		if (state.mode == MODE_Replay && ImGui::BeginMenu("Append similar capture", !state.isLoading))
		{
			showCaptureMenus(true, false);
			ImGui::EndMenu();
		}
		if (state.mode == MODE_Replay && ImGui::BeginMenu("Append separate capture", !state.isLoading))
		{
			showCaptureMenus(true, true);
			ImGui::EndMenu();
		}
		ImGui::Separator();
		if (ImGui::BeginMenu("Select test captures"))
		{
			showCaptureMenus(false, false, true);
			ImGui::EndMenu();
		}
		if (ImGui::MenuItem("Start test captures", nullptr, false, !state.isLoading && (state.mode == MODE_Replay || state.mode == MODE_None)))
		{ // Perform read in a separate thread to prevent blocking UI
			threadPool.push([](int)
			{
				ServerState &state = GetState();
				auto error = loadRecordingSet(state, state.sideline.testing.recordings);
				if (error)
				{
					SignalErrorToUser(error.value());
					return;
				}

				// Automatically open tracking settings
				GetUI().windows[WIN_TRACKING_PARAMS].open = true;

				// Setup to very quick tracking verification by default
				state.pipeline.params.detect.useAsyncDetection = false;
				state.sideline.advance.timing = SidelineState::ADV_QUICKLY;

				// Automatically start tracking
				state.pipeline.phase = PHASE_Tracking;

				StartStreaming(state);
			});
		}

		ImGui::Separator();
	
		if (state.mode == MODE_Simulation)
		{
			if (ImGui::MenuItem("Stop Simulation###SimulationToggle"))
				StopSimulation(state);
		}
		else if (ImGui::MenuItem("Start Simulation###SimulationToggle", nullptr, nullptr, !state.isLoading && state.mode == MODE_None))
		{
			windows[WIN_CONTROL].open = true;
			StartSimulation(state);
		}

		ImGui::EndMenu();
	}
	focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
	if (!cachePaths)
		cachingRecordEntries = false;

	ImGui::Dummy(ImVec2(20, ImGui::GetFrameHeight()));

	{
		ImGui::PushStyleColor(ImGuiCol_Button, ImLerp(ImGui::GetStyleColorVec4(ImGuiCol_Button), ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg), 0.4f));
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImLerp(ImGui::GetStyleColorVec4(ImGuiCol_ButtonHovered), ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg), 0.4f));

		float minButtonWidth = MinSharedLabelWidth("Connect", "Disonnect", "Stop Sim", "Stop Replay", "Loading...");
		minButtonWidth += ImGui::GetStyle().FramePadding.x * 2;
		ImVec2 button = ImVec2(minButtonWidth, ImGui::GetFrameHeight());

		if (state.mode == MODE_Device)
		{
			if (ImGui::Button("Disonnect", button))
				StopDeviceMode(state);
			ImGui::SetItemTooltip("Disconnect from AsterTrack hardware.");
		}
		else if (state.mode == MODE_Simulation)
		{
			if (ImGui::Button("Stop Sim", button))
				StopSimulation(state);
			ImGui::SetItemTooltip("Stop from AsterTrack hardware.");
		}
		else if (state.isLoading)
		{
			float pos = ImGui::GetCursorPosX();
			ImGui::Text("Loading...");
			ImGui::SetCursorPosX(pos + minButtonWidth + ImGui::GetStyle().ItemSpacing.x);
		}
		else if (state.mode == MODE_Replay)
		{
			if (state.sideline.testing.isTesting)
			{
				ImGui::Text("%s", state.sideline.testing.condition.c_str());
			}
			else
			{
				if (ImGui::Button("Stop Replay", button))
					StopReplay(state);
				ImGui::SetItemTooltip("Stop the replay.");
			}
		}
		else if (state.mode == MODE_None)
		{
			if (ImGui::Button("Connect", button))
			{
				StartDeviceMode(state);
				if (state.controllers.empty())
					SignalErrorToUser("Found no connected controllers!\n"
						"Plug in a controller, then Disconnect and Connect again.");

			}
			ImGui::SetItemTooltip("Probe for and connect to AsterTrack hardware.");
		}
		focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);

		ImGui::BeginDisabled(state.isLoading || state.mode == MODE_None);
		if (ImGui::Button(state.isStreaming? "Stop Streaming###Streaming" : "Start Streaming###Streaming"))
		{
			if (state.isStreaming)
				StopStreaming(state);
			else
				StartStreaming(state);
		}
		focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
		ImGui::SetItemTooltip("Once cameras are connected or a simulation has been started, pressing 'Start Streaming' will enable the cameras.");
		ImGui::EndDisabled();

		if (state.mode == MODE_Device && state.isStreaming)
		{
			bool inBGCalib = false;
			for (auto &cam : state.cameras)
				if (cam->isMode(TRCAM_MODE_BGCALIB))
					inBGCalib = true;
			if (inBGCalib)
			{
				auto updateWith = [&](TrackingCameraState::BackgroundCalibOpt opt)
				{
					for (auto &cam : state.cameras)
						if (cam->isMode(TRCAM_MODE_BGCALIB))
							cam->updateBackgroundCalib(opt);
				};
				ImGui::TextUnformatted("Background:");
				if (RetryButton("Retry"))
					updateWith(TrackingCameraState::BG_RETRY);
				focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
				if (CheckButton("Accept"))
					updateWith(TrackingCameraState::BG_ACCEPT);
				focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
				if (CrossButton("Discard"))
					updateWith(TrackingCameraState::BG_DISCARD);
				focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
			}
			else
			{
				if (ImGui::Button("Calibrate Background"))
				{
					LOG(LGUI, LInfo, "Starting BG Calibration on all cameras!");
					for (auto &cam : state.cameras)
						cam->updateBackgroundCalib(TrackingCameraState::BG_CALIB);
				}
				focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
				ImGui::SetItemTooltip("Calibrate Background on all cameras at once.\nAlternative to doing it manually on all cameras.");
			}
		}

		ImGui::PopStyleColor(2);
	}

	if (useCustomHeader)
	{
		/* ImVec2 maxIconSize = ImVec2(ImGui::GetFrameHeight()-ImGui::GetStyle().FramePadding.x*2, ImGui::GetFrameHeight()-ImGui::GetStyle().FramePadding.y*2);
		ImVec2 iconSize = ImVec2(24, 20); // For aspect ratio
		float factor = std::min(maxIconSize.x/iconSize.x, maxIconSize.y/iconSize.y);
		iconSize = ImVec2(iconSize.x*factor, iconSize.y*factor); */
		//if (ImGui::ImageButton("##WindowMinButton", icons().visual, maxIconSize))

		ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg));
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.251f, 0.251f, 0.251f, 1.000f));

		ImGui::SetCursorPosX(ImGui::GetWindowWidth() - ImGui::GetFrameHeight()*3);
		if (ImGui::ArrowButton("##WindowMinButton", ImGuiDir_Down))
		{
			glfwIconifyWindow(glfwWindow);
		}
		focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);

		ImGui::SetCursorPosX(ImGui::GetWindowWidth() - ImGui::GetFrameHeight()*2);
		if (glfwGetWindowAttrib(glfwWindow, GLFW_MAXIMIZED))
		{
			if (CircleButton("##WindowMaxButton"))
				glfwRestoreWindow(glfwWindow);
		}
		else
		{
			if (ImGui::ArrowButton("##WindowMaxButton", ImGuiDir_Up))
				glfwMaximizeWindow(glfwWindow);
		}
		focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);

		ImGui::SetCursorPosX(ImGui::GetWindowWidth() - ImGui::GetFrameHeight());
		if (CrossButton("##WindowCloseButton"))
		{
			GetApp().SignalQuitApp();
		}
		focusOnUIElement |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);

		if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && mouseInHeader && !focusOnUIElement)
		{
			// TODO: On wayland, drag start does not always restore the window first, and thus dragging does not work on the first try
			// If we start dragging via other means (key combo + mouse), the same problem applies
			// And while we can enforce unmaximised window here, it actually modifies the correct platform default behaviour
			// e.g. only restoring and dragging once a threshold of mouse movement is reached
			// So definitely something that should be fixed properly either within glfw or even wayland itself when drag is started
			//if (glfwGetWindowAttrib(glfwWindow, GLFW_MAXIMIZED))
			//	glfwRestoreWindow(glfwWindow);
			glfwDragWindow(glfwWindow);
		}

		if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && mouseInHeader && !focusOnUIElement)
		{
			if (glfwGetWindowAttrib(glfwWindow, GLFW_MAXIMIZED))
				glfwRestoreWindow(glfwWindow);
			else
				glfwMaximizeWindow(glfwWindow);
		}

		ImGui::PopStyleColor(2);
	}


	ImGui::EndMainMenuBar();

	ImGui::PopStyleVar(3);

	if (glfwGetWindowAttrib(glfwWindow, GLFW_HOVERED) && !glfwGetWindowAttrib(glfwWindow, GLFW_MAXIMIZED))
	{
		const float border = 5, wide = 10;
		ImVec2 mouse = ImGui::GetMousePos(), size = ImGui::GetMainViewport()->Size;
		float l = mouse.x, r = size.x-mouse.x, t = mouse.y, b = size.y-mouse.y;

		int borderFlag = 0;
		if ((l < wide || r < wide) && (t < wide || b < wide))
		{ // Two adjacent wide borders were triggered (wide corners)
			if (l < wide) borderFlag |= GLFW_WINDOW_LEFT;
			else if (r < wide) borderFlag |= GLFW_WINDOW_RIGHT;
			if (t < wide) borderFlag |= GLFW_WINDOW_TOP;
			else if (b < wide) borderFlag |= GLFW_WINDOW_BOTTOM;

			if (borderFlag == GLFW_WINDOW_TOPLEFT)
				ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNW);
			else if (borderFlag == GLFW_WINDOW_BOTTOMRIGHT)
				ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeSE);
			else if (borderFlag == GLFW_WINDOW_TOPRIGHT)
				ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNE);
			else if (borderFlag == GLFW_WINDOW_BOTTOMLEFT)
				ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeSW);
		}
		else
		{ // Check thin border
			if (l < border) borderFlag |= GLFW_WINDOW_LEFT;
			else if (r < border) borderFlag |= GLFW_WINDOW_RIGHT;
			if (t < border) borderFlag |= GLFW_WINDOW_TOP;
			else if (b < border) borderFlag |= GLFW_WINDOW_BOTTOM;

			if (borderFlag == GLFW_WINDOW_TOP)
				ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeN);
			else if (borderFlag == GLFW_WINDOW_BOTTOM)
				ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeS);
			else if (borderFlag == GLFW_WINDOW_RIGHT)
				ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeE);
			else if (borderFlag == GLFW_WINDOW_LEFT)
				ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeW);
		}
		
		if (borderFlag != 0 && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
			glfwResizeWindow(glfwWindow, borderFlag);
	}

	if (openAboutPopup)
		ImGui::OpenPopup("About AsterTrack");
	openAboutPopup = true; // Reuse as open flag to get close button
	if (ImGui::BeginPopupModal("About AsterTrack", &openAboutPopup, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize))
	{
		ImGui::Text("Server Version %d.%d.%d (Build %.2x - %s)",
			serverVersion.major, serverVersion.minor, serverVersion.patch, serverVersion.build, serverVersionDescriptor.c_str());

		ImGui::SeparatorText("Third-Party Licenses");
		ImGui::TextUnformatted("See the license folder in the directory of the program");
		ImGui::TextUnformatted("Or see an up-to-date online version: ");
		ImGui::SameLine(0, 0);
		ImGui::TextLinkOpenURL("here", "https://github.com/AsterTrack/AsterTrack/tree/main/server/licenses");

		ImGui::SeparatorText("AsterTrack Server License");
		ImGui::BeginChild("LicenseFrame", ImVec2(0,0),
			ImGuiChildFlags_AutoResizeX | ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysAutoResize |
			ImGuiChildFlags_Borders | ImGuiChildFlags_FrameStyle);
		ImGui::PushFont(fonts.imgui, fonts.imgui->LegacySize);
		ImGui::TextUnformatted(
			"Copyright (C)  2026 Seneral <seneral@seneral.dev> and contributors\n"
			"\n"
			"This program is free software: you can redistribute it and/or modify\n"
			"it under the terms of the GNU General Public License as published by\n"
			"the Free Software Foundation, specifically version 3.\n"
			"\n"
			"This program is distributed in the hope that it will be useful,\n"
			"but WITHOUT ANY WARRANTY; without even the implied warranty of\n"
			"MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the\n"
			"GNU General Public License for more details.\n"
			"\n"
			"You should have received a copy of the GNU General Public License\n"
			"along with this program. If not, see <https://www.gnu.org/licenses/>.");
		ImGui::PopFont();
		ImGui::EndChild();

		ImGui::EndPopup();
	}

	if (openRenamePopup)
		ImGui::OpenPopup("Rename");
	if (ImGui::BeginPopup("Rename"))
	{
		if (editRecordingPopup.error)
		{
			ImGui::Text("%s", editRecordingPopup.error->c_str());
		}
		else
		{
			ImGui::Text("Renaming recording '%s' of %d parts", editRecordingPopup.recording.label.c_str(), (int)editRecordingPopup.recording.captures.size());
			ImGui::SetNextItemWidth(LineWidth());
			if (ImGui::IsWindowAppearing())
				ImGui::SetKeyboardFocusHere();
			bool save = ImGui::InputText("##Label", &editRecordingPopup.label, ImGuiInputTextFlags_EnterReturnsTrue);
			// Note: This may stay invalid while editing as TextInput takes control of string
			// Note: This will keep sanitising every frame while editing as TextInput takes control of string
			auto labelProblem = sanitiseRecordingLabel(editRecordingPopup.label);
			if (labelProblem) save = false;

			if (labelProblem)
				ImGui::TextUnformatted(labelProblem->c_str());

			ImGui::BeginDisabled(labelProblem.has_value());
			if (ImGui::Button("Rename", SizeWidthFull()) || save)
			{
				editRecordingPopup.error = renameRecording(editRecordingPopup.recording, editRecordingPopup.label);
				if (!editRecordingPopup.error)
					ImGui::CloseCurrentPopup();
			}
			ImGui::EndDisabled();
		}

		ImGui::EndPopup();
	}

	if (openDeletePopup)
		ImGui::OpenPopup("Delete");
	if (ImGui::BeginPopup("Delete"))
	{
		if (editRecordingPopup.error)
		{
			ImGui::Text("%s", editRecordingPopup.error->c_str());
		}
		else
		{
			ImGui::Text("Delete recording '%s' of %d parts?", editRecordingPopup.recording.label.c_str(), (int)editRecordingPopup.recording.captures.size());
			ImGui::TextUnformatted("This will remove all related recording files and can NOT be undone!");

			if (ImGui::Button("Delete", SizeWidthFull()))
			{
				editRecordingPopup.error = deleteRecording(editRecordingPopup.recording);
				if (!editRecordingPopup.error)
					ImGui::CloseCurrentPopup();
			}
		}

		ImGui::EndPopup();
	}

	// Could have a secondary toolbar
	/* ImGuiWindowFlags window_flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_MenuBar;
	float height = ImGui::GetFrameHeight();
	ImVec2 iconSize(24, 20);
	//float width = ImGui::GetCurrentContext()->Style.FramePadding.x * 4.0f + iconSize.x;
	//float height = ImGui::GetCurrentContext()->Style.FramePadding.y * 2.0f + iconSize.y;

	if (ImGui::BeginViewportSideBar("##SecondaryMenuBar", NULL, ImGuiDir_Up, height, window_flags))
	{
		if (ImGui::BeginMenuBar())
		{
			if (ImGui::ImageButton(icons().wireless, iconSize))
			{
				LOG(LGUI, LDebug, "Pressed Test Button\n");
			}
			ImGui::EndMenuBar();
		}
	}
	ImGui::End(); */

}