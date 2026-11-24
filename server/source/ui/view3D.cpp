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
#include "gl/visualisation.hpp"
#include "gl/sharedGL.hpp"
#include "system/vis.hpp"

#include "util/debugging.hpp"

#include "imgui/imgui_onDemand.hpp"

#include "target/detail/rotationGen.hpp"
#include "target/detail/covariance.hpp"
#include "util/eigenalg.hpp"

#include "device/tracking_camera.hpp"

#include "implot/implot.h"

struct wl_display;
struct wl_resource;
#include "GL/glew.h"

//#define VIEW_CAPTURE_MOUSE_CURSOR // Wayland/GLFW has a bug where it doesn't update the mouse pos in between captures when not moved 
//#define VIEW_RAW_MOUSE_MOVEMENT // Can't really adjust sensitivity, but allows simultaneous use of touchpad and keys on laptops that prevent that

static void visualiseState3D(const ServerState &state, VisualisationState &vis, View3D &view3D, Eigen::Vector2i viewSize, float dT);
static void visualRotationGenAnalysis(const VisualisationState &visState, const RotationGenerationParameters &gen);

void InterfaceState::Update3DViewUI(InterfaceWindow &window)
{
	if (!window.open)
		return;
	if (!ImGui::Begin(window.title.c_str(), &window.open, ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
	{
		ImGui::End();
		return;
	}
	ServerState &state = GetState();

	auto posToUI = [](Eigen::Vector2f pos)
	{
		auto window = ImGui::GetCurrentWindowRead();
		ImVec2 rel((pos.x()/2+0.5f), (pos.y()/2+0.5f));
		return rel*window->InnerRect.GetSize() + window->InnerRect.Min - window->Pos;
	};

	auto viewWin = ImGui::GetCurrentWindowRead();
	AddOnDemandRender(viewWin->InnerRect, [](const ImDrawList* dl, const ImDrawCmd* dc)
	{
		OnDemandItem &state = *static_cast<OnDemandItem*>(dc->UserCallbackData);
		ImVec2 size = SetOnDemandRenderArea(state, dc->ClipRect);
		glClearColor(0.2f, 0.0, 0.2f, 0.0);
		glClearDepth(0);
		glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

		// Enable Depth for 3D scene gets reset by OpenGL UI backend
		glDepthMask(GL_TRUE);
		glDepthFunc(GL_GEQUAL);
		glEnable(GL_DEPTH_TEST);

		// Update and render visualisations
		visualiseState3D(GetState(), GetUI().visState,
			GetUI().view3D, Eigen::Vector2i(size.x, size.y), GetUI().deltaTime);
	}, nullptr);

	std::string viewLabel = "";
	ImVec2 toolbarPos = ImGui::GetCursorPos();
	ImVec2 viewOrigin = ImGui::GetCursorPos() - ImGui::GetStyle().WindowPadding;

	bool viewBGHovered, viewHeld;
	InteractionSurface("3DView", viewWin->InnerRect, viewBGHovered, viewHeld);
	bool viewFocused = ImGui::IsItemFocused();
	bool viewHovered = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenOverlappedByItem);


	/**
	 * 3D View Key Input
	 */

	ImGuiIO &io = ImGui::GetIO();
	if ((viewFocused || viewHovered))
	{ // Process input
		float dT = io.DeltaTime > 0.05f? 0.016f : io.DeltaTime;
		float dM = dT *10.0f;
		auto &transform = view3D.viewTransform;

		// Movement
		if (view3D.virtualCameraTrackerID)
		{
			if (ImGui::IsKeyDown(ImGuiKey_U))
			{
				view3D.resetVirtualCamera();
				view3D.orbit = view3D.explicitOrbit = false;
			}
		}
		else if (view3D.orbit)
		{
			if (ImGui::IsKeyDown(ImGuiKey_S))
			{
				RequestUpdates();
				view3D.distance += 1.0f*dT;
			}
			if (ImGui::IsKeyDown(ImGuiKey_W))
			{
				RequestUpdates();
				view3D.distance = std::max(0.001f, view3D.distance - 1.0f*dT);
			}
			if (ImGui::IsKeyDown(ImGuiKey_U))
			{
				view3D.orbit = view3D.explicitOrbit = false;
			}
		}
		else
		{
			float wasd = 2.0f, ud = 1.0f;
			if (ImGui::IsKeyDown(ImGuiKey_A))
			{
				RequestUpdates();
				transform.translation() += transform.rotation() * Eigen::Vector3f(-wasd*dT, 0, 0);
			}
			if (ImGui::IsKeyDown(ImGuiKey_D))
			{
				RequestUpdates();
				transform.translation() += transform.rotation() * Eigen::Vector3f(+wasd*dT, 0, 0);
			}
			if (ImGui::IsKeyDown(ImGuiKey_S))
			{
				RequestUpdates();
				transform.translation() += transform.rotation() * Eigen::Vector3f(0, 0, -wasd*dT);
			}
			if (ImGui::IsKeyDown(ImGuiKey_W))
			{
				RequestUpdates();
				transform.translation() += transform.rotation() * Eigen::Vector3f(0, 0, +wasd*dT);
			}
			if (ImGui::IsKeyDown(ImGuiKey_PageDown) || ImGui::IsKeyDown(ImGuiKey_Q))
			{
				RequestUpdates();
				transform.translation() += /*transform.rotation() **/ Eigen::Vector3f(0, 0, -ud*dT);
			}
			if (ImGui::IsKeyDown(ImGuiKey_PageUp) || ImGui::IsKeyDown(ImGuiKey_E))
			{
				RequestUpdates();
				transform.translation() += /*transform.rotation() **/ Eigen::Vector3f(0, 0, +ud*dT);
			}
			if (ImGui::IsKeyDown(ImGuiKey_Z))
			{
				view3D.orbit = view3D.explicitOrbit = true;
			}
		}
	}
	if (ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows)
	 || ImGui::IsWindowHovered(ImGuiHoveredFlags_RootAndChildWindows))
	{
		if (ImGui::IsKeyPressed(ImGuiKey_N))
		{
			RequestUpdates();
			view3D.sidePanelOpen = !view3D.sidePanelOpen;
		}
	}


	/**
	 * 3D View Mouse Interaction
	 */

	// Convert to projected space useful for 3D interactions - with square pixels, e.g. within (-aspect, +aspect) vertically
	ImVec2 mouseClamp = ImMin(viewWin->InnerRect.Max, ImMax(viewWin->InnerRect.Min, ImGui::GetMousePos()));
	ImVec2 mouseRel = (ImGui::GetMousePos() - viewWin->InnerRect.GetCenter()) * 2 / viewWin->InnerRect.GetSize().x;
	view3D.mousePos = Eigen::Vector2f(mouseRel.x, -mouseRel.y);
	view3D.mouseIn = viewHovered;


	/* View Rotation/Orbit and Zoom */

	const ImGuiKey KEY_ROTATE_VIEW = ImGuiKey_MouseRight;

	if (viewHovered && ImGui::IsKeyPressed(KEY_ROTATE_VIEW, false))
	{
		view3D.rotatingView = true;
#ifdef VIEW_CAPTURE_MOUSE_CURSOR // Wayland/GLFW has a bug where it doesn't update the mouse pos in between captures when not moved 
		glfwSetInputMode(glfwWindow, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
	#ifdef VIEW_RAW_MOUSE_MOVEMENT
		if (glfwRawMouseMotionSupported()) glfwSetInputMode(glfwWindow, GLFW_RAW_MOUSE_MOTION, GLFW_TRUE);
	#endif
#endif
	}
	if (view3D.rotatingView && !ImGui::IsKeyDown(KEY_ROTATE_VIEW))
	{
		view3D.rotatingView = false;
#ifdef VIEW_CAPTURE_MOUSE_CURSOR // Wayland/GLFW has a bug where it doesn't update the mouse pos in between captures when not moved 
		glfwSetInputMode(glfwWindow, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
	#ifdef VIEW_RAW_MOUSE_MOVEMENT
		if (glfwRawMouseMotionSupported()) glfwSetInputMode(glfwWindow, GLFW_RAW_MOUSE_MOTION, GLFW_FALSE);
	#endif
#endif
	}
	if (view3D.rotatingView)
	{
#ifndef VIEW_CAPTURE_MOUSE_CURSOR // Wayland/GLFW has a bug where it doesn't update the mouse pos in between captures when not moved 
		ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
#endif
		float mouseSensitivity = 0.005;
		view3D.pitch += mouseSensitivity*io.MouseDelta.y;
		view3D.pitch = std::clamp(view3D.pitch, 0.0f, (float)PI);
		view3D.heading += mouseSensitivity*io.MouseDelta.x;
		view3D.heading = std::fmod(view3D.heading, (float)PI*2);
		view3D.viewTransform.linear() = getRotationXYZ(Eigen::Vector3f(view3D.pitch, 0, view3D.heading));

		// Don't allow other mouse interactions while mouse is captured
		view3D.mouseIn = false;

		if (view3D.orbit)
		{
			VisFrameLock visFrame = visState.lockVisFrame(state.pipeline);
			view3D.target = visState.getPreferredTarget(visFrame);
			if (!view3D.target.hasNaN())
				view3D.viewTransform.translation() = view3D.target + view3D.viewTransform.linear() * Eigen::Vector3f(0, 0, -view3D.distance); 
		}
	}

	if (viewHovered && std::abs(io.MouseWheel) > 0.0001f)
	{
		if (view3D.orbit)
		{
			view3D.distance = std::max(0.001f, view3D.distance/(1.0f+io.MouseWheel*0.05f) - io.MouseWheel*0.0001f);
		}
	}


	/* Selection logic */

	const ImGuiKey KEY_SELECT = ImGuiKey_MouseLeft;
	const ImGuiKey KEY_SELECT_ABORT = ImGuiKey_MouseRight;

	bool updateCameraSelection = false;

	// Update selection bounds
	int selectBounds = handleSelectBounds(view3D, KEY_SELECT, KEY_SELECT_ABORT);
	if (selectBounds)
	{ // Bounded selection of markers (high priority) and cameras (low priority)
		bool updatedMarkerSelection = applyBoundedSelection(selectBounds, visState.markers.selectedIDs, visState.markers.boundedIDs);
		// Prioritise markers, but just feels unintuitive. Don't allow bounded selection of cameras
		//if (!updatedMarkerSelection)
		//	updateCameraSelection = applyBoundedSelection(selectBounds, visState.cameras.selectedIDs, visState.cameras.boundedIDs);
	}
	visState.markers.boundedIDs.clear();
	visState.cameras.boundedIDs.clear();

	// Tracked markers (high priority)
	multiSelection<uint32_t>(view3D, KEY_SELECT, 'M', 10, 5,
		visState.markers.selectedIDs, visState.markers.hoveredID, 0);
	visState.markers.hoveredID = CAMERA_ID_NONE;

	// Cameras (medium priority)
	updateCameraSelection |= multiSelection<CameraID>(view3D, KEY_SELECT, 'C', 8, 4,
			visState.cameras.selectedIDs, visState.cameras.hoveredID, CAMERA_ID_NONE);
	visState.cameras.hoveredID = CAMERA_ID_NONE;

	if (updateCameraSelection)
	{ // Update ground truth selection state in camera devices
		for (auto &camera : state.cameras)
		{
			bool oldSel = camera->embeddedState.interact & INTERACT_SELECTED;
			bool newSel = visState.cameras.selectedIDs.contains(camera->id);
			if (oldSel != newSel)
				CameraToggleSelectionState(*camera, false, true);
		}
	}

	{ // Target Marker selection (low priority)
		VisTargetLock visTarget = visState.lockVisTarget();
		if (visTarget)
			visState.updateVisTarget(visTarget);

		if (visTarget && visState.target.markerHovered >= 0 && clickRegister(view3D, { KEY_SELECT, 'T', visState.target.markerHovered, 20 }))
		{ // Different, much simplified selection mechanic than ordinaty transient markers, but still usable
			visState.target.markerSelect[visState.target.markerHovered] = !visState.target.markerSelect[visState.target.markerHovered];
		}
		visState.target.markerHovered = -1;
	}


	/* Finalise 3D View Interaction */

	if (view3D.clickReg.source != 0 && !ImGui::IsKeyDown(view3D.clickReg.key))
	{ // If click did not register after being released, clear it now
		LOG(LGUI, LDebug, "Clearing stale click %c %ld!", view3D.clickReg.source, view3D.clickReg.id);
		view3D.clickReg = {};
	}


	/**
	 * Overlay UI Layout
	 */

	if (view3D.selectingBounded && !view3D.selectBounds.center().hasNaN())
	{ // Show selection bounds
		ImVec2 boundsMin = ImVec2(view3D.selectBounds.min.x(), -view3D.selectBounds.max.y());
		ImVec2 boundsMax = ImVec2(view3D.selectBounds.max.x(), -view3D.selectBounds.min.y());
		boundsMin = boundsMin * viewWin->InnerRect.GetSize().x/2 + viewWin->InnerRect.GetCenter();
		boundsMax = boundsMax * viewWin->InnerRect.GetSize().x/2 + viewWin->InnerRect.GetCenter();
		ImGui::RenderFrame(boundsMin, boundsMax, IM_COL32(0xAA, 0xAA, 0xAA, 0x33), false);
	}

	static float sidePanelWidth = 200;
	float areaEnd = ImGui::GetContentRegionAvail().x + ImGui::GetStyle().WindowPadding.x; // To use instead of GetRightAlignedStartPos
	ImRect area3D(viewOrigin, viewOrigin + viewWin->InnerRect.GetSize()), areaSide;
	if (view3D.sidePanelOpen)
	{ // Reserve space for the side panel
		areaSide = area3D;
		areaSide.Min.x = area3D.Max.x - (sidePanelWidth + ImGui::GetStyle().WindowPadding.x);
		areaSide.Max.x -= ImGui::GetStyle().WindowPadding.x;
		areaSide.Min.y += ImGui::GetStyle().WindowPadding.y;
		areaSide.Max.y = areaSide.Min.y;
		assert(areaSide.GetWidth() == sidePanelWidth);

		areaEnd -= sidePanelWidth + ImGui::GetStyle().WindowPadding.x;
		area3D.Max.x -= sidePanelWidth + ImGui::GetStyle().WindowPadding.x;
	}


	/* 3D View Toolbar */

	ImGui::SetCursorPos(toolbarPos);

	BeginViewToolbar();

	if (ImGui::ImageButton("Orbit", icons().orbit, iconSize()))
	{
		view3D.explicitOrbit = !view3D.explicitOrbit;
		view3D.orbit = view3D.explicitOrbit;
	}
	ImGui::SetItemTooltip("Toggle Orbit View");
	ImGui::SameLine();

	if (!viewLabel.empty())
	{
		ImGui::TextUnformatted(viewLabel.c_str());
		ImGui::SameLine();
	}

	ImGui::SetCursorPosX(areaEnd - GetBarWidth(ImGui::GetFrameHeight(), 2));
	ImGui::BeginDisabled(true);
	ImGui::Button("?", SizeFrame());
	ImGui::EndDisabled();
	ImGui::SetItemTooltip("Move around with WASD/Arrow Keys\nMove Up/Down with E/Q\nLook around with Left Mouse Drag");

	ImGui::SameLine();

	if (ImGui::Button(ICON_LA_COG, SizeFrame()))
	{
		windows[WIN_VISUALISATION].open = true;
		ImGui::SetWindowFocus(windows[WIN_VISUALISATION].title.c_str());
	}
	ImGui::SetItemTooltip("Open visualisation options for both 3D View and Camera Views");

	EndViewToolbar();


	/* Side Panel */

	if (!view3D.sidePanelOpen)
	{
		ImGui::End();
		return;
	}

	bool showSidePanelContents = false;
	{
		ImGui::SetCursorPos(areaSide.Min);
		ImVec4 sideBG = ImGui::GetStyleColorVec4(ImGuiCol_ChildBg);
		sideBG.w = 0.3f;
		ImGui::PushStyleColor(ImGuiCol_ChildBg, sideBG);
		ImGui::SetNextWindowSizeConstraints(ImVec2(150, 0), ImVec2(FLT_MAX,FLT_MAX));
		showSidePanelContents = ImGui::BeginChild("Visualisation", ImVec2(0,0),
			ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AutoResizeX |
			ImGuiChildFlags_Borders | ImGuiChildFlags_TitleBar |
			ImGuiChildFlags_AlwaysUseWindowPadding, ImGuiWindowFlags_NoScrollbar, &view3D.sidePanelOpen);
		ImGui::PopStyleColor();
	}
	if (showSidePanelContents)
	{
		ImGui::Checkbox("Show Marker Rays", &visState.pipeline.showMarkerRays);

		if (visState.lockVisTarget())
		{
			BeginSection("Target Calibration");
			ImGui::Checkbox("Show View Cones", &visState.target.markerViewCones);
			ImGui::Checkbox("Show Observations", &visState.target.markerObservations);
			ImGui::Checkbox("Focus on Selection", &visState.target.focusOnMarkerSelection);
			EndSection();
		}

		bool delayedQuickCalib = quickActions.type == ACTION_START_QUICK_CALIB_SELECTION || quickActions.type == ACTION_START_QUICK_CALIB_CLUSTER;
		if (visState.markers.selectedIDs.size() > 3 || (visState.markers.selectedIDs.size() > 0 && delayedQuickCalib))
		{
			auto getSelectedRadius = [&]()
			{
				VisFrameLock visFrame = visState.lockVisFrame(state.pipeline);
				auto frame = *visFrame.frameIt;
				std::vector<Eigen::Vector3f> markers;
				markers.reserve(visState.markers.selectedIDs.size());
				for (auto &mk : frame->markers3D)
					if (mk.id > 0 && visState.markers.selectedIDs.contains(mk.id))
						markers.push_back(mk.pos);
				float maxMinDist = 10000.0f; // In meters
				for (auto &mk1 : markers)
				{
					float maxDist = 0.0f;
					for (auto &mk2 : markers)
						if (mk1 != mk2)
							maxDist = std::max(maxDist, (mk1-mk2).squaredNorm());
					maxMinDist = std::min(maxMinDist, maxDist);
				}
				return std::sqrt(maxMinDist);
			};
			static float selectedRadius;

			const char* delayIcons[] = { ICON_LA_HOURGLASS_START, ICON_LA_HOURGLASS_HALF, ICON_LA_HOURGLASS_END, ICON_LA_HOURGLASS };

			int selProgress = 3, clusterProgress = 3;
			if (quickActions.type == ACTION_START_QUICK_CALIB_SELECTION)
			{
				selProgress = std::min(3, (int)std::floor(dtS(quickActions.startTime, sclock::now())));
				if (selProgress >= 3)
				{
					quickActions.type = ACTION_NONE;
					StartQuickTargetCalib();
				}
			}
			else if (quickActions.type == ACTION_START_QUICK_CALIB_CLUSTER)
			{
				clusterProgress = std::min(3, (int)std::floor(dtS(quickActions.startTime, sclock::now())));
				if (clusterProgress >= 3)
				{
					quickActions.type = ACTION_NONE;
					StartQuickTargetCalib(selectedRadius * 1.5f);
				}
			}

			float width = sidePanelWidth - ImGui::GetStyle().WindowPadding.x*2;
			width -= ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x;

			ImGui::BeginDisabled(quickCalibTargetID != 0 || quickActions.type != ACTION_NONE);
			if (ImGui::Button("Target from Selected", ImVec2(width, 0)))
			{
				StartQuickTargetCalib();
			}
			ImGui::SetItemTooltip("Create new target from selected markers.");
			ImGui::SameLine();
			if (IconButton(delayIcons[selProgress], "sel"))
			{
				quickActions.type = ACTION_START_QUICK_CALIB_SELECTION;
				quickActions.startTime = sclock::now();
			}
			ImGui::SetItemTooltip("Delay action by 3 seconds to move target into position.");
			if (ImGui::Button("Target from Cluster", ImVec2(width, 0)))
			{
				StartQuickTargetCalib(getSelectedRadius() * 1.5f);
			}
			ImGui::SetItemTooltip("Create new target from selected markers and those immediately around them.");
			ImGui::SameLine();
			if (IconButton(delayIcons[clusterProgress], "cluster"))
			{
				selectedRadius = getSelectedRadius();
				quickActions.type = ACTION_START_QUICK_CALIB_CLUSTER;
				quickActions.startTime = sclock::now();
			}
			ImGui::SetItemTooltip("Delay action by 3 seconds to move target into position.");
			ImGui::EndDisabled();
		}
		else if (delayedQuickCalib)
		{ // Lost selected markers before delay finished
			quickActions.type = ACTION_NONE;
		}

		sidePanelWidth = ImGui::GetWindowWidth();
		areaSide.Max.y = areaSide.Min.y + ImGui::GetWindowHeight();
	}
	//else // TODO: Doesn't work, ImGui window of full size still blocks input
	//	areaSide.Max.y = areaSide.Min.y + ImGui::GetFrameHeight();
	ImGui::EndChild();

	//ImGui::SetCursorPos(ImVec2(areaSide.Min.x, areaSide.Max.y + ImGui::GetStyle().ItemSpacing.y));

	ImGui::End();
}

static void visualiseState3D(const ServerState &state, VisualisationState &visState, View3D &view3D, Eigen::Vector2i viewSize, float dT)
{
	const PipelineState &pipeline = state.pipeline;
	float visAspect = (float)viewSize.y()/viewSize.x();

	VisFrameLock visFrame = visState.lockVisFrame(pipeline);

	if (view3D.virtualCameraTrackerID != 0 && visFrame)
	{
		auto &frame = *visFrame.frameIt->get();
		auto trackRec = std::find_if(frame.trackers.begin(), frame.trackers.end(),
			[&](auto &t){ return t.id == view3D.virtualCameraTrackerID; });
		if (trackRec != frame.trackers.end() && trackRec->result.isTracked())
		{
			view3D.viewTransform = trackRec->pose.smoothed;
			view3D.viewTransform.linear() = view3D.viewTransform.rotation() * view3D.cameraOpticalTransform;
		}
	}

	view3D.orbit = view3D.virtualCameraTrackerID == 0 && (visFrame.target || view3D.explicitOrbit);
	if (view3D.orbit)
	{
		view3D.target = visState.getPreferredTarget(visFrame);
		if (!view3D.target.hasNaN())
			view3D.viewTransform.translation() = view3D.target + view3D.viewTransform.linear() * Eigen::Vector3f(0, 0, -view3D.distance); 
	}

	view3D.fInv = fInvFromFoV(view3D.virtualCameraTrackerID != 0? view3D.cameraFoV : view3D.viewFoV);
	visSetupView(view3D.getProj(visAspect), view3D.viewTransform.inverse());

	static float time = 15.0f;
	if (state.isStreaming)
		time += dT/6;

	visualiseSkybox(time);
	visualiseFloor();
	if (visState.room.showOrigin)
		visualiseOrigin(visState.room.origin, 1, 5);

	visState.cameras.hoveredID = CAMERA_ID_NONE;
	visState.cameras.boundedIDs.clear();
	for (auto &camera : state.cameras)
	{
		Eigen::Isometry3f cam = camera->pipeline->calib.transform.cast<float>();
		float flareSq = 8*8 * PixelSize*PixelSize;
		bool hovered = false;
		if (!view3D.selectBounds.center().hasNaN() || view3D.mouseIn)
		{
			// Align hit sphere with mesh, not origin of camera
			auto circle = sphereHitProjection(view3D.viewTransform, view3D.fInv/visAspect,
				cam.translation() + cam.rotation().col(2) * 0.1f, 0.1f);
			/* if (!view3D.selectBounds.center().hasNaN())
			{
				hovered = view3D.selectBounds.extendedBy(std::sqrt(circle.sizeSq+flareSq)).includes(circle.pos);
				if (hovered) visState.cameras.boundedIDs.insert(camera->id);
			}
			else */ if (view3D.mouseIn)
			{
				hovered = (circle.pos - view3D.mousePos).squaredNorm() < circle.sizeSq+flareSq;
				if (hovered) visState.cameras.hoveredID = camera->id;
			}
		}

		if (pipeline.isSimulationMode)
			visualiseCamera(camera->pipeline->simulation.calib.transform.cast<float>(), { 0.2f, 0.6f, 0.2f, 1.0f });

		float fac = hovered? 1.666f : 1.0f;
		visualiseCamera(cam, {
			fac * (camera->pipeline->disabled? 0.6f : 0.3f),
			fac * (camera->embeddedState.interact & INTERACT_SELECTED? 0.6f : 0.3f),
			fac * (camera->embeddedState.interact & INTERACT_FOCUSED? 0.6f : 0.3f),
			1.0f });
	}

	if (visState.pipeline.showMarkerRays && visFrame)
	{
		auto &frame = *visFrame.frameIt->get();
		for (int c = 0; c < frame.cameras.size(); c++)
			visualiseRays(state.cameras[c]->pipeline->calib, frame.cameras[c].points2D, frame.cameras[c].blobUse);
	}

	if ((visState.pipeline.showClustersTri3D || visState.pipeline.showClusters2DTri) && visFrame && visFrame.isRealtimeFrame)
	{ // Only for realtime frames (e.g. no inspecting frames in target calib later)
		thread_local std::vector<VisModel> clusters;
		clusters.clear();
		if (visState.pipeline.showClustersTri3D)
		{
			for (auto &cluster : visFrame.frameIt->get()->clusterTri3D)
			{
				clusters.emplace_back(
					composeCovarianceTransform(cluster.center, cluster.covariance, 3),
					Color{ 0.4f, 0.8f, 0.2f, 0.6f });
			}
		}
		if (visState.pipeline.showClusters2DTri)
		{
			for (auto &cluster : visFrame.frameIt->get()->cluster2DTri)
			{
				clusters.emplace_back(
					composeCovarianceTransform(cluster.center, cluster.covariance, 3),
					Color{ 0.4f, 0.8f, 0.2f, 0.6f });
			}
		}
		if (!clusters.empty())
		{
			glDepthMask(GL_FALSE);
			glEnable(GL_CULL_FACE);
			glCullFace(GL_BACK);
			visualiseMeshesDepthSorted(clusters, smoothSphereMesh);
			glDisable(GL_CULL_FACE);
			glDepthMask(GL_TRUE);
		}
	}

	if (visState.rotationGeneration.visualise)
		visualRotationGenAnalysis(visState, pipeline.params.detect.rotGen);

	if (visFrame.target)
	{ // Only show target calibration data, not real-time state
		visState.updateVisTarget(visFrame.target);

		auto calibs = pipeline.getCalibs();

		if (visFrame.target.hasObs() && visFrame.target.hasPose && visState.target.markerObservations)
		{ // Show show observations ray for each marker
			visualiseVisTargetObservations(calibs, visState, visFrame.target);
		}

		if (visFrame.target.hasObs() && visFrame.target.hasPose)
		{ // Draw observation rays for focused cameras, if any
			visualiseVisTargetObsCameraRays(calibs, visState, visFrame.target);
		}

		if (visFrame.target.hasObs() && visFrame.target.hasPose && visState.targetCalib.selectedObservation >= 0)
		{ // Draw all observation rays of a selected sequence
			auto obs_lock = pipeline.seqDatabase.contextualRLock();
			int selObs = visState.targetCalib.selectedObservation;
			if (selObs >= 0 && obs_lock->markers.size() > selObs)
				visualiseMarkerSequenceRays(calibs, visFrame.target, obs_lock->markers[selObs], selObs);
		}

		// Draw marker visualisation of the current target and its related state
		static std::vector<VisPoint> markerPoints;
		static std::vector<int> markerIndices;
		markerPoints.clear();
		markerIndices.clear();
		visualiseVisTargetMarkers(pipeline, visState, visFrame.target, markerPoints, markerIndices);

		if (view3D.mouseIn)
		{ // Inject UI interaction into 3D marker spheres before rendering
			int interacting = probePointCloudPos2D(markerPoints, view3D.viewTransform, view3D.fInv/visAspect, view3D.mousePos);
			if (interacting >= 0)
			{
				markerPoints[interacting].color = highlightColor8(markerPoints[interacting].color);
				if (markerIndices[interacting] >= 0)
					visState.target.markerHovered = markerIndices[interacting];
			}
			else visState.target.markerHovered = -1;
		}
		// Draw transparent spheres
		visualisePointsSpheresDepthSorted(markerPoints);

		// Draw transparent cones sticking out of spheres
		if (visState.target.markerViewCones)
		{ // Show calculated directionality and field of view of each marker
			visualiseVisTargetViewCones(calibs, visState, visFrame.target);
		}

		return;
	}

	thread_local std::vector<std::pair<VisPoint, VisPoint>> imuAccelLines;
	imuAccelLines.clear();
	Color colIMUQuatRaw = Color{ 0.1f, 0.1f, 1.0f, 1.0f };
	Color colIMUQuatFiltered = Color{ 1.0f, 0.1f, 0.1f, 1.0f };
	Color colIMUDir = Color{ 1.0f, 0.1f, 0.1f, 1.0f };
	float accelScale = 0.1f;
	if (!GetState().isStreaming)
	{
		for (auto &imu : pipeline.record.imus)
		{
			if (!imu || !imu->isFused) continue;
			auto view = imu->samplesFused.getView();
			if (view.empty()) continue;
			Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
			pose.linear() = view.back().quat.toRotationMatrix();
			pose.translation() = Eigen::Vector3f(0,0,1);
			visualisePose(pose, colIMUQuatRaw, 0.2f, 4.0f);
			imuAccelLines.emplace_back(
				VisPoint{ pose.translation(), colIMUDir },
				VisPoint{ pose.translation()+view.back().accel*accelScale, colIMUDir }
		 	);
		}
	}
	else if (visState.tracking.showOrphanedIMUs)
	{
		std::unique_lock processing_lock(pipeline.processingMutex, std::chrono::milliseconds(50));
		if (processing_lock.owns_lock())
		{
			for (auto &tracker : pipeline.tracking.orphanedIMUs)
			{
				visualisePose(tracker.obs.pose.filtered, colIMUQuatFiltered, 0.2f, 4.0f);
				Eigen::Vector3f dir = tracker.inertial.fusion.accel.cast<float>();
				imuAccelLines.emplace_back(
					VisPoint{ tracker.obs.pose.filtered.translation(), colIMUDir },
					VisPoint{ tracker.obs.pose.filtered.translation()+dir*accelScale, colIMUDir }
				);
			}
			
			for (auto &tracker : pipeline.tracking.trackedTargets)
			{
				{
					Eigen::Vector3f dir = tracker.filter.state.velocity().cast<float>();
					Eigen::Vector3f pos = tracker.obs.pose.filtered.translation();
					imuAccelLines.emplace_back(
						VisPoint{ pos, colIMUDir },
						VisPoint{ pos+dir*accelScale, colIMUDir }
					);
				}
				if (tracker.inertial)
				{
					Eigen::Vector3f dir = tracker.inertial.fusion.imuVelocity.cast<float>();
					Eigen::Vector3f pos = tracker.obs.pose.filtered.translation();
					imuAccelLines.emplace_back(
						VisPoint{ pos, Color{ 0.5f, 0.1f, 0.1f, 1.0f } },
						VisPoint{ pos+dir*accelScale, Color{ 0.5f, 0.1f, 0.1f, 1.0f } }
					);
				}
				/* if (tracker.inertial)
				{
					Eigen::Vector3f dir = tracker.inertial.fusion.accel.cast<float>();
					Eigen::Vector3f pos = tracker.pose.filtered.translation();
					imuAccelLines.emplace_back(
						VisPoint{ pos, Color{ 0.1f, 0.5f, 0.1f, 1.0f } },
						VisPoint{ pos+dir*accelScale, Color{ 0.1f, 0.5f, 0.1f, 1.0f } }
					);
				} */
				/* if (tracker.inertial)
				{
					Eigen::Vector3f dir = tracker.filter.state.getCombinedQuaternion().cast<float>().conjugate() * -Eigen::Vector3f::UnitZ();
					Eigen::Vector3f pos = tracker.pose.filtered.translation();
					imuAccelLines.emplace_back(
						VisPoint{ pos, Color{ 0.1f, 0.1f, 1.0f, 1.0f } },
						VisPoint{ pos+dir*accelScale, Color{ 0.1f, 0.1f, 1.0f, 1.0f } }
					);
				}
				if (tracker.inertial)
				{
					Eigen::Vector3f dir = tracker.inertial.fusion.accelLocal.cast<float>();
					Eigen::Vector3f pos = tracker.pose.filtered.translation();
					imuAccelLines.emplace_back(
						VisPoint{ pos, Color{ 0.1f, 0.1f, 0.5f, 1.0f } },
						VisPoint{ pos+dir*accelScale, Color{ 0.1f, 0.1f, 0.5f, 1.0f } }
					);
				} */
				/* if (tracker.inertial)
				{
					Eigen::Vector3f dir = tracker.inertial.fusion.tangentialVelocity.cast<float>();
					Eigen::Vector3f pos = tracker.pose.filtered * tracker.inertial.calibration.offset.cast<float>();
					imuAccelLines.emplace_back(
						VisPoint{ pos, Color{ 1.0f, 1.0f, 0.1f, 1.0f } },
						VisPoint{ pos+dir*accelScale, Color{ 1.0f, 1.0f, 0.1f, 1.0f } }
					);
				} */
				/* if (tracker.inertial)
				{
					Eigen::Vector3f dir = tracker.filter.state.angularVelocity().cast<float>();
					Eigen::Vector3f pos = tracker.pose.filtered.translation();
					imuAccelLines.emplace_back(
						VisPoint{ pos, Color{ 0.1f, 0.5f, 0.1f, 1.0f } },
						VisPoint{ pos+dir*accelScale, Color{ 0.1f, 0.5f, 0.1f, 1.0f } }
					);
				}
				if (tracker.inertial)
				{
					Eigen::Vector3f dir = tracker.inertial.fusion.angularVelocity.cast<float>();
					Eigen::Vector3f pos = tracker.pose.filtered.translation();
					imuAccelLines.emplace_back(
						VisPoint{ pos, Color{ 1.0f, 0.1f, 1.0f, 1.0f } },
						VisPoint{ pos+dir*accelScale, Color{ 1.0f, 0.1f, 1.0f, 1.0f } }
					);
				} */
			}
		}
	}

	visualiseLines(imuAccelLines, 2.0f);

	// Else, show real-time situation
	if (!visFrame) return;
	auto &frame = *visFrame.frameIt->get();
	auto &track = pipeline.params.track;

	thread_local std::vector<VisModel> covariances;
	covariances.clear();

	auto &debugVis = visState.targetMatching.debug;
	bool debugging = state.pipeline.phase == PHASE_Tracking && debugVis.trackerID == visState.tracker.focusedID &&
		debugVis.frameNum >= 0 && debugVis.frameNum == frame.num;
	for (auto &trackRecord : frame.trackers)
	{
		if (!trackRecord.result.isDetected() && !trackRecord.result.isTracked()) continue;
		auto trackerIt = std::find_if(state.trackerConfigs.begin(), state.trackerConfigs.end(),
			[&](auto &t){ return t.id == trackRecord.id; });
		if (trackerIt == state.trackerConfigs.end()) continue;
		auto tracker = *trackerIt;
		bool trackerDebugged = debugging && debugVis.trackerID == tracker.id;
		bool hidePose = view3D.virtualCameraTrackerID == tracker.id; // Obstructing view
		if (tracker.type == TrackerConfig::TRACKER_MARKER)
		{
			// TODO: Render marker
			continue;
		}
		if (tracker.type == TrackerConfig::TRACKER_VIRTUAL)
		{
			if (hidePose) continue;
			const Color colVirtual = Color{ 0.5f, 0.1f, 0.7f, 0.6f };
			const Color colObserved = Color{ 0.4f, 0.8f, 0.2f, 0.6f };
			visualisePose(trackRecord.pose.filtered, colVirtual, 0.15f, 2.0f);
			visualisePose(trackRecord.pose.observed, colObserved, 0.15f, 2.0f);

			if (!trackRecord.visual) continue;

			auto &relations = trackRecord.visual->virtualRelations;
			auto &subtrackers = trackRecord.visual->virtualSubtrackers;

			std::vector<std::pair<VisPoint,VisPoint>> edges(
				(visState.virtTrackers.showRelations? relations.size() : 0) + 
				(visState.virtTrackers.debugRelationsReverse? subtrackers.size() : 0) + 
				(visState.virtTrackers.debugUpVectors? subtrackers.size() : 0));
			int edgeBaseIndex = 0;
			if (visState.virtTrackers.showRelations)
			{
				const Color8 colOffset = Color{ 1.0, 0.1, 0.4, 0.8 };
				for (int i = 0; i < relations.size(); i++)
				{
					int j = edgeBaseIndex + i;
					edges[i].first = { trackRecord.pose.filtered.translation(), colOffset };
					edges[i].second = { trackRecord.pose.filtered.translation() + relations[j], colOffset };
				}
				edgeBaseIndex += relations.size();
			}
			if (visState.virtTrackers.debugRelationsReverse)
			{
				const Color8 colRelation = Color{ 0.7f, 0.6f, 0.2f, 0.6f };
				for (int i = 0; i < subtrackers.size(); i++)
				{
					int j = edgeBaseIndex + i;
					edges[j].first = { subtrackers[i].position, colRelation };
					edges[j].second = { subtrackers[i].position + subtrackers[i].relation, colRelation };
				}
				edgeBaseIndex += subtrackers.size();
			}
			if (visState.virtTrackers.debugUpVectors)
			{
				const Color8 colRelation = Color{ 0.4f, 0.2f, 0.7f, 0.8f };
				for (int i = 0; i < subtrackers.size(); i++)
				{
					int j = edgeBaseIndex + i;
					edges[j].first = { subtrackers[i].position, colRelation };
					edges[j].second = { subtrackers[i].position + subtrackers[i].upAxis, colRelation };
				}
				edgeBaseIndex += subtrackers.size();
			}
			if (visState.tracking.showTargetFiltered)
				covariances.emplace_back(composeCovarianceTransform(
					trackRecord.pose.filtered.translation(), trackRecord.pose.filteredCov.topLeftCorner<3,3>().cast<float>(),
					visState.tracking.scaleCovariance), colVirtual);
			if (visState.tracking.showTargetObserved)
				covariances.emplace_back(composeCovarianceTransform(
					trackRecord.pose.observed.translation(), trackRecord.pose.observedCov.topLeftCorner<3,3>().cast<float>(),
					visState.tracking.scaleCovariance), colObserved);
			if (visState.tracking.showCovarianceRot)
			{ // Visualise rotational covariance rings around pose cross
				// TODO: Show different rotational covariances somehow (predicted, observed, filtered)
				visualiseRotationalCovariance(trackRecord.pose.filtered, trackRecord.pose.filteredCov.bottomRightCorner<3,3>().cast<float>(),
					visState.tracking.scaleCovariance, 0.2f);
			}
			
			assert(edgeBaseIndex == edges.size());
			visualiseLines(edges, 1);

			continue;
		}
		if (tracker.type != TrackerConfig::TRACKER_TARGET) continue;
		auto &target = tracker.calib;

		Color colPredicted = Color{ 0.2f, 0.2f, 0.8f, 1.0f };
		Color colObserved = Color{ 0.4f, 0.8f, 0.2f, 0.6f };
		Color colFiltered = Color{ 0.5f, 0.1f, 0.1f, 0.6f };

		// Visualise visible target markers used for tracking
		thread_local std::vector<VisPoint> markers;
		markers.resize(target.markers.size()*3 + visState.tracking.trailLength*3);
		for (auto &pt : markers) pt.color.a = 0.0f;

		if (visState.tracking.showTargetPredicted && trackRecord.ext)
		{ // Show target markers in predicted pose
			if (trackRecord.result.isTracked() && trackRecord.visual)
				updateTargetMarkerVis(pipeline, target, trackRecord.visual->visibleMarkers,
					trackRecord.ext->predicted, colPredicted, 0.5f, &markers[target.markers.size()*1]);
			if (!hidePose) visualisePose(trackRecord.ext->predicted, colPredicted, 0.2f, 2.0f);
		}
		if (!hidePose && visState.tracking.showInertialIntegrated && trackRecord.ext)
			visualisePose(trackRecord.ext->inertialIntegrated, Color{ 0.5f, 0.1f, 1.0f, 1.0f }, 0.2f, 2.0f);
		if (!hidePose && visState.tracking.showInertialFused && trackRecord.ext)
			visualisePose(trackRecord.ext->inertialFused, Color{ 0.1f, 0.6f, 1.0f, 1.0f }, 0.2f, 2.0f);
		if (!hidePose && visState.tracking.showInertialFiltered && trackRecord.ext)
			visualisePose(trackRecord.ext->inertialFiltered, Color{ 0.1f, 1.0f, 0.6f, 1.0f }, 0.2f, 2.0f);
		if (!hidePose && visState.tracking.showPoseExtrapolated && trackRecord.ext)
			visualisePose(trackRecord.ext->extrapolated, colIMUQuatFiltered, 0.2f, 2.0f);

		if (visState.tracking.showTargetObserved && trackRecord.result.isTracked())
		{ // Show target markers in observed pose
			if (trackRecord.visual)
				updateTargetMarkerVis(pipeline, target, trackRecord.visual->visibleMarkers,
					trackRecord.pose.observed, colObserved, 0.7f, &markers[target.markers.size()*0]);
			if (!hidePose) visualisePose(trackRecord.pose.observed, colObserved, 0.2f, 2.0f);
		}

		if (visState.tracking.showTargetFiltered && trackRecord.result.isTracked())
		{ // Show target markers in filtered pose
			if (trackRecord.visual)
				updateTargetMarkerVis(pipeline, target, trackRecord.visual->visibleMarkers,
					trackRecord.pose.filtered, colFiltered, 1.0f, &markers[target.markers.size()*2]);
			if (!hidePose) visualisePose(trackRecord.pose.filtered, colFiltered, 0.2f, 4.0f);
		}

		if (visState.tracking.showSearchBounds && trackRecord.ext)
		{ // Show search bounds
			// Add positional uncertainty in target-space (rotated by prediction) to target-local bounds
			Eigen::Vector3f uncertainty = sampleCovarianceUncertainty<float,3>(trackRecord.ext->predictedCov.topLeftCorner<3,3>().cast<float>(),
				track.uncertaintySigma, track.minStdDev3D*track.minStdDev3D, trackRecord.ext->predicted.rotation());
			uncertainty += Eigen::Vector3f::Constant(pipeline.params.track.addUncertainty3D);
			auto bounds = target.bounds.extendedBy(uncertainty);
			auto corners = transformBounds(trackRecord.ext->predicted.iso(), bounds);

			Color8 col = Color{ 1.0, 0.1, 0.1, 1.0 };
			std::vector<std::pair<VisPoint,VisPoint>> edges = {
				// Face cols[0]
				{ { corners[0], col }, { corners[1], col } },
				{ { corners[1], col }, { corners[2], col } },
				{ { corners[2], col }, { corners[3], col } },
				{ { corners[3], col }, { corners[0], col } },
				// Face cols[3]
				{ { corners[4], col }, { corners[5], col } },
				{ { corners[5], col }, { corners[6], col } },
				{ { corners[6], col }, { corners[7], col } },
				{ { corners[7], col }, { corners[4], col } },
				// "Struts"
				{ { corners[0], col }, { corners[4], col } },
				{ { corners[1], col }, { corners[5], col } },
				{ { corners[2], col }, { corners[6], col } },
				{ { corners[3], col }, { corners[7], col } }
			};
			visualiseLines(edges, 2);
		}

		// For covariances and trails
		colPredicted.a = 0.4f;
		colObserved.a = 0.4f;
		colFiltered.a = 0.4f;

		auto enterCovariances = [&](TrackerRecord &trk)
		{
			if (visState.tracking.showTargetFiltered)
				covariances.emplace_back(composeCovarianceTransform(
					trk.pose.filtered.translation(), trk.pose.filteredCov.topLeftCorner<3,3>().cast<float>(),
					visState.tracking.scaleCovariance), colFiltered);
			if (visState.tracking.showTargetPredicted && trk.ext)
				covariances.emplace_back(composeCovarianceTransform(
					trk.ext->predicted.translation(), trk.ext->predictedCov.topLeftCorner<3,3>().cast<float>(),
					visState.tracking.scaleCovariance), colPredicted);
			if (visState.tracking.showTargetObserved)
				covariances.emplace_back(composeCovarianceTransform(
					trk.pose.observed.translation(), trk.pose.observedCov.topLeftCorner<3,3>().cast<float>(),
					visState.tracking.scaleCovariance), colObserved);
		};

		auto trailIt = visFrame.frameIt;
		for (int i = 0; i < visState.tracking.trailLength; i++)
		{
			if (trailIt == visFrame.frames.begin()) break;
			trailIt--;
			if (!trailIt->get() || !trailIt->get()->finishedProcessing) continue;
			auto trailPt = &markers[target.markers.size()*3+i*3];
			auto pastTrack = std::find_if(trailIt->get()->trackers.begin(), trailIt->get()->trackers.end(),
				[&](auto &t){ return t.id == trackRecord.id; });
			if (pastTrack == trailIt->get()->trackers.end()) continue;
			if (visState.tracking.showCovariancePos)
			{ // Show covariances, not just points
				enterCovariances(*pastTrack);
				continue;
			}
			if (visState.tracking.showTargetPredicted && pastTrack->ext)
				trailPt[0] = { pastTrack->ext->predicted.translation(), colPredicted, 0.001f };
			if (visState.tracking.showTargetObserved)
				trailPt[1] = { pastTrack->pose.observed.translation(), colObserved, 0.001f };
			if (visState.tracking.showTargetFiltered)
				trailPt[2] = { pastTrack->pose.filtered.translation(), colFiltered, 0.002f };
		}

		if (!hidePose && visState.tracking.showCovarianceSamples && (trackRecord.match2D || trackerDebugged))
		{ // Visualise samples on covariance ellipsoid shell
			thread_local std::vector<VisPoint> samples;
			const auto &tgtMatch = !trackerDebugged? *trackRecord.match2D.get() :
				(debugVis.showInitial? debugVis.initialMatch2D :
					(debugVis.showEdited? debugVis.editedMatch2D : debugVis.targetMatch2D));
			samples.clear();
			Color devCol = { 1.0f, 1.0f, 1.0f, 1.0f };
			Color hypCol = { 0.5f, 1.0f, 1.0f, 0.4f };
			auto &covParam = track.filter.pose.cov;
			float posNorm = 1.0f/(covParam.sampleRangePos*covParam.sampleRangePos);
			float rotNorm = 1.0f/(covParam.sampleRangeRot*covParam.sampleRangeRot);
			for (auto &sample : tgtMatch.hessianSamples)
			{
				float pos = sample.first.head<3>().squaredNorm()*posNorm, rot = sample.first.tail<3>().squaredNorm()*rotNorm;
				samples.emplace_back(
					tgtMatch.pose.translation() + (sample.first.head<3>() * visState.tracking.covSamplesScaling),
					lerp(devCol, hypCol, rot/(pos+rot)),
					std::min(10.0f*PixelSize, std::max(0.1f*PixelSize, sample.second)) * visState.tracking.covSamplesSize
				);
			}
			visualisePointsSpheres(samples);

			if (visState.tracking.showCovariancePos && !tgtMatch.hessianSamples.empty())
			{
				CovarianceMatrix hessian = fitHessianToSamples(tgtMatch.hessianSamples);
				Eigen::Matrix3f covariance = covarianceFromHessian(track.filter.pose.cov, hessian).topLeftCorner<3,3>();
				covariances.emplace_back(composeCovarianceTransform(
					tgtMatch.pose.translation(), covariance,
					visState.tracking.scaleCovariance), Color{ 0.5f, 0.6f, 0.2f, 0.4f });
			}
			if (visState.tracking.showCovariancePos)
			{ // This is the old fixed covariance
				Eigen::Matrix3f covariance = track.filter.getSyntheticCovariance<float>().topLeftCorner<3,3>() * track.filter.trackSigma*track.filter.trackSigma;
				covariances.emplace_back(composeCovarianceTransform(
					tgtMatch.pose.translation(), covariance,
					visState.tracking.scaleCovariance), Color{ 0.2f, 0.5f, 0.8f, 0.4f });
			}
		}
		else if (!hidePose && visState.tracking.showCovariancePos)
		{ // Visualise positional covariance ellipsoids
			enterCovariances(trackRecord);
			if (visState.tracking.showTargetObserved && trackerDebugged)
			{
				covariances.pop_back(); // Replace observed with debugging state
				const auto &tgtMatch = debugVis.showInitial? debugVis.initialMatch2D :
					(debugVis.showEdited? debugVis.editedMatch2D : debugVis.targetMatch2D);
				covariances.emplace_back(composeCovarianceTransform(
					tgtMatch.pose.translation(), tgtMatch.covariance.topLeftCorner<3,3>(),
					visState.tracking.scaleCovariance), colObserved);
			}
		}
		if (!hidePose && visState.tracking.showCovarianceRot)
		{ // Visualise rotational covariance rings around pose cross
			// TODO: Show different rotational covariances somehow (predicted, observed, filtered)
			visualiseRotationalCovariance(trackRecord.pose.filtered, trackRecord.pose.filteredCov.bottomRightCorner<3,3>().cast<float>(),
				visState.tracking.scaleCovariance, 0.2f);
		}

		visualisePointsSpheresDepthSorted(markers);
	}

	thread_local std::vector<VisPoint> markerPoints;
	markerPoints.clear();

	Color8 colorC = Color{ 1.0f, 0.3f, 0.6f, 0.8f }, colorNC = Color{ 0.6f, 0.3f, 1.0f, 0.8f },
		colorCov = Color{ 0.6f, 0.3f, 1.0f, 0.3f }, colorSearchCov = Color{ 0.9f, 0.9f, 0.2f, 0.3f };
	int i = 0;
	for (auto &mk : frame.markers3D)
	{
		Color8 color = mk.confidence < pipeline.params.tri.minIntersectionConfidence? colorNC : colorC;
		bool selected = mk.id > 0 && visState.markers.selectedIDs.contains(mk.id);
		if (selected) color = highlightColor8(color, 2.0f);
		markerPoints.emplace_back(mk.pos, color, mk.size);
		if (frame.markersCov.size() <= i || !visState.markers.showCovarianceIn3DView) continue;
		covariances.emplace_back(composeCovarianceTransform(
			mk.pos, frame.markersCov[i++].cast<float>(),
			pipeline.params.marker.uncertaintySigma * visState.markers.scaleCovariance), colorCov);
	}

	if (!view3D.selectBounds.center().hasNaN())
	{ // Inject UI interaction into 3D marker spheres before rendering
		std::vector<int> boundedIndices = probePointCloudBounds2D(markerPoints, view3D.viewTransform, view3D.fInv/visAspect, view3D.selectBounds);
		visState.markers.boundedIDs.clear();
		for (int mk : boundedIndices)
		{
			int id = frame.markers3D[mk].id;
			if (id == 0) continue; // Triangulation, not tracked
			markerPoints[mk].color = highlightColor8(markerPoints[mk].color, 1.4f);
			visState.markers.boundedIDs.insert(id);
		}
	}
	else if (view3D.mouseIn)
	{ // Inject UI interaction into 3D marker spheres before rendering
		int interacting = probePointCloudPos2D(markerPoints, view3D.viewTransform, view3D.fInv/visAspect, view3D.mousePos);
		visState.markers.hoveredID = 0;
		if (interacting >= 0 && frame.markers3D[interacting].id > 0)
		{
			markerPoints[interacting].color = highlightColor8(markerPoints[interacting].color, 1.4f);
			visState.markers.hoveredID = frame.markers3D[interacting].id;
		}
	}

	if (visState.markers.showAllSearchesIn3DView || visState.markers.showMissingSearchesIn3DView)
	{
		for (auto &search : frame.markerSearch)
		{
			if (search.found && !visState.markers.showAllSearchesIn3DView) continue;
			covariances.emplace_back(composeCovarianceTransform(
				search.predPos, search.predCov.cast<float>(),
				pipeline.params.marker.uncertaintySigma * visState.markers.scaleCovariance), colorSearchCov);
		}
	}

	if (pipeline.isSimulationMode && visFrame.altFrameIt.accessible())
	{
		Color8 colorSim = Color{ 0.0f, 0.9f, 0.2f, 1.0f };
		for (auto &tri : visFrame.altFrameIt->get()->markers3D)
			markerPoints.emplace_back(tri.pos, colorSim, tri.size/2);
	}

	if (pipeline.phase == PHASE_Calibration_Point)
	{
		auto room = pipeline.pointCalib.room.contextualRLock();
		Color8 col = Color{ 0.6f, 1.0f, 0.1f, 0.6f };
		for (auto &pt : room->floorPoints)
		{
			if (pt.sampleCount > 3)
				markerPoints.emplace_back(pt.pos.cast<float>(), col, 0.02f);
		}
	}

	if (pipeline.isSimulationMode)
	{
		auto sim_lock = pipeline.simulation.contextualRLock();
		Color8 gtCol = Color{ 1.0f, 0.0f, 0.8f, 0.6f };
		for (const auto &object : sim_lock->objects)
		{
			if (!object.enabled) continue;
			for (const auto &pt : object.target.markers)
				markerPoints.emplace_back(object.pose * pt.pos, gtCol, 0.01f*0.5f);
		}
		for (const auto &pt : sim_lock->points)
			markerPoints.emplace_back(pt.pos, gtCol, sim_lock->pointSim.pointSize);
	}

	if (!covariances.empty())
	{ // Visualise positional covariance ellipsoids
		glDepthMask(GL_FALSE);
		glEnable(GL_CULL_FACE);
		glCullFace(GL_BACK);
		visualiseMeshesDepthSorted(covariances, smoothSphereMesh);
		glDisable(GL_CULL_FACE);
		glDepthMask(GL_TRUE);
	}

	visualisePointsSpheresDepthSorted(markerPoints);
}

static void visualRotationGenAnalysis(const VisualisationState &visState, const RotationGenerationParameters &gen)
{
	auto sphere = visState.rotationGeneration;

	std::vector<Eigen::Quaternionf> rotations(gen.rollAxisShells*gen.shellPoints);
	for (int r = 0; r < gen.rollAxisShells; r++)
	{
		float rollAngle = 2*PI * ((float)r)/gen.rollAxisShells; // TODO: Affect with spread
		for (int i = 0; i < gen.shellPoints; i++)
			rotations[r*gen.shellPoints + i] = generateRotation(gen, r % gen.shells.size(), i, rollAngle);
	}

	StatDistf all = {};
	StatDistf min1 = {}, min2 = {}, min3 = {};
	StatDistf roll1 = {}, roll2 = {}, roll3 = {};
	std::vector<MultipleExtremum<float, 3>> minXYAngles(rotations.size(), 10000);
	std::vector<MultipleExtremum<float, 3>> minRollAngles(rotations.size(), 10000);
	for (int i = 0; i < rotations.size(); i++)
	{
		for (int j = i+1; j < rotations.size(); j++)
		{
			float angle = Eigen::AngleAxisf(rotations[i] * rotations[j].conjugate()).angle() * 180/PI;
			assert(!std::isnan(angle));
			assert(angle > 0.001f);
			if (i/gen.shellPoints == j/gen.shellPoints)
			{
				minXYAngles[i].min(angle);
				minXYAngles[j].min(angle);
			}
			else
			{
				minRollAngles[i].min(angle);
				minRollAngles[j].min(angle);
			}
			all.update(angle);
		}
		min1.update(minXYAngles[i].rank[0]);
		min2.update(minXYAngles[i].rank[1]);
		min3.update(minXYAngles[i].rank[2]);
		roll1.update(minRollAngles[i].rank[0]);
		roll2.update(minRollAngles[i].rank[1]);
		roll3.update(minRollAngles[i].rank[2]);
	}
	LOG(LGUI, LInfo, "%d rotations, %d pairwise distances, minimums:",
		(int)rotations.size(), all.num);
	LOG(LGUI, LInfo, "XY  : 1: [%f - %f - %f]  2: [%f - %f - %f]  3: [%f - %f - %f]",
		min1.min, min1.avg, min1.max, min2.min, min2.avg, min2.max, min3.min, min3.avg, min3.max);
	LOG(LGUI, LInfo, "Roll: 1: [%f - %f - %f]  2: [%f - %f - %f]  3: [%f - %f - %f]",
		roll1.min, roll1.avg, roll1.max, roll2.min, roll2.avg, roll2.max, roll3.min, roll3.avg, roll3.max);

	std::vector<VisPoint> visPoints;
	std::vector<VisPoint> visAngles;
	std::vector<std::pair<VisPoint,VisPoint>> visLines;
	visPoints.reserve((gen.rollAxisShells-sphere.hideRollShells) * (gen.shellPoints-sphere.hideShellPoints));
	visAngles.reserve((gen.rollAxisShells-sphere.hideRollShells) * (gen.shellPoints-sphere.hideShellPoints));
	for (int r = 0; r < gen.rollAxisShells-sphere.hideRollShells; r++)
	{
		float radius = std::pow(sphere.shellRadiusIncrease, r);

		ImVec4 col = ImPlot::GetColormapColor(r);
		for (int i = 0; i < gen.shellPoints-sphere.hideShellPoints; i++)
		{
			int index = r*gen.shellPoints + i;
			auto point = generateSpherePoint(gen, r % gen.shells.size(), i);
			auto quat = rotations[index];

			Eigen::Vector3f tip = (quat * Eigen::Vector3f(0,0,1));
			Eigen::Vector3f side = (quat * Eigen::Vector3f(0.05f,0,1));
			visLines.emplace_back(
				VisPoint { sphere.sphereOrigin + tip * radius, Color{col.x, col.y, col.z,1.0f} },
				VisPoint { sphere.sphereOrigin + side * radius, Color{col.x, col.y, col.z,1.0f} }
			);

			float exc = minXYAngles[index].rank[0] > sphere.minNeighbourAngle? 0.3f : 0.0f;
			visPoints.emplace_back(sphere.sphereOrigin + point * radius, Color{col.x, col.y-exc, col.z-exc,1.0f}, sphere.pointSize);

			auto vector = flexkalman::util::quat_ln(quat);
			visAngles.emplace_back(sphere.boxOrigin + vector * sphere.boxScale, Color{col.x, col.y, col.z,1.0f}, sphere.pointSize );
		}
	}
	visualisePointsSprites(visPoints, true);
	visualisePointsSprites(visAngles, true);
	visualiseLines(visLines, 2);
}

void View3D::setVirtualCamera(const TrackerConfig &tracker)
{
	virtualCameraTrackerID = tracker.id;
	cameraFoV = tracker.cameraFoV;
	// Transform so that optical axis is positive Z, and upwards axis is positive Y. Infer remaining axis.
	cameraOpticalTransform.setZero();
	cameraOpticalTransform(tracker.cameraOpticalAxis & TrackerAxis::AXIS_MASK, 2) = (tracker.cameraOpticalAxis & TrackerAxis::AXIS_SIGN)? -1 : +1;
	cameraOpticalTransform(tracker.cameraUpwardsAxis & TrackerAxis::AXIS_MASK, 1) = (tracker.cameraUpwardsAxis & TrackerAxis::AXIS_SIGN)? -1 : +1;
	cameraOpticalTransform.col(0) = 1 - cameraOpticalTransform.rowwise().squaredNorm().array();
	if (cameraOpticalTransform.determinant() < 0) cameraOpticalTransform.col(0) *= -1;
}

void View3D::resetVirtualCamera()
{
	virtualCameraTrackerID = 0;
	Eigen::Vector3f rot = getEulerXYZ(viewTransform.rotation());
	pitch = rot.x();
	heading = rot.z();
	viewTransform.linear() = getRotationXYZ(Eigen::Vector3f(pitch, 0, heading));
}
