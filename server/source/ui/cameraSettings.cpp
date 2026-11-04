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

#include "device/tracking_camera.hpp"
#include "device/tracking_controller.hpp"
#include "comm/usb.hpp"

#include <cmath>

void InterfaceState::UpdateCameraSettings(InterfaceWindow &window)
{
	if (!window.open)
		return;
	if (!ImGui::Begin(window.title.c_str(), &window.open))
	{
		ImGui::End();
		return;
	}
	ServerState &state = GetState();

	auto displayConfigurationUI = [&](int configIndex)
	{
		auto &config = state.cameraConfig.configurations[configIndex];

		{ // Label for configuration
			ImGui::AlignTextToFramePadding(); // Align text vertically in line with controls
			ImGui::TextUnformatted("Label");
			SameLinePos(SizeWidthDiv3().x+ImGui::GetStyle().ItemSpacing.x);
			ImGui::SetNextItemWidth(SizeWidthDiv3_2().x);
			ImGui::InputText("##Label", &config.label);
			if (ImGui::IsItemDeactivatedAfterEdit())
				state.cameraConfigDirty = true;
		}

		{
			int numInUse = std::count_if(state.cameras.begin(), state.cameras.end(), 
				[&](const auto &cam){ return state.cameraConfig.getCameraConfigIndex(cam->id) == configIndex; });
			int numTotal = std::count_if(state.cameraConfig.cameraConfigs.begin(), state.cameraConfig.cameraConfigs.end(), 
				[&](const auto &map){ return map.second == configIndex; });
			ImGui::AlignTextToFramePadding();
			ImGui::TextWrapped("%d cameras (%d connected) are using this configuration", numTotal, numInUse);
			if (ImGui::Button("Assign in Devices panel", SizeWidthFull()))
			{
				windows[WIN_DEVICES].open = true;
				ImGui::SetWindowFocus(windows[WIN_DEVICES].title.c_str());
			}
		}

		bool updateConfig = false, updateSyncGroup = false; // Need to update devices with new configuration if it changed

		BeginSection("Camera");
		ImGui::BeginDisabled(state.isStreaming);
		updateConfig |= ScalarInput2<int>("Resolution", "", &config.width, &config.height, 64, 9999);
		ImGui::EndDisabled();

		BeginLabelledGroup("Sync");
		std::array<const char*,3> syncLabels = {
			"Free",
			"External Trigger",
			"Frame Sync",
		};
		if (ImGui::BeginCombo("##Sync", syncLabels[config.sync]))
		{
			if (ImGui::Selectable(syncLabels[SENSOR_NO_SYNC], config.sync == SENSOR_NO_SYNC))
			{
				updateSyncGroup = config.sync != SENSOR_NO_SYNC;
				config.sync = SENSOR_NO_SYNC;
			}
			if (ImGui::Selectable(syncLabels[SENSOR_FRAME_SYNC], config.sync == SENSOR_FRAME_SYNC))
			{
				updateSyncGroup = config.sync != SENSOR_FRAME_SYNC;
				config.sync = SENSOR_FRAME_SYNC;
			}
			if (ImGui::Selectable(syncLabels[SENSOR_EXTERNAL_TRIGGER], config.sync == SENSOR_EXTERNAL_TRIGGER))
			{
				updateSyncGroup = config.sync != SENSOR_EXTERNAL_TRIGGER;
				config.sync = SENSOR_EXTERNAL_TRIGGER;
			}
			ImGui::EndCombo();
		}
		ImGui::EndGroup();
		if (config.sync == 0)
			updateSyncGroup |= ScalarInput<int>("Framerate", "Hz", &config.framerate, 5, 144);

		updateConfig |= ScalarInput<int>("Exposure", "us", &config.exposureUS, 0, 65535, 10);
		updateConfig |= BooleanProperty("Enable Strobe", &config.enableStrobe);
		updateConfig |= ScalarInput<int>("Strobe Length", "us", &config.strobeLengthUS, 0, 65535, 10);
		updateConfig |= ScalarInput<int>("Strobe Offset", "us", &config.strobeOffsetUS, -32767, 32767, 10);

		updateConfig |= ScalarInput<int>("Gain", "x", &config.gain, 1, 16);
		EndSection();

		const BlobProcessingParameters standard = {};
		auto &proc = config.blobProcessing;
		bool updateProc = false;
		if (CheckboxInput("Share Blob Processing Parameters", &config.shareBlobProcessing))
		{
			if (config.shareBlobProcessing)
			{ // Copy from other shared ones if available
				for (auto &cfg : state.cameraConfig.configurations)
				{
					if (cfg.shareBlobProcessing)
						config.blobProcessing = cfg.blobProcessing;
				}
				updateConfig = true;
			}
		}

		BeginSection("Blob Segmentation");
		{
			updateProc |= ScalarInput<int>("Center", "", &proc.thresholds.absolute, 1, 255);
			updateProc |= ScalarInput<int>("Edge", "", &proc.thresholds.edge, 1, 255);
		}
		EndSection();

		BeginSection("Classification");

		auto limitsUI = [&](auto &limits)
		{
			updateProc |= ScalarInput<int>("Max Tile Count", "", &limits.maxTileCount, 1, (1<<16)-1);
			updateProc |= ScalarInput<int>("Small Blob Threshold", "", &proc.classification.smallThreshold, 0, 10000);
			updateProc |= ScalarInput<int>("Medium Blob Threshold", "", &proc.classification.mediumThreshold, 0, 10000);
			updateProc |= ScalarInput<int>("Always Resegment Below", "", &limits.alwaysResegmentBelow, 1, 1000, 1);
			ImGui::SetItemTooltip("Always resegment blobs with pixel count below this thrshold.\n"
				"This may allow feint blobs to gain more pixels if they are on dark background.");
			updateProc |= ScalarInput<int>("Resegmentation Lower Threshold", "", &limits.resegmentationLower, 1, 1000, 1);
			ImGui::SetItemTooltip("Blobs with pixel count at or above this threshold may be resegmented\n"
				"using a somewhat expensive iterative floodfilling method to counter merged blobs.");
			updateProc |= ScalarInput<int>("Resegmentation Upper Threshold", "", &limits.resegmentationUpper, 1, 100000, 10);
			ImGui::SetItemTooltip("Blobs with pixel count at or below this threshold may be resegmented\n"
				"using a somewhat expensive iterative floodfilling method to counter merged blobs.");
			updateProc |= SliderInput<float>("Resegmentation Max Circularity", &limits.resegmentMaxCircularity, 0, 1);
			ImGui::SetItemTooltip("Blobs with circularity below this are eligible for resegmentation.\n"
				"Used as an early out to not waste resources resegmenting clearly circular small-ish blobs.");
			updateProc |= CheckboxInput("Resegment Single Clusters", &limits.resegmentSingleClusters);
			ImGui::SetItemTooltip("Always resegment blobs with pixel count above given threshold,\n"
				"even if metrics indicate they are not merged from two markers.\n"
				"This may improve accuracy of (feint) blobs, but may strain CPU resources.");
			updateProc |= ScalarInput<int>("Refinement Lower Threshold", "", &limits.refinementLower, 10, 100000, 10);
			ImGui::SetItemTooltip("Blobs with pixel count above this threshold may be refined\n"
				"using an expensive edge-circle-fitting method to counter occlusions.");
			updateProc |= ScalarInput<int>("Refinement Upper Threshold", "", &limits.refinementUpper, 1, 100000, 10);
			ImGui::SetItemTooltip("Blobs with pixel count at or below this threshold may be refined\n"
				"using an expensive edge-circle-fitting method to counter occlusions.");
			updateProc |= SliderInput<float>("Refinement Max Circularity", &limits.refinementMaxCircularity, 0, 1);
			ImGui::SetItemTooltip("Blobs with circularity below this are eligible for refinement.\n"
				"Used as an early out to not waste resources on clearly circular large blobs.");
		};

		if (BeginCollapsingRegion("Default"))
		{
			limitsUI(proc.classification);
			EndCollapsingRegion();
		}

		if (BeginCollapsingRegion("Weak SBC"))
		{
			limitsUI(config.limitsWeak);
			EndCollapsingRegion();
		}

		EndSection();

		BeginSection("Blob Resegmentation");

		if (ImGui::CollapsingHeader("Base Parameters"))
		{
			updateProc |= CheckboxInput("Blur base image", &proc.base.blur);
			updateProc |= SliderInput<int>("Radius [px]", &proc.base.radius, 1, 5);
			updateProc |= SliderInput<float>("Sigma", &proc.base.sigma, 0.0f, 2);
		}

		if (ImGui::CollapsingHeader("SSR Parameters"))
		{
			updateProc |= SliderInput<int>("Scale Steps", &proc.ssr.sigmaSteps, 1, 10);
			updateProc |= SliderInput<float>("Sigma Min", &proc.ssr.sigmaMin, 0.0f, proc.ssr.sigmaMax);
			updateProc |= SliderInput<float>("Sigma Max", &proc.ssr.sigmaMax, proc.ssr.sigmaMin, 10.0f);
			updateProc |= SliderInput<float>("Sigma Curve", &proc.ssr.sigmaCurve, 0.0f, 2.0f);
			updateProc |= SliderInput<float>("Truncation", &proc.ssr.sigmaTrunc, 1.0f, 10.0f);
		}

		if (ImGui::CollapsingHeader("Maxima Hint Parameters"))
		{
			updateProc |= SliderInput<int>("Blob Plateau Threshold", &proc.maximaHints.plateauThreshold, 0, 255);
			updateProc |= SliderInput<int>("Blob Plateau Fill Offset", &proc.maximaHints.plateauFillOffset, 0, 100);
			updateProc |= SliderInput<int>("Min Stable Scales", &proc.maximaHints.minStable, 0, 10);
			updateProc |= SliderInput<int>("Min Scales", &proc.maximaHints.minScale, 0, 10);
		}

		if (ImGui::CollapsingHeader("Floodfilling Parameters"))
		{
			updateProc |= CheckboxInput("Pedantic", &proc.floodfilling.pedantic);

			updateProc |= SliderInput<int>("Target Minimum", &proc.floodfilling.threshold.min, 1, 100);
			updateProc |= SliderInput<int>("Target Step", &proc.floodfilling.threshold.step, 1, 100);
			updateProc |= SliderInput<int>("Target Min Substep", &proc.floodfilling.threshold.minSubStep, 1, 100);
			updateProc |= SliderInput<int>("Target Loss Threshold", &proc.floodfilling.threshold.acceptableLoss, 1, 20);

			updateProc |= SliderInput<int>("Bounds Expansion", &proc.floodfilling.blob.allowBoundsExpansion, 0, 5);
			updateProc |= SliderInput<float>("Peak/Minimum Ratio", &proc.floodfilling.blob.peakMinimumRatio, 1.0f, 10.0f);
			updateProc |= SliderInput<float>("Limit Expansion Factor", &proc.floodfilling.blob.limitExpansionFactor, 1.0f, 2.0f);
			updateProc |= SliderInput<float>("Limit Expansion Base", &proc.floodfilling.blob.limitExpansionBase, 0.0f, 10.0f);
		}

		if (ImGui::CollapsingHeader("Filtering Parameters"))
		{
			updateProc |= ScalarInput<int>("Discard Cluster Threshold", "", &proc.filtering.blobTinyThreshold, 1, 1000);
			ImGui::SetItemTooltip("Blobs with pixel count below this threshold will be discarded.");
			updateProc |= SliderInput<int>("Min Unconflicted Pixels", &proc.filtering.minContributingPixels, 1, 50);
			updateProc |= SliderInput<float>("Min Contrast", &proc.filtering.minContrastValue, 1, 100);
			// TODO: Parameters for filtering blobs based on shape (e.g. circularity)
			// Ofc, that filtering itself is also not implemented yet
		}

		EndSection();

		BeginSection("Blob Refinement");
		{
			updateProc |= SliderInput<int>("Refining Edge Target Value", &proc.refinement.targetEdgeVal, 0, 255);
			updateProc |= SliderInput<float>("Max Edge Offset [px]", &proc.refinement.maxEdgeOffsetPX, 0.0f, 10.0f);
		}
		EndSection();

		BeginSection("Blob Metrics");
		{
			updateProc |= SliderInput<int>("Weight Floor", &proc.metrics.weightFloor, 0, 255);
			updateProc |= SliderInput<float>("Resegment Center Mix Certain", &proc.metrics.resegCenterCertainMix, 0, 1);
			updateProc |= SliderInput<float>("Resegment Shape Mix Certain", &proc.metrics.resegShapeCertainMix, 0, 1);
		}
		EndSection();

		ImGui::Separator();

		updateConfig |= updateSyncGroup;
		updateConfig |= updateProc;
		if (updateConfig)
		{
			state.cameraConfigDirty = true;
		}
		if (updateProc && config.shareBlobProcessing)
		{
			for (auto &cfg : state.cameraConfig.configurations)
			{
				if (cfg.shareBlobProcessing && &config != &cfg)
					cfg.blobProcessing = config.blobProcessing;
			}
		}
		if (updateSyncGroup && state.mode == MODE_Device)
		{
			for (auto &camera : state.cameras)
			{
				auto cfgMap = state.cameraConfig.cameraConfigs.find(camera->id);
				if (cfgMap->second != configIndex) continue;
				ConfigureCameraSync(state, camera);
			}
		}
		if (updateConfig && state.mode == MODE_Device)
		{
			LOG(LGUI, LDebug, "Updating setup with new values!\n");
			for (auto &camera : state.cameras)
			{
				auto cfgMap = state.cameraConfig.cameraConfigs.find(camera->id);
				if (cfgMap->second != configIndex)
				{ // Not using the updated config, but if they share parameters, then update anyway
					if (cfgMap == state.cameraConfig.cameraConfigs.end())
						continue;
					auto &cfg = state.cameraConfig.configurations[cfgMap->second];
					if (!(updateProc && config.shareBlobProcessing && cfg.shareBlobProcessing))
						continue;
				}
				if (!state.isStreaming)
				{ // If streaming, keep actual mode sent by camera on stream start
					camera->pipeline->mode = getProvisionalCameraMode(state, camera->id);
					camera->pipeline->calib.resFactor = camera->pipeline->mode.PixelFactor / PixelFactor;
				}
				CameraUpdateConfig(state, *camera);
			}
		}
		if (updateProc && state.mode == MODE_Replay)
		{
			for (auto &view : cameraViews)
			{
				if (view.second.vis.emulation.enabled)
					view.second.vis.emulation.update = true;
			}
		}
	};

	if (SaveButton("Save Configurations", SizeWidthFull(), state.cameraConfigDirty))
	{
		auto error = storeCameraConfigFile(persistentConfigFolder + "/camera_config.json", state.cameraConfig);
		if (error) SignalErrorToUser(error.value());
		else state.cameraConfigDirty = false;
	}

	// Tab bar to select configuration to edit
	int selectedConfiguration = -1;
	if (ImGui::BeginTabBar("CameraConfigs", ImGuiTabBarFlags_AutoSelectNewTabs | 
		ImGuiTabBarFlags_FittingPolicyScroll | ImGuiTabBarFlags_TabListPopupButton | ImGuiTabBarFlags_NoTabListScrollingButtons))
	{
		for (int i = 0; i < state.cameraConfig.configurations.size(); i++)
		{
			// Display number of cameras that use this configuration
			int num = std::count_if(state.cameras.begin(), state.cameras.end(), 
				[&](const auto &cam){ return state.cameraConfig.getCameraConfigIndex(cam->id) == i; });

			// Create label for tab
			std::string label;
			if (state.cameraConfig.configurations[i].label.empty())
				label = asprintf_s("Config %d (%d)###%d", i, num, i);
			else
				label = asprintf_s("%s (%d)###%d", state.cameraConfig.configurations[i].label.c_str(), num, i);

			bool retain = true;
			if (ImGui::BeginTabItem(label.c_str(), &retain))
			{
				selectedConfiguration = i;
				ImGui::EndTabItem();
			}
			if (!retain)
			{
				state.cameraConfig.configurations.erase(std::next(state.cameraConfig.configurations.begin(), i));
				if (i == selectedConfiguration && i == state.cameraConfig.configurations.size())
					selectedConfiguration = 0;
				i--;
				// TODO: Reassign camera indices of this and all configurations after this
				// TODO: Confirm or provide undo - don't immediately irreversibly delete
				continue;
			}
		}

		if (ImGui::TabItemButton("+", ImGuiTabItemFlags_Trailing))
		{
			if (selectedConfiguration >= 0)
				state.cameraConfig.configurations.push_back(state.cameraConfig.configurations[selectedConfiguration]);
			else
				state.cameraConfig.configurations.push_back({});
			selectedConfiguration = state.cameraConfig.configurations.size()-1;
		}

		if (ImGui::GetCurrentTabBar()->ScrollingSpeed != 0.0f)
			RequestUpdates(1);
		ImGui::EndTabBar();
	}

	if (selectedConfiguration >= 0)
	{
		static float childSize = 100; // Auto-Scale to fit view and keep bottom control visible
		childSize = std::max(100.0f, childSize + GetWindowContentRegionHeight() - GetWindowActualContentHeight());
		if (ImGui::BeginChild("CamSettings", ImVec2(0, childSize), ImGuiChildFlags_AlwaysUseWindowPadding))
		{
			displayConfigurationUI(selectedConfiguration);
		}
		ImGui::EndChild();
	}

	BeginSection("Controller Configuration");

	// NOTE: Low framerates currently result in an integer overflow in controller because the timer is precise
	const ControllerConfig defaultConfig = {};
	bool updateFramerate = ScalarProperty<int>("Framerate", "Hz", &state.controllerConfig.framerate, &defaultConfig.framerate, 20, 144);
	if (updateFramerate)
	{ // Update framerate configuration
		for (auto &controller : state.controllers)
		{
			if (!controller->sync || !controller->sync->generating) continue;
			controller->sync->lock()->frameIntervalMS = 1000.0f / state.controllerConfig.framerate;
			if (state.mode == MODE_Device && state.isStreaming)
			{ // Update devices
				ControllerUpdateSyncConfig(*controller);
				for (auto &camera : controller->cameras)
				{
					if (camera && camera->sync == controller->sync)
						CameraUpdateConfig(state, *camera);
				}
			}
		}
	}

	// TODO: Make selection of current controllers (and don't edit if not connected)?
	bool updateSource = ScalarProperty<int>("Preferred Sync Source", "", &state.controllerConfig.preferredSyncSource, &defaultConfig.preferredSyncSource, -1, 5);
	ImGui::SetItemTooltip("Preferred source of sync signal. Currently maps to controller IDs.");
	if (updateSource)
	{
		auto stream_lock = state.stream.contextualLock();
		for (auto &syncGroup : stream_lock->syncGroups)
			ReassignGeneratingSource(state, syncGroup);
	}

	EndSection();

	ImGui::End();
}