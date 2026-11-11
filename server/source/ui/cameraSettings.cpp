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

		BeginSection("Image Segmentation");
		{
			updateConfig |= ScalarInput<int>("Edge", "", &config.thresholds.edge, 1, 255);
			ImGui::SetItemTooltip("Threshold for the difference to the minimum value in a pixels 5x5 neighbourhood.\n"
					"Serves as the primary method to detect potential blobs in a wide variety of lighting conditions.");
			updateConfig |= ScalarInput<int>("Center", "", &config.thresholds.absolute, 1, 255);
			ImGui::SetItemTooltip("Threshold for the absolute value of a pixel to be considered a blob.\n"
				"Serves as the secondary method to ensure centers of large blobs are fully considered.");
		}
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

		auto limitsUI = [&](auto &limits)
		{
			updateProc |= ScalarInput<int>("Max Tile Count", "", &limits.maxTileCount, 1, (1<<16)-1);
			ImGui::SetItemTooltip("Limits the number of tiles of the mask to even consider for processing.\n"
				"Serves as an early-out to keep frame pacing when large parts of the image are active in the mask.");
			updateProc |= ScalarInput<int>("Medium Cluster Threshold", "", &limits.mediumThreshold, 0, 10000);
			ImGui::SetItemTooltip("Preprocess clusters above this threshold with simplified integer metrics instead of full image-based metrics.");
			updateProc |= ScalarInput<int>("Large Cluster Threshold", "", &limits.largeThreshold, 0, 10000);
			ImGui::SetItemTooltip("Preprocess clusters above this threshold with sparse edge-point metrics instead of dense metrics.");

			ImGui::SeparatorText("Resegmentation");
			ImGui::SetItemTooltip("Resegmentation is a somewhat expensive iterative floodfilling method to counter merged blobs.");

			updateProc |= SliderInput<float>("Max Circularity##Res", &limits.resegment.maxCircularity, 0, 1);
			ImGui::SetItemTooltip("Do not resegment blobs with circularity above this threshold.");
			updateProc |= ScalarInput<int>("Lower Threshold##Res", "", &limits.resegment.lower, 1, 10000, 10);
			ImGui::SetItemTooltip("Do not resegment blobs with pixel count below this threshold.");
			updateProc |= ScalarInput<int>("Upper Threshold##Res", "", &limits.resegment.upper, 1, 10000, 10);
			ImGui::SetItemTooltip("Do not resegment blobs with pixel count above this threshold.");
			updateProc |= ScalarInput<int>("Always Resegment Below", "", &limits.resegment.alwaysBelow, 1, 1000, 1);
			ImGui::SetItemTooltip("Always resegment blobs with pixel count below this threshold.\n"
				"This may allow feint blobs to gain more pixels if they are on dark background, even if they are a single blob.");
			updateProc |= CheckboxInput("Also Single Clusters", &limits.resegment.alsoSingle);
			ImGui::SetItemTooltip("Always resegment blobs matching above criteria even if they are a single blob.\n"
				"This may slightly improve consistency and accuracy, but is very expensive.");

			ImGui::SeparatorText("Refinement");
			ImGui::SetItemTooltip("Refinement is a relatively expensive method to fit a blob to its circular edge.\n"
				"It is useful to improve accuracy of large blobs, even when they are partially occluded.");

			updateProc |= SliderInput<float>("Min Circularity##Ref", &limits.refine.minCircularity, 0, 1);
			ImGui::SetItemTooltip("Do not refine blobs with circularity below this threshold.");
			updateProc |= SliderInput<float>("Max Circularity##Ref", &limits.refine.maxCircularity, 0, 1);
			ImGui::SetItemTooltip("Do not refine blobs with circularity above this threshold.");
			updateProc |= ScalarInput<int>("Lower Threshold##Ref", "", &limits.refine.lower, 1, 10000, 10);
			ImGui::SetItemTooltip("Do not refine blobs with pixel count below this threshold.");
			updateProc |= ScalarInput<int>("Upper Threshold##Ref", "", &limits.refine.upper, 1, 10000, 10);
			ImGui::SetItemTooltip("Do not refine blobs with pixel count above this threshold.");
		};

		if (ImGui::TreeNodeEx("Classification & Limits", ImGuiTreeNodeFlags_Framed))
		{
			limitsUI(proc.limits);
			ImGui::TreePop();
		}

		if (ImGui::TreeNodeEx("Classification & Limits for Weak SBCs", ImGuiTreeNodeFlags_Framed))
		{
			limitsUI(config.limitsWeak);
			ImGui::TreePop();
		}

		if (BeginCollapsingRegion("Preprocessing"))
		{
			auto &params = proc.preproc;

			ImGui::SeparatorText("Satellites");

			BeginLabelledGroup("Handle Satellites");
			updateProc |= ImGui::Combo("##Handle", &params.satellites.handle, "Keep\0Discard\0Merge\0\0");
			ImGui::EndGroup();
			ImGui::BeginDisabled(params.satellites.handle == 0);
			updateProc |= ScalarInput<int>("Min Points in Main Blob", "pts", &params.satellites.minPointsMain, 1, 10000);
			updateProc |= ScalarInput<int>("Max Points in Satellite", "pts", &params.satellites.maxPointsSatellite, 1, 100);
			updateProc |= ScalarInput<int>("Min Advantage over Satellite", "x", &params.satellites.minAdvantage, 1, 100);
			updateProc |= ScalarInput<float>("Extend Reach Factor", "x", &params.satellites.extendFactor, 1, 10);
			ImGui::EndDisabled();

			ImGui::SeparatorText("Filtering");
			updateProc |= ScalarInput<int>("Min Cluster Pixels", "", &params.filter.minClusterPixels, 1, 1000);
			ImGui::SetItemTooltip("Clusters with pixel count below this threshold will be discarded.");
			updateProc |= SliderInput<int>("Min Certain Pixels", &params.filter.minCertainPixels, 1, 50);
			ImGui::SetItemTooltip("When resegmenting overlapping blobs, blobs with certain pixel count below this threshold will be marked as uncertain and their use limited.");
			updateProc |= SliderInput<float>("Min Contrast", &params.filter.minContrastValue, 1, 100);
			ImGui::SetItemTooltip("Clusters with contrast below this threshold will be discarded.");

			ImGui::SeparatorText("Metrics");
			updateProc |= SliderInput<int>("Weight Floor", &params.metrics.weightFloor, 0, 255);
			ImGui::SetItemTooltip("Influences how pixel weights are calculated for dense metrics of small clusters.");
			updateProc |= SliderInput<float>("Resegment Center Mix Certain", &params.metrics.resegCenterCertainMix, 0, 1);
			ImGui::SetItemTooltip("Determines how much the center of resegmented blobs should only depend on certain pixels and not those potentially biased due to conflicts.");
			updateProc |= SliderInput<float>("Resegment Shape Mix Certain", &params.metrics.resegShapeCertainMix, 0, 1);
			ImGui::SetItemTooltip("Determines how much the shape of resegmented blobs should only depend on certain pixels and not those potentially biased due to conflicts.");

			EndCollapsingRegion();
		}

		if (BeginCollapsingRegion("Internal Parameters"))
		{
			updateProc |= BooleanProperty("Override Internal Parameters", &config.overwriteInternals);

			ImGui::BeginDisabled(!config.overwriteInternals);

			if (ImGui::TreeNodeEx("Resegmentation / Peak Detection", ImGuiTreeNodeFlags_Framed))
			{
				auto &params = proc.peakDetect;

				ImGui::SeparatorText("Base Blur");
				updateProc |= CheckboxInput("Blur base image", &params.base.blur);
				ImGui::BeginDisabled(!params.base.blur);
				updateProc |= SliderInput<int>("Radius [px]", &params.base.radius, 1, 5);
				updateProc |= SliderInput<float>("Sigma", &params.base.sigma, 0.0f, 2);
				ImGui::EndDisabled();

				ImGui::SeparatorText("SSR");
				updateProc |= SliderInput<int>("Scale Steps", &params.ssr.sigmaSteps, 1, 10);
				updateProc |= SliderInput<float>("Sigma Min", &params.ssr.sigmaMin, 0.0f, params.ssr.sigmaMax);
				updateProc |= SliderInput<float>("Sigma Max", &params.ssr.sigmaMax, params.ssr.sigmaMin, 10.0f);
				updateProc |= SliderInput<float>("Sigma Curve", &params.ssr.sigmaCurve, 0.0f, 2.0f);
				updateProc |= SliderInput<float>("Truncation", &params.ssr.sigmaTrunc, 1.0f, 10.0f);

				ImGui::SeparatorText("Maxima Hints");
				updateProc |= SliderInput<int>("Blob Plateau Threshold", &params.maximaHints.plateauThreshold, 0, 255);
				updateProc |= SliderInput<int>("Blob Plateau Fill Offset", &params.maximaHints.plateauFillOffset, 0, 100);
				updateProc |= SliderInput<int>("Min Stable Scales", &params.maximaHints.minStable, 0, 10);
				updateProc |= SliderInput<int>("Min Scales", &params.maximaHints.minScale, 0, 10);

				ImGui::TreePop();
			}

			if (ImGui::TreeNodeEx("Resegmentation / Iterative Floodfill", ImGuiTreeNodeFlags_Framed))
			{
				auto &params = proc.floodfilling;

				updateProc |= CheckboxInput("Pedantic", &params.pedantic);

				ImGui::SeparatorText("Iterative Threshold");
				updateProc |= SliderInput<int>("Target Minimum", &params.threshold.min, 1, 100);
				updateProc |= SliderInput<int>("Target Step", &params.threshold.step, 1, 100);
				updateProc |= SliderInput<int>("Target Min Substep", &params.threshold.minSubStep, 1, 100);
				updateProc |= SliderInput<int>("Target Loss Threshold", &params.threshold.acceptableLoss, 1, 20);

				ImGui::SeparatorText("Blob Evaluation");
				updateProc |= SliderInput<int>("Bounds Expansion", &params.blob.allowBoundsExpansion, 0, 5);
				updateProc |= SliderInput<float>("Peak/Minimum Ratio", &params.blob.peakMinimumRatio, 1.0f, 10.0f);
				updateProc |= SliderInput<float>("Limit Expansion Factor", &params.blob.limitExpansionFactor, 1.0f, 2.0f);
				updateProc |= SliderInput<float>("Limit Expansion Base", &params.blob.limitExpansionBase, 0.0f, 10.0f);

				ImGui::TreePop();
			}

			if (ImGui::TreeNodeEx("Refinement", ImGuiTreeNodeFlags_Framed))
			{
				updateProc |= SliderInput<int>("Edge Target Value", &proc.refinement.targetEdgeVal, 0, 255);
				updateProc |= SliderInput<float>("Max Edge Offset [px]", &proc.refinement.maxEdgeOffsetPX, 0.0f, 10.0f);
				updateProc |= SliderInput<int>("Fitting Iterations", &proc.refinement.iterations, 0, 10);

				ImGui::TreePop();
			}

			ImGui::EndDisabled();

			EndCollapsingRegion();
		}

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