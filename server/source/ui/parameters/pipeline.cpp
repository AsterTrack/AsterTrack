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

#include "ui/ui.hpp"

void InterfaceState::UpdatePipelineParameters(InterfaceWindow &window)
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

	const static TrackingParameters defaultParams = {};

	if (BeginCollapsingRegion("Blob Preprocessing"))
	{
		auto &params = state.pipeline.params.pre;
		const auto &standard = defaultParams.pre;
		bool modified = false;

		BeginSection("Blob Evaluation");
		modified |= ScalarProperty<float>("Circularity Power", "x", &params.circularityPower, &standard.circularityPower, 0, 10, 0.1f);
		modified |= ScalarProperty<float>("Uncertain Resegmentation Factor", "x", &params.uncertainResegFactor, &standard.uncertainResegFactor, 0, 1, 0.1f);
		EndSection();

		if (modified)
		{
			frameRelevantParametersDirty = true;
			if (state.mode == MODE_Replay || state.mode == MODE_Simulation)
			{ // In replay/simulation
				auto &debugVis = visState.targetMatching.debug;
				if (state.sideline.advance.mode == 0 && debugVis.frameNum >= 0 && debugVis.frameNum == pipeline.frameNum)
				{ // Debugging tracking, automatically track frame again
					{ // Run preprocessing again to reevaluate blobs
						auto camera_lock = pipeline.cameras.contextualRLock();
						auto frames = pipeline.record.frames.getView();
						auto frame = frames[pipeline.frameNum];
						for (int c = 0; c < frame->cameras.size(); c++)
						{
							auto &cam = (*camera_lock)[c];
							if (cam->disabled) continue;
							auto &record = frame->cameras[cam->index];
							if (!record.received) continue;
							PreprocessCameraData(cam->calib, record, pipeline.params.pre);
						}
					}
					debugVis.needsUpdate = true;
				}
			}
		}

		EndCollapsingRegion();
	}

	if (BeginCollapsingRegion("Clustering"))
	{
		auto &params = state.pipeline.params.cluster;
		const auto &standard = defaultParams.cluster;

		BeginSection("2D Clustering of Blobs");
		ScalarProperty<int>("Min Points", "", &params.blob2DCluster.minPoints, &standard.blob2DCluster.minPoints, 1, 10);
		ScalarProperty<float>("Max Distance", "px", &params.blob2DCluster.maxDistance, &standard.blob2DCluster.maxDistance, 0, 1000, 5.0f, PixelFactor, "%.1f");
		EndSection();

		BeginSection("Triangulating of 2D Clusters");
		ScalarProperty<int>("Min Focus Cluster Points", "", &params.clusterTri.minFocusClusterPoints, &standard.clusterTri.minFocusClusterPoints, 1, 10);
		ScalarProperty<float>("Min 2D Cluster Overlap", "", &params.clusterTri.min2DClusterOverlap, &standard.clusterTri.min2DClusterOverlap, 0, 1, 0.02f);
		ScalarProperty<float>("Min 3D Cluster Score", "px", &params.clusterTri.min3DClusterScore, &standard.clusterTri.min3DClusterScore, 0, 100, 1.0f, 1, "%.1f");
		BooleanProperty("Allow Competing Triangulations", &params.clusterTri.allowCompeting, &standard.clusterTri.allowCompeting);
		EndSection();

		BeginSection("3D Clustering of Triangulations");
		ScalarProperty<int>("Min Points", "", &params.tri3DCluster.minPoints, &standard.tri3DCluster.minPoints, 1, 10);
		ScalarProperty<float>("Max Distance", "mm", &params.tri3DCluster.maxDistance, &standard.tri3DCluster.maxDistance, 0, 1000, 10.0f, 1000, "%.1f");
		EndSection();

		EndCollapsingRegion();
	}

	if (BeginCollapsingRegion("Inertial Calibration"))
	{
		auto &params = state.pipeline.params.inertial;
		const auto &standard = defaultParams.inertial;

		BeginSection("IMU Optimisation");
		ScalarProperty<float>("Tolerance Factor", "x", &params.optimisation.toleranceFactor, &standard.optimisation.toleranceFactor, 0, 10, 0.0001f);
		ScalarProperty<float>("Reprojection Noise", "px", &params.optimisation.reprojectionNoise, &standard.optimisation.reprojectionNoise, 0, 10, 0.01f, PixelFactor);
		ScalarProperty<float>("IMU Residual Noise", "", &params.optimisation.imuResidualNoise, &standard.optimisation.imuResidualNoise, 0, 10, 0.005f, 1000, "%.4f");
		EndSection();

		EndCollapsingRegion();
	}

	if (BeginCollapsingRegion("Optimisation Database"))
	{
		auto &params = state.pipeline.params.cont;
		const auto &standard = defaultParams.cont;

		BeginSection("Adding Target Observations");
		ScalarProperty<int>("Min Strong Camera Samples ", "", &params.targetObs.minStrongCameraSamples, &standard.targetObs.minStrongCameraSamples, 0, 100);
		ScalarProperty<int>("Min Strong Cameras", "", &params.targetObs.minStrongCameras, &standard.targetObs.minStrongCameras, 0, 10);
		ScalarProperty<int>("Min Camera Samples ", "", &params.targetObs.minCameraSamples, &standard.targetObs.minCameraSamples, 0, 100);
		ScalarProperty<int>("Min Total Samples", "", &params.targetObs.minTotalSamples, &standard.targetObs.minTotalSamples, 0, 100);
		EndSection();

		if (BeginCollapsingSubsection("Camera Data Subsampling"))
		{
			auto &params = state.pipeline.params.cont.cameraOptSubsampling;
			const auto &standard = defaultParams.cont.cameraOptSubsampling;
			UpdateSubsamplingParameters(params, standard);
			EndCollapsingSubsection();
		}

		if (BeginCollapsingSubsection("Target Data Subsampling"))
		{
			auto &params = state.pipeline.params.cont.targetOptSubsampling;
			const auto &standard = defaultParams.cont.targetOptSubsampling;
			UpdateSubsamplingParameters(params, standard);
			EndCollapsingSubsection();
		}

		EndCollapsingRegion();
	}


	ImGui::End();
}