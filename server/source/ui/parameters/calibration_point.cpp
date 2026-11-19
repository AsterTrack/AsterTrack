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

#include "calib_point/parameters.hpp"

#include <cmath>

void InterfaceState::UpdatePointCalibParameters(InterfaceWindow &window)
{
	if (!window.open)
		return;
	if (!ImGui::Begin(window.title.c_str(), &window.open))
	{
		ImGui::End();
		return;
	}
	ServerState &state = GetState();
	const static PointCalibParameters defaultParams = {};

	if (BeginCollapsingRegion("Reconstruction"))
	{
		const auto &standard = defaultParams.reconstruction;
		auto &params = state.pipeline.pointCalib.params.reconstruction;
		ScalarProperty<int>("Max Parallelism", "threads", &params.basis.maxParallelism, &standard.basis.maxParallelism, 1, 128);

		BeginSection("Fundamental Matrix");
		ScalarProperty<int>("Min Correspondence", "", &params.FM.minPairwiseCorrespondences, &standard.FM.minPairwiseCorrespondences, 1, stableSequenceDelay);
		ScalarProperty<float>("Min Confidence", "", &params.FM.minConfidence, &standard.FM.minConfidence, 0, 10, 0.1f);
		EndSection();

		BeginSection("Recovery Strategy");
		BooleanProperty("Force Oneshot Reconstruction", &params.strategy.forceOneshotReconstruction, &standard.strategy.forceOneshotReconstruction);
		BooleanProperty("Allow Indirect Transfers", &params.strategy.allowIndirectTransfers, &standard.strategy.allowIndirectTransfers);
		BooleanProperty("Allow New Initialisations", &params.strategy.allowNewInititialisations, &standard.strategy.allowNewInititialisations);
		ScalarProperty<float>("Transfer Weight", "", &params.strategy.transferPow, &standard.strategy.transferPow, 0, 10, 0.1f);
		ScalarProperty<float>("Correspondence Weight", "", &params.strategy.correspondencePow, &standard.strategy.correspondencePow, 0, 10, 0.1f);
		ScalarProperty<float>("Indirection Weight", "", &params.strategy.indirectionPow, &standard.strategy.indirectionPow, 0, 10, 0.1f);
		ImGui::Spacing();
		ScalarProperty<int>("Accept with View Count below", "", &params.strategy.minIterationViews, &standard.strategy.minIterationViews, 2, 10);
		ScalarProperty<float>("Accept with Last Fill Rate above", "%", &params.strategy.acceptWithFillRateMin, &standard.strategy.acceptWithFillRateMin, 0, 100, 1.0f, 100);
		ScalarProperty<float>("Min Fill Rate", "%", &params.strategy.minFillRate, &standard.strategy.minFillRate, 0, 100, 1.0f, 100);
		ScalarProperty<float>("Min Primary Points", "%", &params.strategy.minPrimaryPointRate, &standard.strategy.minPrimaryPointRate, 0, 100, 1.0f, 100);
		ScalarProperty<float>("Primary Point Coverage", "%", &params.strategy.primaryPointCoverage, &standard.strategy.primaryPointCoverage, 0, 100, 1.0f, 100);
		ImGui::Spacing();
		ScalarProperty<float>("Stop at Point Recovery Rate", "%", &params.strategy.stopAtPointRecoveryRate, &standard.strategy.stopAtPointRecoveryRate, 0, 100, 1.0f, 100);
		EndSection();

		BeginSection("Data Extrapolation");
		ScalarProperty<float>("Max Columns Factor", "", &params.basis.nColMaxFactor, &standard.basis.nColMaxFactor, 0, 100, 1.0f);
		ScalarProperty<float>("Min Columns Factor", "", &params.basis.nColMinFactor, &standard.basis.nColMinFactor, 0, 100, 0.1f);
		ScalarProperty<int>("Min Columns", "", &params.basis.nColMin, &standard.basis.nColMin, 1, 10000, 100);
		ScalarProperty<float>("Max Tuples Factor", "", &params.basis.tupleMaxFactor, &standard.basis.tupleMaxFactor, 0, 100, 1.0f);
		ScalarProperty<float>("Max Tested Factor", "", &params.basis.tupleTestMaxFactor, &standard.basis.tupleTestMaxFactor, params.basis.tupleMaxFactor, 1000, 1.0f);
		ScalarProperty<float>("Min Rank", "", &params.basis.minRankFactor, &standard.basis.minRankFactor, 0, 1000, 1.0f);
		EndSection();

		ScalarProperty<float>("Sample Outlier Sigma", "o", &params.outlierSigma, &standard.outlierSigma, 0, 1000, 0.5f);

		EndCollapsingRegion();
	}

	if (BeginCollapsingRegion("Optimisation"))
	{
		const auto &standard = defaultParams.opt;
		auto &params = state.pipeline.pointCalib.params.opt;

		ScalarProperty<float>("Tolerance", "x", &params.tolerance, &standard.tolerance, 0, 100, 0.1f);

		BeginSection("Outliers");
		ScalarInputN<int>("Bucket Grid Size", "", &params.gridSize.x(), &params.gridSize.y(), &standard.gridSize.x(), 1, 100);
		ScalarProperty<float>("Trigger Outlier Sigma", "", &params.sigma.trigger, &standard.sigma.trigger, 0, 10, 0.1f);
		ScalarProperty<float>("Minimum Outlier Sigma", "", &params.sigma.consider, &standard.sigma.consider, 0, 10, 0.1f);
		ScalarProperty<float>("Force Outlier Sigma", "", &params.sigma.force, &standard.sigma.force, 0, 10, 0.1f);
		ScalarProperty<float>("Bucket Outlier Sigma", "", &params.sigma.bucket, &standard.sigma.bucket, 0, 10, 0.1f);
		EndSection();

		EndCollapsingRegion();
	}

	if (BeginCollapsingRegion("Room Calibration"))
	{
		const auto &standard = defaultParams.room;
		auto &params = state.pipeline.pointCalib.params.room;

		BeginSection("Floor Points");
		ScalarProperty<float>("Max Sample Deviation", "mm", &params.maxSampleDeviation, &standard.maxSampleDeviation, 0, 10, 0.1f, 1000);
		ScalarProperty<float>("Max Sample Velocity", "m/s", &params.maxSampleVelocity, &standard.maxSampleVelocity, 0, 1, 0.01f);
		EndSection();

		EndCollapsingRegion();
	}

	ImGui::End();
}