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

#include "report.hpp"

#include "pipeline/record.hpp"

// Various methods to calculate blob metrics produce slighly different results which need to be corrected for
// These values are calibrated manually on a well-focused OV9281 /w HSW9D4024 Lens
// But it may depend on specific focus, lens and sensor used, as well lighting condition (e.g. halo)
// TODO: Auto-calibrate various size metrics to all match METRICS_DENSE
const float sizeIntegerFactor = 0.9685f, sizeSparseFactor = 0.9727f;
const float sizeIntegerOffset = -1.135f, sizeSparseOffset = -0.725f;

void correctBlobProperties(BlobProperty &blob, const CameraMode &mode)
{
	switch (blob.method)
	{
		case METRICS_DENSE:
		case METRICS_RESEGMENTED_DENSE:
		case METRICS_REFINED_EDGE_FIT:
			break;

		case METRICS_INTEGER:
			blob.size = blob.size * sizeIntegerFactor + sizeIntegerOffset * mode.PixelSize;
			break;
		case METRICS_SPARSE:
			blob.size = blob.size * sizeSparseFactor + sizeSparseOffset * mode.PixelSize;
			break;

		case METRICS_RESEGMENTED_UNCERTAIN:
			break;

		case METRICS_NONE:
		case METRICS_UNUSED:
			// Not currently valid or handled
			break;
	}
}

void evaluateBlobProperties(BlobProperty &blob, const PreprocessingParameters &params)
{
	switch (blob.method)
	{
		case METRICS_DENSE:
		case METRICS_INTEGER:
		case METRICS_SPARSE:
		case METRICS_RESEGMENTED_DENSE:
		case METRICS_REFINED_EDGE_FIT:
			// TODO: Account for size and method
			blob.value = std::pow(blob.circularity, params.circularityPower);
			break;

		case METRICS_RESEGMENTED_UNCERTAIN:
			// Uncertain, suppress use
			blob.value = std::pow(blob.circularity, params.circularityPower) * params.uncertainResegFactor;
			break;

		case METRICS_NONE:
			if (blob.weight) // Legacy, but weight was never meant to be used like value is now
				blob.value = 1.0f; // blob.weight / 1024.0f;
			else
			 	blob.value = 0;
		case METRICS_UNUSED:
			// Not currently valid or handled
			blob.value = std::pow(blob.circularity, params.circularityPower);
			break;
	}
}