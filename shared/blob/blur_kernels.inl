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

#pragma once

#include "util/eigendef.hpp"

static std::vector<float> discreteGaussianKernel(float sigma, int radius)
{
	float t = sigma * sigma;
	std::vector<float> kernel(2 * radius + 1);
	for (int i = 0; i <= radius; i++)
	{
#if defined(_LIBCPP_VERSION)
		// Quick-and-dirty polyfill, libc++ does not implement std::cyl_bessel_i
		// About accurate to 1e-7 in ~6 iterations
		float term = std::exp(-t);
		for (int j = 0; j < i; j++)
			term *= t / (2 * (j + 1));
		float sum = term;
		for (int j = 0; std::abs(term) >= std::abs(sum) * 1e-12; j++)
		{
			term *= (t * t / 4.0f) / ((j + 1) * (j + i + 1));
			sum += term;
		}
		kernel[radius + i] = sum;
#else
		kernel[radius + i] = std::exp(-t) * std::cyl_bessel_i(std::abs(i), t);
#endif
	}
	for (int i = 0; i <= radius; i++)
	{ // Mirror
		kernel[radius - i] = kernel[radius + i];
	}
	return kernel;
}

static std::vector<float> normaliseKernel(std::vector<float> &kernel)
{
	float correction = 0.0f;
	for (int i = 0; i < kernel.size(); i++)
		correction += kernel[i];
	correction = 1.0f / correction;
	for (int i = 0; i < kernel.size(); i++)
		kernel[i] *= correction;
	return kernel;
}

static inline float calcKernel(const uint8_t *image, int stride, Eigen::Vector2i pos, const std::vector<float> &kernel)
{
	int radius = (kernel.size()-1)/2;
	float value = 0;
	for (int yy = -radius; yy <= +radius; yy++)
	for (int xx = -radius; xx <= +radius; xx++)
		value += image[(pos.y()+yy) * stride + (pos.x()+xx)] * kernel[xx+radius] * kernel[yy+radius];
	return value;
}

static inline float calcKernelBorder(const uint8_t *image, int stride, int width, int height, Eigen::Vector2i pos, const std::vector<float> &kernel)
{
	int radius = (kernel.size()-1)/2;
	if (pos.x() >= radius && pos.y() >= radius && pos.x()+radius < width && pos.y()+radius < height)
		return calcKernel(image, stride, pos, kernel);
	float value = 0;
	for (int yy = -radius; yy <= +radius; yy++)
	for (int xx = -radius; xx <= +radius; xx++)
	{
		int x = std::max(0, std::min(width-1, pos.x()+xx));
		int y = std::max(0, std::min(height-1, pos.y()+yy));
		value += image[y * stride + x] * kernel[xx+radius] * kernel[yy+radius];
	}
	return value;
}

static void applyKernel(const uint8_t *image, uint8_t *output, int stride, Bounds2i bounds, const std::vector<float> &kernel)
{
	int radius = (kernel.size()-1)/2;
	for (int y = bounds.min.y(); y < bounds.max.y(); y++)
	for (int x = bounds.min.x(); x < bounds.max.x(); x++)
	{ // Calling calcKernel here makes debug modes unbearably slow since they won't inline, so keep direct
		float value = 0;
		for (int yy = -radius; yy <= +radius; yy++)
		for (int xx = -radius; xx <= +radius; xx++)
			value += image[(y+yy) * stride + (x+xx)] * kernel[xx+radius] * kernel[yy+radius];
		output[y * stride + x] = (uint8_t)value;
	}
}

static void applySeparableKernel(const uint8_t *image, uint8_t *output, uint8_t *temp, int stride, Bounds2i bounds, const std::vector<float> &kernel)
{
	int radius = (kernel.size()-1)/2;
	auto applyKernelHorizontal = [&](const uint8_t *img, uint8_t *out)
	{
		for (int y = bounds.min.y(); y < bounds.max.y(); y++)
		{
			int index = y*stride + bounds.min.x();
			for (int i = 0; i < bounds.extends().x(); i++)
			{
				float value = 0;
				for (int j = -radius; j <= +radius; j++)
					value += img[index+j] * kernel[radius+j];
				out[index++] = value;
			}
		}
	};
	auto applyKernelVertical = [&](const uint8_t *img, uint8_t *out)
	{
		for (int x = bounds.min.x(); x < bounds.max.x(); x++)
		{
			int index = bounds.min.y()*stride + x;
			for (int i = 0; i < bounds.extends().y(); i++)
			{
				float value = 0;
				for (int j = -radius; j <= +radius; j++)
					value += img[index+j*stride] * kernel[radius+j];
				out[index] = value;
				index += stride;
			}
		}
	};
	applyKernelHorizontal(image, temp);
	applyKernelVertical(temp, output);
}

static std::pair<float, int> generateGaussianBlurBoxes(float sigma, std::vector<int> &boxes)
{
	int n = boxes.size();
	float wIdeal = std::sqrt((12*sigma*sigma/n) + 1); // Ideal averaging filter width 
	int wl = (int)std::floor(wIdeal);
	if (!(wl&1)) wl--;
	int wu = wl+2;

	float mIdeal = (12*sigma*sigma - n*wl*wl - 4*n*wl - 3*n) / (-4*wl - 4);
	float m = std::round(mIdeal);

	// Turn from box size to "radius"
	wl = (wl-1)/2;
	wu = (wu-1)/2;

	// Setup boxes
	boxes.clear();
	boxes.resize(m, wl);
	boxes.resize(n, wu);

	float actualSigma = std::sqrt((m*wl*wl + (n-m)*wu*wu - n) / 12);
	int actualSize = m*wl + n*wu;
	return std::make_pair(actualSigma, actualSize);
}

static void applyBoxFilter(const uint8_t *image, uint8_t *output, uint8_t *temp, int stride, Bounds2i bounds, int radius)
{
	float weight = 1.0f / (radius*2 + 1);
	auto applyBoxBlurHorizontal = [&](const uint8_t *img, uint8_t *out)
	{
		for (int y = bounds.min.y(); y < bounds.max.y(); y++)
		{
			int index = y*stride + bounds.min.x();
			int indexL = index-radius, indexR = index+radius;
			float value = 0;
			for (int i = indexL; i <= indexR; i++)
				value += img[i];
			out[index++] = value * weight;
			for (int i = 1; i < bounds.extends().x(); i++)
			{
				value = value - img[indexL++] + img[++indexR]; 
				out[index++] = value * weight;
			}
		}
	};
	auto applyBoxBlurVertical = [&](const uint8_t *img, uint8_t *out)
	{
		for (int x = bounds.min.x(); x < bounds.max.x(); x++)
		{
			int index = bounds.min.y()*stride + x;
			int indexT = index-radius*stride, indexB = index+radius*stride;
			float value = 0;
			for (int i = indexT; i <= indexB; i += stride)
				value += img[i];
			out[index] = value * weight;
			index += stride;
			for (int i = 1; i < bounds.extends().y(); i++)
			{
				indexB += stride;
				value = value - img[indexT] + img[indexB]; 
				indexT += stride;
				out[index] = value * weight;
				index += stride;
			}
		}
	};
	applyBoxBlurHorizontal(image, temp);
	applyBoxBlurVertical(temp, output);
}

static void applyBoxFilters(const uint8_t *image, uint8_t *output, uint8_t *temp, int stride, Bounds2i &bounds, const std::vector<int> &iterations)
{
	for (int i = 0; i < iterations.size(); i++)
	{
		bounds.extendBy(-iterations[i]);
		applyBoxFilter(i == 0? image : output, output, temp, stride, bounds, iterations[i]);
	}
}