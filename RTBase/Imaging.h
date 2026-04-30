#pragma once

#include "Core.h"
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define __STDC_LIB_EXT1__
#include "stb_image_write.h"
#include <OpenImageDenoise/oidn.hpp>

// Stop warnings about buffer overruns if size is zero. Size should never be zero and if it is the code handles it.
#pragma warning( disable : 6386)

constexpr float texelScale = 1.0f / 255.0f;

class Texture
{
public:
	Colour* texels;
	float* alpha;
	int width;
	int height;
	int channels;
	void loadDefault()
	{
		width = 1;
		height = 1;
		channels = 3;
		texels = new Colour[1];
		texels[0] = Colour(1.0f, 1.0f, 1.0f);
	}
	void load(std::string filename)
	{
		alpha = NULL;
		if (filename.find(".hdr") != std::string::npos)
		{
			float* textureData = stbi_loadf(filename.c_str(), &width, &height, &channels, 0);
			if (width == 0 || height == 0)
			{
				loadDefault();
				return;
			}
			texels = new Colour[width * height];
			for (int i = 0; i < (width * height); i++)
			{
				texels[i] = Colour(textureData[i * channels], textureData[(i * channels) + 1], textureData[(i * channels) + 2]);
			}
			stbi_image_free(textureData);
			return;
		}
		unsigned char* textureData = stbi_load(filename.c_str(), &width, &height, &channels, 0);
		if (width == 0 || height == 0)
		{
			loadDefault();
			return;
		}
		texels = new Colour[width * height];
		for (int i = 0; i < (width * height); i++)
		{
			texels[i] = Colour(textureData[i * channels] / 255.0f, textureData[(i * channels) + 1] / 255.0f, textureData[(i * channels) + 2] / 255.0f);
		}
		if (channels == 4)
		{
			alpha = new float[width * height];
			for (int i = 0; i < (width * height); i++)
			{
				alpha[i] = textureData[(i * channels) + 3] / 255.0f;
			}
		}
		stbi_image_free(textureData);
	}
	Colour sample(const float tu, const float tv) const
	{
		Colour tex;
		float u = std::max(0.0f, fabsf(tu)) * width;
		float v = std::max(0.0f, fabsf(tv)) * height;
		int x = (int)floorf(u);
		int y = (int)floorf(v);
		float frac_u = u - x;
		float frac_v = v - y;
		float w0 = (1.0f - frac_u) * (1.0f - frac_v);
		float w1 = frac_u * (1.0f - frac_v);
		float w2 = (1.0f - frac_u) * frac_v;
		float w3 = frac_u * frac_v;
		x = x % width;
		y = y % height;
		Colour s[4];
		s[0] = texels[y * width + x];
		s[1] = texels[y * width + ((x + 1) % width)];
		s[2] = texels[((y + 1) % height) * width + x];
		s[3] = texels[((y + 1) % height) * width + ((x + 1) % width)];
		tex = (s[0] * w0) + (s[1] * w1) + (s[2] * w2) + (s[3] * w3);
		return tex;
	}
	float sampleAlpha(const float tu, const float tv) const
	{
		if (alpha == NULL)
		{
			return 1.0f;
		}
		float tex;
		float u = std::max(0.0f, fabsf(tu)) * width;
		float v = std::max(0.0f, fabsf(tv)) * height;
		int x = (int)floorf(u);
		int y = (int)floorf(v);
		float frac_u = u - x;
		float frac_v = v - y;
		float w0 = (1.0f - frac_u) * (1.0f - frac_v);
		float w1 = frac_u * (1.0f - frac_v);
		float w2 = (1.0f - frac_u) * frac_v;
		float w3 = frac_u * frac_v;
		x = x % width;
		y = y % height;
		float s[4];
		s[0] = alpha[y * width + x];
		s[1] = alpha[y * width + ((x + 1) % width)];
		s[2] = alpha[((y + 1) % height) * width + x];
		s[3] = alpha[((y + 1) % height) * width + ((x + 1) % width)];
		tex = (s[0] * w0) + (s[1] * w1) + (s[2] * w2) + (s[3] * w3);
		return tex;
	}
	~Texture()
	{
		delete[] texels;
		if (alpha != NULL)
		{
			delete alpha;
		}
	}
};

class ImageFilter
{
public:
	virtual float filter(const float x, const float y) const = 0;
	virtual int size() const = 0;
};

class BoxFilter : public ImageFilter
{
public:
	float filter(float x, float y) const
	{
		if (fabsf(x) <= 0.5f && fabs(y) <= 0.5f)
		{
			return 1.0f;
		}
		return 0;
	}
	int size() const
	{
		return 1;
	}
};

class GassianFilter : public ImageFilter
{
	float sizef = 2.0f;
	float alpha = 2.0f;

public:
	virtual float filter(float x, float y) const override
	{
		if (fabsf(x) > sizef && fabs(y) > sizef)
		{
			return 0.0f;
		}
		float d2 = (x * x) + (y * y);
		return std::exp(-alpha * d2) - std::exp(-alpha * sizef * sizef);
	}

	virtual int size() const override
	{
		return static_cast<int>(std::ceil(sizef));
	}
};

class MitchellFilter : public ImageFilter
{
	float B;
	float C;

	float p3, p2, p0; // pre-compute for |x|<1
	float q3, q2, q1, q0; // pre-compute for 1<=|x|<2
public:
	MitchellFilter(float _B = 1.0f / 3.0f, float _C = 1.0f / 3.0f)
	{
		B = _B;
		C = _C;

		p3 = (12.0f - 9.0f * B - 6.0f * C);
		p2 = (-18.0f + 12.0f * B + 6.0f * C);
		p0 = (6.0f - 2.0f * B);
		
		
		q3 = (-B - 6.0f * C);
		q2 = (6.0f * B + 30.0f * C);
		q1 = (-12.0f * B - 48.0f * C);
		q0 = (8.0f * B + 24.0f * C);

	}

	float Mitchell1D(float x) const
	{
		float ax = std::abs(x);
		if (ax < 1.0f)
		{
			return (p3 * ax * ax * ax + p2 * ax * ax + p0) / 6.0f;
		}
		else if (ax < 2.0f)
		{
			return (q3 * ax * ax * ax + q2 * ax * ax + q1 * ax + q0) / 6.0f;
		}
		return 0.0f;
	}

	virtual float filter(float x, float y) const override
	{
		return Mitchell1D(x) * Mitchell1D(y);
	}
	virtual int size() const override
	{
		return 2;
	}
};

class Film
{
public:
	Colour* film;
	oidn::BufferRef* colorBuf = nullptr;
	oidn::BufferRef* outputBuf = nullptr;
	unsigned int width;
	unsigned int height;
	int SPP;
	ImageFilter* filter;

	bool oidnInitialized = false;
	void splat(const float x, const float y, const Colour& L)
	{
		// Add one sample to the film. OIDN path writes one pixel directly.
		if (oidnInitialized)
		{
			const int ix = (int)x;
			const int iy = (int)y;
			if (ix < 0 || ix >= width || iy < 0 || iy >= height)
				return;

			const int pixelIndex = iy * width + ix;
			film[pixelIndex] = film[pixelIndex] + L;

			float* colorData = (float*)colorBuf->getData();
			const int bufIndex = pixelIndex * 3;
			const float invSPP = 1.0f / (float)SPP;
			colorData[bufIndex] = film[pixelIndex].r * invSPP;
			colorData[bufIndex + 1] = film[pixelIndex].g * invSPP;
			colorData[bufIndex + 2] = film[pixelIndex].b * invSPP;
			return;
		}

		// Non-denoise path: distribute sample using the image filter.
		float filterWeights[25];
		unsigned int indices[25];
		unsigned int used = 0;
		float total = 0.0f;
		const int filterSize = filter->size();
		for (int iy = -filterSize; iy <= filterSize; iy++) {
			for (int ix = -filterSize; ix <= filterSize; ix++) {
				const int px = (int)x + ix;
				const int py = (int)y + iy;
				if (px >= 0 && px < width && py >= 0 && py < height) {
					indices[used] = (py * width) + px;
					filterWeights[used] = filter->filter(px - x, py - y);
					total += filterWeights[used];
					used++;
				}
			}
		}
		if (total == 0.0f) return;
		for (unsigned int i = 0; i < used; i++) {
			film[indices[i]] = film[indices[i]] + (L * filterWeights[i] / total);
		}
	}

	float filmicFunc(float x)
	{
		float a = 0.15f;
		float b = 0.50f;
		float c = 0.10f;
		float d = 0.20f;
		float e = 0.02f;
		float f = 0.30f;
		return ((x * (a * x + c * b) + d * e) / (x * (a * x + b) + d * f)) - (e / f);
	}

	void tonemap(int x, int y, unsigned char& r, unsigned char& g, unsigned char& b, float exposure = 1.0f, bool useDenoiseOutput = true)
	{
		// Read one HDR pixel, then apply exposure, filmic curve, and gamma.
		Colour c;
		const int pixelBase = (y * width + x) * 3;
		if (oidnInitialized && useDenoiseOutput)
		{
			float* colorData = (float*)outputBuf->getData();
			c = Colour(colorData[pixelBase], colorData[pixelBase + 1], colorData[pixelBase + 2]);
		}
		else
		{
			c = film[y * width + x];
			if (SPP > 0)
			{
				c = c / (float)SPP;
			}
		}

		const float expScale = std::pow(2.0f, exposure);
		c.r *= expScale;
		c.g *= expScale;
		c.b *= expScale;

		c.r = filmicFunc(c.r);
		c.g = filmicFunc(c.g);
		c.b = filmicFunc(c.b);
		const float W = 11.2f;
		const float denom = 1.0f / filmicFunc(W);
		c.r = c.r * denom;
		c.g = c.g * denom;
		c.b = c.b * denom;

		const float invGamma = 1.0f / 2.2f;
		c.r = std::pow(std::max(0.0f, c.r), invGamma);
		c.g = std::pow(std::max(0.0f, c.g), invGamma);
		c.b = std::pow(std::max(0.0f, c.b), invGamma);

		auto toByte = [](float val) {
			float v = val * 255.0f;
			v = std::min(std::max(v, 0.0f), 255.0f);
			return (unsigned char)v;
		};

		r = toByte(c.r);
		g = toByte(c.g);
		b = toByte(c.b);
	}
	// Do not change any code below this line
	void init(int _width, int _height, ImageFilter* _filter, oidn::BufferRef* _colorBuf = nullptr, oidn::BufferRef* _outputBuf = nullptr)
	{
		width = _width;
		height = _height;
		film = new Colour[width * height];
		if (_colorBuf != nullptr)
		{
			colorBuf = _colorBuf;
			outputBuf = _outputBuf;
			oidnInitialized = true;
		}
		
		clear();
		filter = _filter;
	}
	void clear()
	{
		memset(film, 0, width * height * sizeof(Colour));
		SPP = 0;
	}
	void incrementSPP()
	{
		SPP++;
	}
	void save(std::string filename)
	{
		Colour* hdrpixels = new Colour[width * height];
		for (unsigned int i = 0; i < (width * height); i++)
		{
			hdrpixels[i] = film[i] / (float)SPP;
		}
		stbi_write_hdr(filename.c_str(), width, height, 3, (float*)hdrpixels);
		delete[] hdrpixels;
	}
};