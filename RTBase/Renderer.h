#pragma once

#include "Core.h"
#include "Sampling.h"
#include "Geometry.h"
#include "Imaging.h"
#include "Materials.h"
#include "Lights.h"
#include "Scene.h"
#include "GamesEngineeringBase.h"
#include <thread>
#include <functional>
#include <mutex>
#include <vector>

#define NOMINMAX
#include <OpenImageDenoise/oidn.hpp>

#define MAX_DEPTH 4
#define TILE_EDGE 16
#define WORKER_COUNT 12

class RenderTile
{
	int tilex, tiley;
	int width, height;
	int standardWidth, standardHeight;
public:
	RenderTile(int _x, int _y, int _width = 128, int _height = 128, int _stdWidth = 128, int _stdHeight = 128)
		: tilex(_x), tiley(_y), width(_width), height(_height), 
		  standardWidth(_stdWidth), standardHeight(_stdHeight) {}

	int getTileX() const { return tilex; }
	int getTileY() const { return tiley; }
	int getTileWidth() const { return width; }
	int getTileHeight() const { return height; }

	void getTileOrigin(int& x, int& y) const
	{
		x = tilex * standardWidth;
		y = tiley * standardHeight;
	}

	void localToGlobal(int localX, int localY, int& globalX, int& globalY) const
	{
		globalX = tilex * standardWidth + localX;
		globalY = tiley * standardHeight + localY;
	}

	static void buildTiles(int imageWidth, int imageHeight, int tileWidth, int tileHeight, std::vector<RenderTile>& tiles)
	{
		// Walk image in tile-size steps and clamp edge tiles to image bounds.
		for (int y = 0; y < imageHeight; y += tileHeight)
		{
			for (int x = 0; x < imageWidth; x += tileWidth)
			{
				const int remainingWidth = imageWidth - x;
				const int remainingHeight = imageHeight - y;
				const int currentTileWidth = std::min(tileWidth, remainingWidth);
				const int currentTileHeight = std::min(tileHeight, remainingHeight);
				const int tileIndexX = x / tileWidth;
				const int tileIndexY = y / tileHeight;

				tiles.emplace_back(tileIndexX, tileIndexY,
					currentTileWidth, currentTileHeight,
					tileWidth, tileHeight);
			}
		}
	}
};

class RayTracer
{
public:
	struct VPL
	{
		ShadingData sd;
		Colour flux;
	};

	Scene* scene;
	GamesEngineeringBase::Window* canvas;
	MTRandom *samplers;
	std::thread **threads;
	int numProcs;
	std::mutex filmMutex;

	Film* film;
	// Open Image Denoise state
	oidn::DeviceRef device;

	// Denoiser buffers
	oidn::BufferRef colorBuf;
	oidn::BufferRef albedoBuf;
	oidn::BufferRef normalBuf;
	oidn::BufferRef outputBuf;

	// Denoiser filter
	oidn::FilterRef filter;
	bool enableDenoise = true;
	std::vector<VPL> vplBuffer;
	int targetVPLCount = 2048;
	int maxVPLDepth = 4;
	int vplPathCount = 0;

	void init(Scene* _scene, GamesEngineeringBase::Window* _canvas, bool enableDenoise = true)
	{
		scene = _scene;
		canvas = _canvas;
		this->enableDenoise = enableDenoise;
		
		SYSTEM_INFO sysInfo;
		GetSystemInfo(&sysInfo);
		numProcs = sysInfo.dwNumberOfProcessors;
		threads = new std::thread*[numProcs];
		samplers = new MTRandom[numProcs];
		
		// Initialize denoiser only when enabled; otherwise use the normal path.
		if (this->enableDenoise)
		{
			// Initialize OIDN device and buffers.
			unsigned int width = (unsigned int)scene->camera.width;
			unsigned int height = (unsigned int)scene->camera.height;
			device = oidn::newDevice();
			device.commit();

			// Allocate OIDN input/output buffers.
			colorBuf = device.newBuffer(width * height * 3 * sizeof(float));
			albedoBuf = device.newBuffer(width * height * 3 * sizeof(float));
			normalBuf = device.newBuffer(width * height * 3 * sizeof(float));
			outputBuf = device.newBuffer(width * height * 3 * sizeof(float));

			filter = device.newFilter("RT");
			filter.setImage("color", colorBuf, oidn::Format::Float3, width, height);
			filter.setImage("albedo", albedoBuf, oidn::Format::Float3, width, height);
			filter.setImage("normal", normalBuf, oidn::Format::Float3, width, height);
			filter.setImage("output", outputBuf, oidn::Format::Float3, width, height);
			filter.set("hdr", true);
			
			filter.commit();
		}

		film = new Film();
		if (this->enableDenoise)
			film->init((unsigned int)scene->camera.width, (unsigned int)scene->camera.height, new MitchellFilter(),&colorBuf,&outputBuf);
		else
			film->init((unsigned int)scene->camera.width, (unsigned int)scene->camera.height, new MitchellFilter());


		//albedoFilm = new Film();
		//albedoFilm->init((unsigned int)scene->camera.width, (unsigned int)scene->camera.height, new BoxFilter());

		//normalFilm = new Film();
		//normalFilm->init((unsigned int)scene->camera.width, (unsigned int)scene->camera.height, new BoxFilter());

		clear();
	}
	void clear()
	{
		film->clear();
		if (enableDenoise) {
			unsigned int size = film->width * film->height * 3 * sizeof(float);
			memset(colorBuf.getData(), 0, size);
			memset(albedoBuf.getData(), 0, size);
			memset(normalBuf.getData(), 0, size);
			memset(outputBuf.getData(), 0, size);
		}
	}
	Colour computeDirect(ShadingData shadingData, Sampler* sampler)
	{
		//if (shadingData.bsdf->isPureSpecular())
		//	return Colour(0.0f, 0.0f, 0.0f);

		//Colour Lo(0.0f, 0.0f, 0.0f);
		//int lightCount = (int)scene->lights.size();
		//if (lightCount <= 0)
		//	return Lo;

		//// Strategy 1: sample a light (NEE).
		//float pickLightProb = 0.0f;
		//Light* oneLight = scene->sampleLight(rng, pickLightProb);
		//if (oneLight != NULL && pickLightProb > 0.0f)
		//{
		//	float pdfOnLight = 0.0f;
		//	Colour Li;
		//	Vec3 sampled = oneLight->sample(shadingData, rng, Li, pdfOnLight);
		//	if (pdfOnLight > 0.0f)
		//	{
		//		Vec3 wi;
		//		float lightPdfW = 0.0f;
		//		bool visible = false;
		//		float cosAtSurface = 0.0f;

		//		if (oneLight->isArea())
		//		{
		//			Vec3 toLight = sampled - shadingData.x;
		//			float dist2 = toLight.lengthSq();
		//			if (dist2 > 0.0f)
		//			{
		//				wi = toLight.normalize();
		//				cosAtSurface = std::max(0.0f, Dot(wi, shadingData.sNormal));
		//				Vec3 nL = oneLight->normal(shadingData, wi);
		//				float cosAtLight = std::max(0.0f, -Dot(wi, nL));
		//				if (cosAtSurface > 0.0f && cosAtLight > 0.0f)
		//				{
		//					visible = scene->visible(shadingData.x, sampled);
		//					float pdfAreaToSolidAngle = (pdfOnLight * dist2) / cosAtLight;
		//					lightPdfW = pickLightProb * pdfAreaToSolidAngle;
		//				}
		//			}
		//		}
		//		else
		//		{
		//			wi = sampled.normalize();
		//			cosAtSurface = std::max(0.0f, Dot(wi, shadingData.sNormal));
		//			if (cosAtSurface > 0.0f)
		//			{
		//				Vec3 farAway = shadingData.x + (wi * 10000.0f);
		//				visible = scene->visible(shadingData.x, farAway);
		//				lightPdfW = pickLightProb * pdfOnLight;
		//			}
		//		}

		//		if (visible && lightPdfW > 0.0f)
		//		{
		//			Colour f = shadingData.bsdf->evaluate(shadingData, wi);
		//			float bsdfPdfW = shadingData.bsdf->PDF(shadingData, wi);
		//			float wLight = powerHeuristic(lightPdfW, bsdfPdfW);
		//			Lo = Lo + ((f * Li) * (cosAtSurface * wLight / lightPdfW));
		//		}
		//	}
		//}

		//// Strategy 2: sample BSDF and connect to emissive hit / environment.
		//Colour fSample;
		//float bsdfPdfW = 0.0f;
		//Vec3 wi = shadingData.bsdf->sample(shadingData, rng, fSample, bsdfPdfW);
		//if (bsdfPdfW > 0.0f)
		//{
		//	float cosAtSurface = std::max(0.0f, Dot(wi, shadingData.sNormal));
		//	if (cosAtSurface > 0.0f)
		//	{
		//		Ray shadowRay;
		//		shadowRay.init(shadingData.x + wi * EPSILON, wi);
		//		IntersectionData hit = scene->traverse(shadowRay);

		//		Colour Li(0.0f, 0.0f, 0.0f);
		//		float lightPdfW = 0.0f;
		//		float uniformPick = 1.0f / (float)lightCount;

		//		if (hit.t < FLT_MAX)
		//		{
		//			ShadingData hitSd = scene->calculateShadingData(hit, shadowRay);
		//			if (hitSd.bsdf->isLight())
		//			{
		//				Li = hitSd.bsdf->emit(hitSd, -wi);

		//				Triangle* hitTri = &scene->triangles[hit.ID];
		//				for (int i = 0; i < lightCount; i++)
		//				{
		//					Light* L = scene->lights[i];
		//					if (!L->isArea())
		//						continue;

		//					AreaLight* AL = (AreaLight*)L;
		//					if (AL->triangle == hitTri)
		//					{
		//						float pdfArea = L->PDF(shadingData, wi);
		//						Vec3 nL = L->normal(shadingData, wi);
		//						float cosAtLight = std::max(0.0f, -Dot(wi, nL));
		//						float dist2 = (hitSd.x - shadingData.x).lengthSq();
		//						if (cosAtLight > 0.0f && dist2 > 0.0f)
		//						{
		//							float pdfSolidAngle = (pdfArea * dist2) / cosAtLight;
		//							lightPdfW = uniformPick * pdfSolidAngle;
		//						}
		//						break;
		//					}
		//				}
		//			}
		//		}
		//		else if (scene->background != NULL && scene->background->totalIntegratedPower() > 0.0f)
		//		{
		//			Li = scene->background->evaluate(wi);
		//			float bgPdf = scene->background->PDF(shadingData, wi);
		//			lightPdfW = uniformPick * bgPdf;
		//		}

		//		if (Li.Lum() > 0.0f)
		//		{
		//			float wBsdf = powerHeuristic(bsdfPdfW, lightPdfW);
		//			Lo = Lo + ((fSample * Li) * (cosAtSurface * wBsdf / bsdfPdfW));
		//		}
		//	}
		//}

		//return Lo;

		if (shadingData.bsdf->isPureSpecular() == true)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		float pmf = 0.0f;
		Light* sampledLight = scene->sampleLight(sampler,pmf);
		if (sampledLight == NULL || pmf <= EPSILON)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}
		float pdf = 0.0f;
		Colour Le;
		Vec3 lightPos = sampledLight->sample(shadingData, sampler, Le, pdf);
		if (pdf <= EPSILON)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}
		if (sampledLight->isArea())
		{
			Vec3 xtoLight = lightPos - shadingData.x;
			float r = xtoLight.length();
			if (r <= EPSILON)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}
			Vec3 lighttox = -xtoLight;
			Vec3 lightNormal = sampledLight->normal(shadingData, xtoLight.normalize());
			float cosAtSurface = std::max(0.0f, Dot(xtoLight.normalize(), shadingData.sNormal));
			float cosAtLight = std::max(0.0f, Dot(lighttox.normalize(), lightNormal));
			if (cosAtSurface <= 0.0f || cosAtLight <= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}
			float g_term = (cosAtSurface * cosAtLight) / (r * r);
			bool visible = scene->visible(shadingData.x, lightPos);
			if (!visible)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}
			
			Colour c = shadingData.bsdf->evaluate(shadingData, xtoLight.normalize());

			return c * g_term* (float)visible * Le / (pdf * pmf);
		}
		else
		{
			Vec3 wi = lightPos.normalize();
			float cosTheta = std::max(0.0f, Dot(wi, shadingData.sNormal));
			if (cosTheta <= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			Vec3  envirOrigin = shadingData.x + wi * EPSILON;
			Ray   envirRay;
			envirRay.init(envirOrigin, wi);
			bool  visible = scene->bvh->traverseVisible(
				envirRay, scene->triangles,
				2.0f * use<SceneBounds>().sceneRadius);

			float pdfLight = sampledLight->PDF(shadingData, wi);
			float pdfBSDF = shadingData.bsdf->PDF(shadingData, wi);
			if (pdfLight <= EPSILON)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}
			Colour c = shadingData.bsdf->evaluate(shadingData, wi);
			float misWeight = (pdfLight * pdfLight) / (pdfLight * pdfLight + pdfBSDF * pdfBSDF);
			
			return c * cosTheta * (float)visible * Le * misWeight / (pdf * pmf);
		}
		
		return Colour(0.0f, 0.0f, 0.0f);
	}
	Colour pathTrace(Ray& r, Colour& pathThroughput, int depth, Sampler* sampler)
	{
		// Trace one path vertex and accumulate emission/direct/indirect terms.
		IntersectionData intersection = scene->traverse(r);
		if (intersection.t >= FLT_MAX)
		{
			if (depth == 0)
				return scene->background->evaluate(r.dir) * pathThroughput;
			else
				return Colour(0.0f, 0.0f, 0.0f);
		}
		const ShadingData shadingData = scene->calculateShadingData(intersection, r);
		
		Colour Le(0.0f, 0.0f, 0.0f);
		if (shadingData.bsdf->isLight())
		{
			Le = shadingData.bsdf->emit(shadingData, shadingData.wo) * pathThroughput;
		}
		const Colour L_direct = computeDirect(shadingData, sampler) * pathThroughput;

		const float rrProb = 0.9f;
		if (depth >= 5)
		{
			return Le + L_direct;
		}
		else if (depth > 2)
		{
			
			if (sampler->next() > rrProb)
			{
				return Le + L_direct;
			}
			pathThroughput = pathThroughput / rrProb;
		}

		Colour L_indirect(0.0f, 0.0f, 0.0f);
		Colour f;
		float pdf;
		const Vec3 world_wi = shadingData.bsdf->sample(shadingData, sampler, f, pdf);
		const Vec3 local_wi = shadingData.frame.toLocal(world_wi);
		const float cosTheta = std::abs(local_wi.z);
		if (pdf > EPSILON)
		{
			Ray newRay;
			newRay.init(shadingData.x + (world_wi * EPSILON), world_wi);
			
			pathThroughput = pathThroughput * f * cosTheta / pdf;
			const IntersectionData nextIntersection = scene->traverse(newRay);
			const bool isSpecular = shadingData.bsdf->isPureSpecular();

			if (nextIntersection.t >= FLT_MAX)
			{
				const Colour envColor = scene->background->evaluate(newRay.dir);

				if (isSpecular)
				{
					L_indirect = pathThroughput * envColor;
				}
				else
				{
					// Use MIS weight when BSDF ray escapes to environment.
					const float pdfLight = scene->background->PDF(ShadingData{}, newRay.dir);
					const float pmf = 1.0f / (float)scene->lights.size();
					const float actualLightPdf = pdfLight * pmf;
					const float bsdfPdf2 = pdf * pdf;
					const float lightPdf2 = actualLightPdf * actualLightPdf;
					const float misWeight = bsdfPdf2 / (bsdfPdf2 + lightPdf2);
					L_indirect = pathThroughput * envColor * misWeight;
				}
			}
			else
			{
				L_indirect = pathTrace(newRay, pathThroughput, depth + 1, sampler);
			}
		}

		Colour final_color = Le + L_direct + L_indirect;
		const float maxRadiance = 10.0f;
		final_color.r = std::min(final_color.r, maxRadiance);
		final_color.g = std::min(final_color.g, maxRadiance);
		final_color.b = std::min(final_color.b, maxRadiance);
		
		return final_color;
	}
	Colour direct(Ray& r, Sampler* sampler)
	{
		IntersectionData intersection = scene->traverse(r);
		ShadingData shadingData = scene->calculateShadingData(intersection, r);
		if (shadingData.t < FLT_MAX)
		{
			if (shadingData.bsdf->isLight())
			{
				return shadingData.bsdf->emit(shadingData, shadingData.wo);
			}
			return computeDirect(shadingData, sampler);
		}
		return scene->background->evaluate(r.dir);
	}
	Colour albedo(Ray& r)
	{
		IntersectionData intersection = scene->traverse(r);
		ShadingData shadingData = scene->calculateShadingData(intersection, r);
		if (shadingData.t < FLT_MAX)
		{
			if (shadingData.bsdf->isLight())
			{
				return shadingData.bsdf->emit(shadingData, shadingData.wo);
			}
			return shadingData.bsdf->evaluate(shadingData, Vec3(0, 0, 1));
		}
		return scene->background->evaluate(r.dir);
	}
	Colour viewNormals(Ray& r)
	{
		IntersectionData intersection = scene->traverse(r);
		if (intersection.t < FLT_MAX)
		{
			ShadingData shadingData = scene->calculateShadingData(intersection, r);
			return Colour(shadingData.sNormal.x, shadingData.sNormal.y, shadingData.sNormal.z);
		}
		return Colour(0.0f, 0.0f, 0.0f);
	}

	void connectToCamera(Vec3 p, Vec3 n, Colour col)
	{
		float pixelX, pixelY;
		bool inFrustum = scene->camera.projectOntoCamera(p, pixelX, pixelY);
		if (!inFrustum) return;

		Vec3 cameraOrigin = scene->camera.origin;
		Vec3 viewDir = scene->camera.viewDirection;
		float toCameraLength = (cameraOrigin - p).length();
		Vec3 toCamera = (cameraOrigin - p).normalize(); 
		float cosTheta = Dot(toCamera, -viewDir);      
		if (cosTheta <= 0) return; 

		// Sensor Importance parameter We
		float We = 1.0f / (scene->camera.Afilm * pow(cosTheta, 4));

		bool visible = scene->visible(p, cameraOrigin + toCamera * EPSILON);
		if(!visible) return;

		float cosNormal = Dot(toCamera, n);
		if (cosNormal <= 0) return;
		float geometryTerm = cosNormal / (toCameraLength * toCameraLength);

		Colour finalContribution = col * We * geometryTerm;
		film->splat(pixelX, pixelY, finalContribution);
	}

	//void lightTracePath(Ray& r, Colour& pathThroughput, Colour Le, Sampler* sampler)
	//{

	//	const float rrProb = 0.9f;
	//	float r1 = sampler->next();
	//	if (r1 > rrProb)
	//	{
	//		return; 
	//	}
	//	pathThroughput = pathThroughput / rrProb;

	//	IntersectionData intersection = scene->traverse(r);

	//	if (intersection.t >= FLT_MAX)
	//	{
	//		return;
	//	}
	//	ShadingData shadingData = scene->calculateShadingData(intersection, r);
	//	
	//	Colour f;
	//	float pdf;
	//	Vec3 world_wi = shadingData.bsdf->sample(shadingData,sampler,f,pdf);
	//	Vec3 local_wi = shadingData.frame.toLocal(world_wi);
	//	Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);

	//	bool IsTransmission = (local_wi.z * local_wo.z < 0);
	//	float nonsymmetricFactor = 1.0f;
	//	if (IsTransmission)
	//	{
	//		float up = fabs(Dot(shadingData.wo, shadingData.sNormal))*fabs(Dot(world_wi,shadingData.gNormal));
	//		float down = fabs(Dot(shadingData.wo, shadingData.gNormal)) * fabs(Dot(world_wi, shadingData.sNormal));
	//		nonsymmetricFactor = up / down;
	//	}
	//	Colour col = pathThroughput * shadingData.bsdf->evaluate(shadingData, world_wi) * Le;
	//	connectToCamera(shadingData.x, shadingData.sNormal, col * nonsymmetricFactor);
	//	
	//	float cosTheta = Dot(world_wi, shadingData.sNormal);
	//	pathThroughput = pathThroughput * cosTheta * nonsymmetricFactor / pdf;

	//	Ray nextRay;
	//	nextRay.init(shadingData.x + world_wi * EPSILON, world_wi);
	//	lightTracePath(nextRay, pathThroughput, Le, sampler);

	//	return;
	//}

	//void lightTrace(Sampler* sampler)
	//{
	//	// Create a ray starting at p in direction wi
	//	// create ray
	//	float pdfLight = 0.0f;
	//	Light* sampledLight = scene->sampleLight(sampler, pdfLight);
	//	
	//	float pdfPosition = 0.0f;
	//	Vec3 lightPos = sampledLight->samplePositionFromLight(sampler, pdfPosition);

	//	float pdfDirection = 0.0f;
	//	Vec3 lightDir = sampledLight->sampleDirectionFromLight(sampler, pdfDirection);

	//	Vec3 normalLight = sampledLight->normal(ShadingData{}, lightDir);

	//	Colour Le = sampledLight->evaluate(-lightDir);
	//	Colour pathThroughput = Le / (pdfPosition);
	//	connectToCamera(lightPos, normalLight, Le);

	//	Ray lightRay;
	//	lightRay.init(lightPos + lightDir * EPSILON, lightDir);

	//	lightTracePath(lightRay, pathThroughput, Le, sampler);
	//}

		// Launch one light tracing path.
	void lightTrace(Sampler* rng) {
		float pickPmf = 0.0f;
		Light* L = scene->sampleLight(rng, pickPmf);

		float pdfPos = 0.0f;
		float pdfDir = 0.0f;
		Vec3 posOnLight = L->samplePositionFromLight(rng, pdfPos);
		Vec3 dirFromLight = L->sampleDirectionFromLight(rng, pdfDir);

		Colour emis = L->evaluate(-dirFromLight);
		emis = emis / pdfPos;

		connectToCamera(posOnLight, dirFromLight, emis);

		Ray r;
		r.init(posOnLight, dirFromLight);

		Colour beta(1.0f, 1.0f, 1.0f);
		lightTracePath(r, beta, emis, rng, 0);
	};

	// Continue a light tracing path recursively.
	void lightTracePath(Ray& r, Colour pathThroughput, Colour Le, Sampler* rng, int depth) {
		const IntersectionData isect = scene->traverse(r);
		const ShadingData sd = scene->calculateShadingData(isect, r);

		if (sd.t >= FLT_MAX)
			return;

		Vec3 towardCam = scene->camera.origin - sd.x;
		towardCam = towardCam.normalize();
		const Colour fCam = sd.bsdf->evaluate(sd, towardCam);
		Colour contrib = pathThroughput * fCam;
		contrib = contrib * Le;

		connectToCamera(sd.x, towardCam, contrib);

		if (sd.bsdf->isLight())
			return;
		if (depth > MAX_DEPTH)
			return;

		const float lum = pathThroughput.Lum();
		const float pKeep = std::min(lum, 0.9f);
		if (rng->next() >= pKeep)
			return;

		pathThroughput = pathThroughput / pKeep;

		const float u = rng->next();
		const float v = rng->next();
		const Vec3 local = SamplingDistributions::cosineSampleHemisphere(u, v);
		const float pdfH = SamplingDistributions::cosineHemispherePDF(towardCam);
		const Vec3 wOut = sd.frame.toWorld(local);

		const Colour fB = sd.bsdf->evaluate(sd, wOut);
		const float nd = Dot(wOut, sd.sNormal);
		const float cosB = fabsf(nd);
		Colour step = fB * cosB;
		step = step / pdfH;
		pathThroughput = pathThroughput * step;

		Vec3 bump = wOut * EPSILON;
		Ray nxt;
		nxt.init(sd.x + bump, wOut);
		lightTracePath(nxt, pathThroughput, Le, rng, depth + 1);
	}

	Colour pathTraceRad(float px, float py, Sampler* rng) {
		Colour throughput(1.0f, 1.0f, 1.0f);
		float jx = rng->next();
		float jy = rng->next();
		Ray eyeRay = scene->camera.generateRay(px + jx, py + jy);
		return pathTraceRadiosity(eyeRay, throughput, 0, rng, true);
	}

	bool isFiniteColour(const Colour& c) const
	{
		return std::isfinite(c.r) && std::isfinite(c.g) && std::isfinite(c.b);
	}

	void buildVPLBuffer(Sampler* rng)
	{
		vplBuffer.clear();
		vplPathCount = 0;
		if (scene->lights.empty())
		{
			return;
		}

		const int maxLaunch = targetVPLCount * 8;
		for (int launch = 0; launch < maxLaunch && (int)vplBuffer.size() < targetVPLCount; ++launch)
		{
			float pickPmf = 0.0f;
			Light* light = scene->sampleLight(rng, pickPmf);
			if (light == NULL || pickPmf <= EPSILON)
			{
				continue;
			}

			float pdfPos = 0.0f;
			float pdfDir = 0.0f;
			Vec3 lightPos = light->samplePositionFromLight(rng, pdfPos);
			Vec3 lightDir = light->sampleDirectionFromLight(rng, pdfDir);
			if (pdfPos <= EPSILON || pdfDir <= EPSILON)
			{
				continue;
			}

			lightDir = lightDir.normalize();
			Colour Le = light->evaluate(-lightDir);
			if (Le.Lum() <= 0.0f)
			{
				continue;
			}

			float cosAtLight = 1.0f;
			if (light->isArea())
			{
				Vec3 nL = light->normal(ShadingData{}, lightDir);
				cosAtLight = std::max(0.0f, Dot(lightDir, nL));
				if (cosAtLight <= EPSILON)
				{
					continue;
				}
			}

			Colour beta = Le * (cosAtLight / (pickPmf * pdfPos * pdfDir));
			if (!isFiniteColour(beta) || beta.Lum() <= 0.0f)
			{
				continue;
			}
			vplPathCount++;

			Ray ray;
			ray.init(lightPos + lightDir * EPSILON, lightDir);
			for (int depth = 0; depth < maxVPLDepth && (int)vplBuffer.size() < targetVPLCount; ++depth)
			{
				IntersectionData isect = scene->traverse(ray);
				if (isect.t >= FLT_MAX)
				{
					break;
				}

				ShadingData sd = scene->calculateShadingData(isect, ray);
				if (sd.bsdf->isLight())
				{
					break;
				}

				if (!sd.bsdf->isPureSpecular())
				{
					VPL vpl;
					vpl.sd = sd;
					vpl.flux = beta;
					if (isFiniteColour(vpl.flux) && vpl.flux.Lum() > 0.0f)
					{
						vplBuffer.push_back(vpl);
					}
				}

				Colour f;
				float pdf = 0.0f;
				Vec3 wi = sd.bsdf->sample(sd, rng, f, pdf);
				if (pdf <= EPSILON)
				{
					break;
				}

				const float cosTheta = std::max(0.0f, Dot(wi, sd.sNormal));
				if (cosTheta <= 0.0f)
				{
					break;
				}

				beta = beta * f * (cosTheta / pdf);
				if (!isFiniteColour(beta) || beta.Lum() <= 0.0f)
				{
					break;
				}

				if (depth >= 1)
				{
					float p = std::min(std::max(beta.Lum(), 0.05f), 0.95f);
					if (rng->next() > p)
					{
						break;
					}
					beta = beta / p;
				}

				ray.init(sd.x + wi * EPSILON, wi);
			}
		}

		if (vplPathCount > 0)
		{
			const float invPathCount = 1.0f / (float)vplPathCount;
			for (size_t i = 0; i < vplBuffer.size(); ++i)
			{
				vplBuffer[i].flux = vplBuffer[i].flux * invPathCount;
			}
		}
	}

	Colour estimateVPLIrradiance(const ShadingData& sd, Sampler* rng)
	{
		if (vplBuffer.empty() || sd.bsdf->isPureSpecular())
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		int n = (int)vplBuffer.size();
		int idx = std::min((int)(rng->next() * n), n - 1);
		const VPL& vpl = vplBuffer[idx];

		Vec3 d = vpl.sd.x - sd.x;
		float dist2 = d.lengthSq();
		if (dist2 <= EPSILON)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		float dist = std::sqrt(dist2);
		Vec3 wi = d / dist;
		float cosSurf = std::max(0.0f, Dot(wi, sd.sNormal));
		float cosVpl = std::max(0.0f, Dot(-wi, vpl.sd.sNormal));
		if (cosSurf <= 0.0f || cosVpl <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		if (!scene->visible(sd.x, vpl.sd.x))
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		Colour fRecv = sd.bsdf->evaluate(sd, wi);
		Colour fEmit = vpl.sd.bsdf->evaluate(vpl.sd, -wi);
		const float regularizer = 1e-4f * use<SceneBounds>().sceneRadius * use<SceneBounds>().sceneRadius;
		const float geom = (cosSurf * cosVpl) / (dist2 + regularizer);

		// One-sample estimate over a uniformly selected VPL.
		Colour c = fRecv * fEmit * vpl.flux * geom * (float)n;
		const float maxConn = 5.0f;
		c.r = std::min(c.r, maxConn);
		c.g = std::min(c.g, maxConn);
		c.b = std::min(c.b, maxConn);
		if (!isFiniteColour(c))
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}
		return c;
	}

	// Render one tile using instant radiosity.
	void renderTileRad(int tileX, int tileY, int sizeX, int sizeY, Sampler* rng)
	{
		int x0 = tileX * TILE_EDGE;
		int y0 = tileY * TILE_EDGE;
		int x1 = x0 + TILE_EDGE;
		if (x1 > sizeX)
			x1 = sizeX;
		int y1 = y0 + TILE_EDGE;
		if (y1 > sizeY)
			y1 = sizeY;

		for (int y = y0; y < y1; y++)
		{
			for (int x = x0; x < x1; x++)
			{
				float px = (float)x + 0.5f;
				float py = (float)y + 0.5f;

				Colour rad = pathTraceRad(px, py, rng);
				film->splat(px, py, rad);
			}
		}
	}

	Colour pathTraceRadiosity(Ray& r, Colour& pathThroughput, int depth, Sampler* rng, bool canHitLight = true)
	{
		IntersectionData isect = scene->traverse(r);
		ShadingData sd = scene->calculateShadingData(isect, r);
		if (sd.t >= FLT_MAX)
			return pathThroughput * scene->background->evaluate(r.dir);

		if (sd.bsdf->isLight())
		{
			if (canHitLight == false)
				return Colour(0.0f, 0.0f, 0.0f);
			Colour Le0 = sd.bsdf->emit(sd, sd.wo);
			return pathThroughput * Le0;
		}

		Colour Ldir = pathThroughput * computeDirect(sd, rng);
		Colour Lvpl = pathThroughput * estimateVPLIrradiance(sd, rng);

		if (depth > MAX_DEPTH)
			return Ldir + Lvpl;

		// Standard IR: terminate at non-specular camera vertices after direct + VPL gather.
		if (!sd.bsdf->isPureSpecular())
		{
			return Ldir + Lvpl;
		}

		float lum = pathThroughput.Lum();
		float p = std::min(std::max(lum, 0.05f), 0.9f);
		if (rng->next() >= p)
			return Ldir + Lvpl;

		pathThroughput = pathThroughput / p;

		Colour fS;
		float pdfW;
		Vec3 wi = sd.bsdf->sample(sd, rng, fS, pdfW);
		if (pdfW <= EPSILON)
		{
			return Ldir + Lvpl;
		}
		float ndot = Dot(wi, sd.sNormal);
		float ct = fabsf(ndot);
		if (ct <= 0.0f)
		{
			return Ldir + Lvpl;
		}
		Colour brdfPart = fS * ct;
		brdfPart = brdfPart / pdfW;
		pathThroughput = pathThroughput * brdfPart;

		Vec3 org = sd.x + (wi * EPSILON);
		r.init(org, wi);
		Colour more = pathTraceRadiosity(r, pathThroughput, depth + 1, rng, sd.bsdf->isPureSpecular());
		return Ldir + Lvpl + more;
	}

	void render()
	{
		film->incrementSPP();
		std::vector<RenderTile> tiles;
		RenderTile::buildTiles(film->width, film->height, 128, 128, tiles);

		std::atomic<int> nextTile(0);
		const int totalTiles = (int)tiles.size();

		auto renderTileWorker = [this, &nextTile, &tiles, totalTiles](int threadId) {
			// Each worker keeps taking the next tile until all tiles are done.
			int tileIndex = nextTile.fetch_add(1);
			while (tileIndex < totalTiles) {
				const RenderTile& tile = tiles[tileIndex];
				
				for (unsigned int y = 0; y < tile.getTileHeight(); y++)
				{
					for (unsigned int x = 0; x < tile.getTileWidth(); x++)
					{
						int globalX, globalY;
						tile.localToGlobal(x, y, globalX, globalY);

						float px = globalX + samplers[threadId].next();
						float py = globalY + samplers[threadId].next();
						Ray ray = scene->camera.generateRay(px, py);

						Colour albedo_col = albedo(ray);
						Colour normal_col = viewNormals(ray);
						
						Colour pathThroughput = Colour(1.0f, 1.0f, 1.0f);
						Colour col = pathTrace(ray, pathThroughput, 0, &samplers[threadId]);
						film->splat(px, py, col);

						if (enableDenoise)
						{
							// Write OIDN auxiliary buffers for the current pixel.
							const int pixelIndex = globalY * film->width + globalX;
							const int bufIndex = pixelIndex * 3;

							float* albedoData = (float*)albedoBuf.getData();
							float* normalData = (float*)normalBuf.getData();
							albedoData[bufIndex] = albedo_col.r;
							albedoData[bufIndex + 1] = albedo_col.g;
							albedoData[bufIndex + 2] = albedo_col.b;
							normalData[bufIndex] = normal_col.r;
							normalData[bufIndex + 1] = normal_col.g;
							normalData[bufIndex + 2] = normal_col.b;
						}
					}
				}
				tileIndex = nextTile.fetch_add(1);
			}
		};
		for (int i = 0; i < numProcs; i++) {
			threads[i] = new std::thread(renderTileWorker, i);
		}
		for (int i = 0; i < numProcs; i++) {
			threads[i]->join();
			delete threads[i];
			threads[i] = nullptr;
		}
		// Run filter first when denoise is enabled; final draw pass is shared.
		if (enableDenoise) {
			filter.execute();
		}
		for (unsigned int y = 0; y < film->height; y++)
		{
			for (unsigned int x = 0; x < film->width; x++)
			{
				unsigned char r;
				unsigned char g;
				unsigned char b;
				film->tonemap(x, y, r, g, b, enableDenoise);
				canvas->draw(x, y, r, g, b);
			}
		}
	}

	void renderLightTracing()
	{
		film->incrementSPP();

		unsigned int yy = 0;
		for (; yy < film->height; yy++)
		{
			unsigned int xx = 0;
			for (; xx < film->width; xx++)
			{
				lightTrace(samplers);
			}
		}

		yy = 0;
		for (; yy < film->height; yy++)
		{
			unsigned int xx = 0;
			for (; xx < film->width; xx++)
			{
				unsigned char rr, gg, bb;
				film->tonemap(xx, yy, rr, gg, bb, enableDenoise);
				canvas->draw(xx, yy, rr, gg, bb);
			}
		}
	}

	void renderInstantRadiosity()
	{
		film->incrementSPP();
		buildVPLBuffer(&samplers[0]);

		int tw = (film->width + TILE_EDGE - 1) / TILE_EDGE;
		int th = (film->height + TILE_EDGE - 1) / TILE_EDGE;
		int N = tw * th;

		std::atomic<int> counter(0);
		std::vector<std::thread> thr;

		auto body = [&](int threadId) {
			Sampler* rng = &samplers[threadId];
			int id;
			for (;;)
			{
				id = counter.fetch_add(1);
				if (id >= N)
					return;
				int ix = id / th;
				int iy = id % th;
				renderTileRad(ix, iy, film->width, film->height, rng);
			}
			};

		int k = WORKER_COUNT - 1;
		int workerId = 0;
		while (k >= 0)
		{
			thr.push_back(std::thread(body, workerId % numProcs));
			workerId++;
			k--;
		}

		for (size_t i = 0; i < thr.size(); i++)
			thr[i].join();

		// Keep IR display path consistent with Film's OIDN-backed tonemap source.
		if (enableDenoise)
		{
			filter.execute();
		}

		for (unsigned int y = 0; y < film->height; y++)
		{
			for (unsigned int x = 0; x < film->width; x++)
			{
				unsigned char rr, gg, bb;
				film->tonemap(x, y, rr, gg, bb, 1.0f, enableDenoise);
				canvas->draw(x, y, rr, gg, bb);
			}
		}
	}

	int getSPP()
	{
		return film->SPP;
	}
	void saveHDR(std::string filename)
	{
		film->save(filename);
	}
	void savePNG(std::string filename)
	{
		stbi_write_png(filename.c_str(), canvas->getWidth(), canvas->getHeight(), 3, canvas->getBackBuffer(), canvas->getWidth() * 3);
	}
};