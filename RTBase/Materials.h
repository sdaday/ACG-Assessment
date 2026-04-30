#pragma once

#include "Core.h"
#include "Imaging.h"
#include "Sampling.h"

#pragma warning( disable : 4244)
#pragma warning( disable : 4305) // Double to float

class BSDF;

class ShadingData
{
public:
	Vec3 x;
	Vec3 wo;
	Vec3 sNormal;
	Vec3 gNormal;
	float tu;
	float tv;
	Frame frame;
	BSDF* bsdf;
	float t;
	ShadingData() {}
	ShadingData(Vec3 _x, Vec3 n)
	{
		x = _x;
		gNormal = n;
		sNormal = n;
		bsdf = NULL;
	}
};

class ShadingHelper
{
public:
	static float fresnelDielectric(float cosTheta, float iorInt, float iorExt)
	{
		// Compute dielectric Fresnel with Snell's law and TIR check.
		float cosThetaI = std::min(std::max(cosTheta, -1.0f), 1.0f);
		const bool entering = cosThetaI > 0.0f;
		const float n1 = entering ? iorExt : iorInt;
		const float n2 = entering ? iorInt : iorExt;
		cosThetaI = std::abs(cosThetaI);

		const float eta = n1 / n2;
		const float sin2ThetaI = 1.0f - cosThetaI * cosThetaI;
		const float sin2ThetaT = eta * eta * sin2ThetaI;
		if (sin2ThetaT >= 1.0f)
		{
			return 1.0f;
		}

		const float cosThetaT = std::sqrt(1.0f - sin2ThetaT);
		const float rsNum = n1 * cosThetaI - n2 * cosThetaT;
		const float rsDen = n1 * cosThetaI + n2 * cosThetaT;
		const float rs = (rsNum * rsNum) / (rsDen * rsDen);
		const float rpNum = n1 * cosThetaT - n2 * cosThetaI;
		const float rpDen = n1 * cosThetaT + n2 * cosThetaI;
		const float rp = (rpNum * rpNum) / (rpDen * rpDen);
		return (rs + rp) * 0.5f;
	}
	static Colour fresnelConductor(float cosTheta, Colour ior, Colour k)
	{
		// Compute conductor Fresnel per channel.
		const float cosThetaI = std::min(std::max(cosTheta, 0.0f), 1.0f);
		const float n1 = 1.0f;
		const Colour one(n1, n1, n1);
		const Colour n1CosI(n1 * cosThetaI, n1 * cosThetaI, n1 * cosThetaI);
		const Colour k2 = k * k;
		const Colour kCos = k * cosThetaI;
		const Colour kCos2 = kCos * kCos;

		const Colour rsNumTerm = (n1CosI - ior);
		const Colour rsDenTerm = (n1CosI + ior);
		const Colour rs = (rsNumTerm * rsNumTerm + k2) / (rsDenTerm * rsDenTerm + k2);

		const Colour rpNumTerm = one - ior * cosThetaI;
		const Colour rpDenTerm = one + ior * cosThetaI;
		const Colour rp = (rpNumTerm * rpNumTerm + kCos2) / (rpDenTerm * rpDenTerm + kCos2);

		return (rs + rp) * 0.5f;
	}
	static float lambdaGGX(Vec3 wi, float alpha)
	{
		// Smith lambda term for GGX.
		const float cosTheta = wi.z;
		const float tanThetaSq = (1.0f - cosTheta * cosTheta) / (cosTheta * cosTheta);
		const float alphaSq = alpha * alpha;
		const float sqrtTerm = std::sqrt(1.0f + alphaSq * tanThetaSq);
		return (sqrtTerm - 1.0f) * 0.5f;
	}
	static float Gggx(Vec3 wi, Vec3 wo, float alpha)
	{
		// Masking-shadowing term. Below the surface gives zero.
		if (wi.z <= 0 || wo.z <= 0)
		{
			return 0.0f;
		}
		const float G1_wi = 1.0f / (1.0f + lambdaGGX(wi, alpha));
		const float G1_wo = 1.0f / (1.0f + lambdaGGX(wo, alpha));

		return G1_wi * G1_wo;
	}
	static float Dggx(Vec3 h, float alpha)
	{
		// GGX normal distribution function.
		const float cosThetaM = h.z;
		if (cosThetaM <= 0.0f) return 0.0f;

		const float cosThetaSq = cosThetaM * cosThetaM;
		const float alphaSq = alpha * alpha;
		const float denom = cosThetaSq * (alphaSq - 1.0f) + 1.0f;

		return alphaSq / (M_PI * denom * denom);
	}
};

class BSDF
{
public:
	Colour emission;
	virtual Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf) = 0;
	virtual Colour evaluate(const ShadingData& shadingData, const Vec3& wi) = 0;
	virtual float PDF(const ShadingData& shadingData, const Vec3& wi) = 0;
	virtual bool isPureSpecular() = 0;
	virtual bool isTwoSided() = 0;
	bool isLight()
	{
		return emission.Lum() > 0 ? true : false;
	}
	void addLight(Colour _emission)
	{
		emission = _emission;
	}
	Colour emit(const ShadingData& shadingData, const Vec3& wi)
	{
		return emission;
	}
	virtual float mask(const ShadingData& shadingData) = 0;
};


class DiffuseBSDF : public BSDF
{
public:
	Texture* albedo;
	DiffuseBSDF() = default;
	DiffuseBSDF(Texture* _albedo)
	{
		albedo = _albedo;
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Add correct sampling code here
		Vec3 local_wi = SamplingDistributions::cosineSampleHemisphere(sampler->next(), sampler->next());
		Vec3 world_wi = shadingData.frame.toWorld(local_wi);

		pdf = PDF(shadingData, world_wi);
		reflectedColour = evaluate(shadingData, world_wi);

		return world_wi;
	}
	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		return albedo->sample(shadingData.tu, shadingData.tv) / M_PI;
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Add correct PDF code here
		Vec3 local_wi = shadingData.frame.toLocal(wi);
		 if (local_wi.z <= 0.0f)
		 {
			 return 0.0f;
		 }
		 
		return local_wi.z / M_PI;
		
	}
	bool isPureSpecular()
	{
		return false;
	}
	bool isTwoSided()
	{
		return true;
	}
	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class MirrorBSDF : public BSDF
{
public:
	Texture* albedo;
	MirrorBSDF() = default;
	MirrorBSDF(Texture* _albedo)
	{
		albedo = _albedo;
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Replace this with Mirror sampling code
		Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);
		Vec3 local_wi = Vec3(-local_wo.x, -local_wo.y, local_wo.z);
		Vec3 world_wi = shadingData.frame.toWorld(local_wi);
		reflectedColour = evaluate(shadingData, world_wi);

		pdf = PDF(shadingData, world_wi);

		return world_wi;
	}
	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with Mirror evaluation code
		Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);
		float cosTheta = std::abs(local_wo.z);
		Colour F0 = albedo->sample(shadingData.tu, shadingData.tv);

		float temp = 1.0f - cosTheta;
		float schlick = temp * temp;  
		schlick = schlick * schlick;  
		schlick = schlick * temp;     

		Colour fresnel = F0 + (Colour(1.0f, 1.0f, 1.0f) - F0) * schlick;

		return fresnel / std::abs(local_wo.z);
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with Mirror PDF
		return 1.0f;
	}
	bool isPureSpecular()
	{
		return true;
	}
	bool isTwoSided()
	{
		return true;
	}
	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};


class ConductorBSDF : public BSDF
{
public:
	Texture* albedo;
	Colour eta;
	Colour k;
	float alpha;
	ConductorBSDF() = default;
	ConductorBSDF(Texture* _albedo, Colour _eta, Colour _k, float roughness)
	{
		albedo = _albedo;
		eta = _eta;
		k = _k;
		alpha = 1.62142f * sqrtf(roughness);
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Replace this with Conductor sampling code
		Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);

		if (alpha < EPSILON)
		{
			// mirror-like case
			Vec3 local_wi = Vec3(-local_wo.x, -local_wo.y, local_wo.z);
			Vec3 world_wi = shadingData.frame.toWorld(local_wi);

			float cosTheta = std::abs(local_wo.z);
			Colour F0 = albedo->sample(shadingData.tu, shadingData.tv);

			float temp = 1.0f - cosTheta;
			float schlick = temp * temp;
			schlick = schlick * schlick;
			schlick = schlick * temp;

			Colour fresnel = F0 + (Colour(1.0f, 1.0f, 1.0f) - F0) * schlick;

			reflectedColour = fresnel / std::abs(local_wo.z);

			pdf = 1.0f;

			return world_wi;
		}
		// roughness term
		float r1 = sampler->next();
		float r2 = sampler->next();
		float phiM = 2.0f * M_PI * r2;

		float cosThetaM = sqrtf((1.0f - r1) / (1.0f + (alpha * alpha - 1.0f) * r1));
		float sinThetaM = sqrtf(1.0f - cosThetaM * cosThetaM);
		Vec3 wm = Vec3(sinThetaM * cosf(phiM), sinThetaM * sinf(phiM), cosThetaM);
		Vec3 local_wi = wm *Dot(local_wo, wm)* 2.0f - local_wo;

		// DFG
		float D = ShadingHelper::Dggx(wm, alpha);
		Colour F = ShadingHelper::fresnelConductor(local_wi.dot(wm), eta, k);
		float G = ShadingHelper::Gggx(local_wi, local_wo, alpha);

		pdf = D * cosThetaM / (4.0f * local_wo.dot(wm));

		reflectedColour = (F * G * D) / (4.0f * std::abs(local_wi.z) * std::abs(local_wo.z));

		return shadingData.frame.toWorld(local_wi);
	}
	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with Conductor evaluation code
		Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);
		Vec3 local_wi = shadingData.frame.toLocal(wi);
		 if (local_wo.z <= EPSILON || local_wi.z <= EPSILON)
		 {
			 return Colour(0.0f, 0.0f, 0.0f);
		 }
		 //as above
		 Vec3 h = (local_wi + local_wo).normalize();
		 float G = ShadingHelper::Gggx(local_wi, local_wo, alpha);
		 float D = ShadingHelper::Dggx(h, alpha);
		 Colour F = ShadingHelper::fresnelConductor(local_wi.dot(h), eta, k);
		 float denominator = 4 * std::abs(local_wi.z) * std::abs(local_wo.z);
		 if (denominator < EPSILON)
		 {
			 return Colour(1.0f, 1.0f, 1.0f);
		 }
		 return (F * G * D) / denominator;
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with Conductor PDF
		Vec3 woLocal = shadingData.frame.toLocal(shadingData.wo);
		Vec3 wiLocal = shadingData.frame.toLocal(wi);
		
		Vec3 hLocal = (woLocal + wiLocal).normalize();

		float D = ShadingHelper::Dggx(hLocal, alpha);
		float woDotH = Dot(woLocal, hLocal);
		return D * hLocal.z / (4.0f * woDotH);
	}
	bool isPureSpecular()
	{
		return false;
	}
	bool isTwoSided()
	{
		return true;
	}
	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class GlassBSDF : public BSDF
{
public:
	Texture* albedo;
	float intIOR;
	float extIOR;
	GlassBSDF() = default;
	GlassBSDF(Texture* _albedo, float _intIOR, float _extIOR)
	{
		albedo = _albedo;
		intIOR = _intIOR;
		extIOR = _extIOR;
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		//Vec3 woLocal = shadingData.frame.toLocal(shadingData.wo);
		//float cosTheta = ShadingHelper::CosTheta(woLocal);

		//float iorT, iorI;
		//ShadingHelper::setIOR(cosTheta, iorI, iorT, intIOR, extIOR);

		//float refractionIndex = iorI / iorT;
		//float F = ShadingHelper::fresnelDielectric(cosTheta, iorI, iorT);
		//Vec3 wi = Vec3(0, 0, 0);

		//bool reflect = sampler->next() < F;

		//if (reflect)
		//{
		//	//Reflect
		//	wi = Vec3(-woLocal.x, -woLocal.y, woLocal.z);
		//	reflectedColour = albedo->sample(shadingData.tu, shadingData.tv);
		//	pdf = F;
		//}
		//else
		//{
		//	//Refract
		//	float sinThetaI = sqrtf(std::max(0.0f, 1.0f - powf(cosTheta, 2)));
		//	float sinThetaT = refractionIndex * sinThetaI;

		//	if (sinThetaT >= 1.0f) {
		//		//Total internal reflection
		//		wi = Vec3(-woLocal.x, -woLocal.y, woLocal.z);
		//		reflectedColour = albedo->sample(shadingData.tu, shadingData.tv);
		//		pdf = 1.0f;
		//	}
		//	else
		//	{
		//		float cosThetaT = sqrtf(std::max(0.0f, 1 - powf(sinThetaT, 2)));


		//		wi = Vec3(-woLocal.x * refractionIndex, -woLocal.y * refractionIndex, 0);
		//		wi.z = cosTheta > 0 ? -cosThetaT : cosThetaT;
		//		wi = wi.normalize();
		//		pdf = (1.0f - F);// * (refractionIndex * refractionIndex);
		//		reflectedColour = albedo->sample(shadingData.tu, shadingData.tv) * (pdf * refractionIndex * refractionIndex);
		//	}
		//}


		//return shadingData.frame.toWorld(wi.normalize());



		// new sample method
		const Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);
		const float cosTheta = local_wo.z;
		const float F = ShadingHelper::fresnelDielectric(cosTheta, intIOR, extIOR);

		const bool entering = cosTheta > 0.0f;
		const float etaI = entering ? extIOR : intIOR;
		const float etaT = entering ? intIOR : extIOR;
		const float eta = etaI / etaT;

		Vec3 local_wi;
		const Colour baseColor = albedo->sample(shadingData.tu, shadingData.tv);
		auto setMirrorReflection = [&]() {
			local_wi = Vec3(-local_wo.x, -local_wo.y, local_wo.z);
			reflectedColour = baseColor / std::abs(local_wo.z);
			pdf = 1.0f;
		};

		// Choose reflection by Fresnel, otherwise try refraction.
		if (sampler->next() < F)
		{
			setMirrorReflection();
		}
		else
		{
			const float cosThetaI = std::abs(cosTheta);
			const float sin2ThetaI = 1.0f - cosThetaI * cosThetaI;
			const float sin2ThetaT = eta * eta * sin2ThetaI;

			// Total internal reflection falls back to mirror reflection.
			if (sin2ThetaT >= 1.0f)
			{
				setMirrorReflection();
			}
			else
			{
				const float cosThetaT = std::sqrt(1.0f - sin2ThetaT);
				const float sign = entering ? -1.0f : 1.0f;
				local_wi = Vec3(-eta * local_wo.x, -eta * local_wo.y, sign * cosThetaT);
				const float etaScale = (etaI * etaI) / (etaT * etaT);
				reflectedColour = baseColor * etaScale / std::abs(cosThetaT);
				pdf = 1.0f;
			}
		}

		return shadingData.frame.toWorld(local_wi);
	}
	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		return Colour(0.0f, 0.0f, 0.0f);
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		return 0.0f;
	}
	bool isPureSpecular()
	{
		return true;
	}
	bool isTwoSided()
	{
		return false;
	}
	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class DielectricBSDF : public BSDF
{
public:
	Texture* albedo;
	float intIOR;
	float extIOR;
	float alpha;
	DielectricBSDF() = default;
	DielectricBSDF(Texture* _albedo, float _intIOR, float _extIOR, float roughness)
	{
		albedo = _albedo;
		intIOR = _intIOR;
		extIOR = _extIOR;
		alpha = 1.62142f * sqrtf(roughness);
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Replace this with Dielectric sampling code
		Vec3 wi = SamplingDistributions::cosineSampleHemisphere(sampler->next(), sampler->next());
		pdf = wi.z / M_PI;
		reflectedColour = albedo->sample(shadingData.tu, shadingData.tv) / M_PI;
		wi = shadingData.frame.toWorld(wi);
		return wi;
	}
	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with Dielectric evaluation code
		return albedo->sample(shadingData.tu, shadingData.tv) / M_PI;
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with Dielectric PDF
		Vec3 wiLocal = shadingData.frame.toLocal(wi);
		return SamplingDistributions::cosineHemispherePDF(wiLocal);
	}
	bool isPureSpecular()
	{
		return false;
	}
	bool isTwoSided()
	{
		return false;
	}
	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class OrenNayarBSDF : public BSDF
{
public:
	Texture* albedo;
	float sigma;
	OrenNayarBSDF() = default;
	OrenNayarBSDF(Texture* _albedo, float _sigma)
	{
		albedo = _albedo;
		sigma = _sigma;
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Replace this with OrenNayar sampling code
		Vec3 wi = SamplingDistributions::cosineSampleHemisphere(sampler->next(), sampler->next());
		pdf = wi.z / M_PI;
		reflectedColour = albedo->sample(shadingData.tu, shadingData.tv) / M_PI;
		wi = shadingData.frame.toWorld(wi);
		return wi;
	}
	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with OrenNayar evaluation code
		return albedo->sample(shadingData.tu, shadingData.tv) / M_PI;
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with OrenNayar PDF
		Vec3 wiLocal = shadingData.frame.toLocal(wi);
		return SamplingDistributions::cosineHemispherePDF(wiLocal);
	}
	bool isPureSpecular()
	{
		return false;
	}
	bool isTwoSided()
	{
		return true;
	}
	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class PlasticBSDF : public BSDF
{
public:
	Texture* albedo;
	float intIOR;
	float extIOR;
	float alpha;
	PlasticBSDF() = default;
	PlasticBSDF(Texture* _albedo, float _intIOR, float _extIOR, float roughness)
	{
		albedo = _albedo;
		intIOR = _intIOR;
		extIOR = _extIOR;
		alpha = 1.62142f * sqrtf(roughness);
	}
	float alphaToPhongExponent()
	{
		return (2.0f / SQ(std::max(alpha, 0.001f))) - 2.0f;
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Replace this with Plastic sampling code

		//Vec3 woLocal = shadingData.frame.toLocal(shadingData.wo);
		//float cosView = ShadingHelper::CosTheta(woLocal);

		//if (cosView <= 0.0f)
		//{
		//	pdf = 1.0f;
		//	reflectedColour = Colour(0.0f, 0.0f, 0.0f);
		//	return Vec3(0.0f, 0.0f, 0.0f);
		//}

		//float iorT, iorI;
		//ShadingHelper::setIOR(cosView, iorI, iorT, intIOR, extIOR);

		//float iorRatio = iorI / iorT;
		//float weightSpec = ShadingHelper::fresnelDielectric(cosView, iorI, iorT);
		//float weightDiff = 1.0f - weightSpec;
		//Vec3 wiLocal;
		//float pdfDiffuse, pdfGlossy;

		//float phongN = alphaToPhongExponent();

		//float s1 = sampler->next();
		//float s2 = sampler->next();
		//float choose = sampler->next();

		//Vec3 wrLocal = Vec3(-woLocal.x, -woLocal.y, woLocal.z);
		//if (choose > weightSpec)
		//{
		//	//Diffuse
		//	wiLocal = SamplingDistributions::cosineSampleHemisphere(s1, s2);
		//	pdfDiffuse = wiLocal.z / M_PI;
		//	pdfGlossy = 0;;
		//}
		//else
		//{
		//	//Specular
		//	float cosLobe = powf(s1, 1.0f / (phongN + 1.f));
		//	float cosLobe2 = cosLobe * cosLobe;
		//	float sinLobe = sqrtf(std::max(0.0f, 1.0f - cosLobe2));
		//	float phi = 2 * M_PI * s2;

		//	Vec3 lobeDir = Vec3(sinLobe * cos(phi), sinLobe * sin(phi), cosLobe);

		//	Frame wrFrame;
		//	wrFrame.fromVector(wrLocal);
		//	wiLocal = wrFrame.toLocal(lobeDir);

		//	float maxWrW = std::max(0.0f, Dot(wrLocal, wiLocal));
		//	pdfGlossy = ((phongN + 1) * powf(maxWrW, phongN) / (2 * M_PI));
		//	pdfDiffuse = 0;
		//}
		//float cosAlpha = std::max(0.0f, Dot(wrLocal, wiLocal));
		//float pDiff = wiLocal.z / M_PI;
		//float pSpec = (phongN + 1) * powf(cosAlpha, phongN) / (2 * M_PI);
		//pdf = weightDiff * pDiff + weightSpec * pSpec;


		//Colour diffuse = albedo->sample(shadingData.tu, shadingData.tv) * weightDiff / M_PI;
		//float gloss = weightSpec * ((phongN + 2) / (2 * M_PI)) * powf(cosAlpha, phongN);
		//Colour glossy = Colour(gloss, gloss, gloss);
		//reflectedColour = (diffuse + glossy);



		float e = alphaToPhongExponent();
		Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);
		Vec3 local_wr = Vec3(-local_wo.x, -local_wo.y, local_wo.z);
		Vec3 world_wr = shadingData.frame.toWorld(local_wr);
		Frame lobeFrame;
		lobeFrame.fromVector(world_wr);

		float xi1 = sampler->next();
		float xi2 = sampler->next();

		float cosThetaLobe = std::pow(xi1, 1.0f / (e + 1.0f));
		float sinThetaLobe = std::sqrt(std::max(0.0f, 1.0f - cosThetaLobe * cosThetaLobe));

		float phiLobe = 2.0f * M_PI * xi2;
		Vec3 w_lobe = Vec3(
			sinThetaLobe * std::cos(phiLobe),
			sinThetaLobe * std::sin(phiLobe),
			cosThetaLobe
		);

		Vec3 world_wi = lobeFrame.toWorld(w_lobe);
		Vec3 local_wi = shadingData.frame.toLocal(world_wi);
		if (local_wi.z <= 0.0f || local_wo.z <= 0.0f)
		{
			pdf = 0.0f;
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			return world_wi;
		}

		pdf = PDF(shadingData, world_wi);
		reflectedColour = evaluate(shadingData, world_wi);

		return world_wi;
	}
	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with Plastic evaluation code
		Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);
		Vec3 local_wi = shadingData.frame.toLocal(wi);

		if (local_wo.z <= 0.0f || local_wi.z <= 0.0f)
			return Colour(0.0f, 0.0f, 0.0f);

		float e = alphaToPhongExponent();
		Vec3 local_wr = Vec3(-local_wo.x, -local_wo.y, local_wo.z);

		float cosAlpha = std::max(0.0f, Dot(local_wr, local_wi));
		float fp = ((e + 2.0f) / (2.0f * M_PI)) * std::pow(cosAlpha, e);
		Colour baseColor = albedo->sample(shadingData.tu, shadingData.tv);
		Colour fd = baseColor / M_PI;
		
		float F = ShadingHelper::fresnelDielectric(Dot(local_wr, local_wi), intIOR, extIOR);

		return fd*(1-F) + Colour(1.0f,1.0f,1.0f)* fp * F;
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Replace this with Plastic PDF
		Vec3 local_wo = shadingData.frame.toLocal(shadingData.wo);
		Vec3 local_wi = shadingData.frame.toLocal(wi);

		if (local_wo.z <= 0.0f || local_wi.z <= 0.0f)
			return 0.0f;

		float e = alphaToPhongExponent();
		Vec3 local_wr = Vec3(-local_wo.x, -local_wo.y, local_wo.z);

		float cosAlpha = std::max(0.0f, Dot(local_wr, local_wi));

		float pdf = ((e + 1.0f) / (2.0f * M_PI)) * std::pow(cosAlpha, e);

		return pdf;
	}
	bool isPureSpecular()
	{
		return false;
	}
	bool isTwoSided()
	{
		return true;
	}
	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class LayeredBSDF : public BSDF
{
public:
	BSDF* base;
	Colour sigmaa;
	float thickness;
	float intIOR;
	float extIOR;
	LayeredBSDF() = default;
	LayeredBSDF(BSDF* _base, Colour _sigmaa, float _thickness, float _intIOR, float _extIOR)
	{
		base = _base;
		sigmaa = _sigmaa;
		thickness = _thickness;
		intIOR = _intIOR;
		extIOR = _extIOR;
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Add code to include layered sampling
		return base->sample(shadingData, sampler, reflectedColour, pdf);
	}
	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		// Add code for evaluation of layer
		return base->evaluate(shadingData, wi);
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Add code to include PDF for sampling layered BSDF
		return base->PDF(shadingData, wi);
	}
	bool isPureSpecular()
	{
		return base->isPureSpecular();
	}
	bool isTwoSided()
	{
		return true;
	}
	float mask(const ShadingData& shadingData)
	{
		return base->mask(shadingData);
	}
};