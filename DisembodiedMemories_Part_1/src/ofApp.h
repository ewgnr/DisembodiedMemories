#pragma once
#include "LinearEnvelope.h"
#include "Metronome.h"
#include "OnePoleHiPassFilter.h"
#include "OnePoleLoPassFilter.h"
#include "PulseWaveGenerator.h"
#include "SineToneGenerator.h"
#include "VoicePool.h"
#include "ofMain.h"
#include <cmath>

#define SAMPLE_RATE 48000

#ifndef M_PI
	#define M_PI 3.14159265358979323846
#endif

struct SpeakerPos
{
	double x;
	double y;
};

SpeakerPos tops[4] = { { -0.9, 0 }, { -0.7, 0 }, { 0.7, 0 }, { 0.9, 0 } };
SpeakerPos subs[4] = { { -0.5, 0 }, { -0.25, 0 }, { 0.25, 0 }, { 0.5, 0 } };

constexpr double PHYSICS_TIME_DILATION = 0.15;

constexpr double WATER_DROP_M = 30.0;
constexpr double WATER_DROP_MIN = 2.0;
constexpr double WATER_DROP_MAX = 65.0;
constexpr double DIST_BASE = WATER_DROP_M;

constexpr double DIST_FACTORS_TOPS[] = { 1, 2, 4, 8, 16 };
constexpr double DIST_FACTORS_SUBS[] = { 2, 4, 5.33, 8.9, 16 };

constexpr int MAX_IMPULSES = 32;

enum class Phase
{
	PhaseI_Ortung,
	PhaseII_Wasserreaktion,
	PhaseIII_StabilerPuls,
	PhaseIV_Entkopplung,
	PhaseV_Seeraum,
	PhaseVI_Rueckbindung,
	PhaseVII_Stop
};

Phase currentPhase = Phase::PhaseI_Ortung;
double phaseStartTime = 0.0;

inline void disableAllImpulses(std::vector<bool> & impulses)
{
	std::fill(impulses.begin(), impulses.end(), false);
}

enum class ImpulseType
{
	Tops = 0,
	Subs = 1
};

enum class SubZone
{
	InnerLeft,
	InnerRight,
	Center,
	OuterLeft,
	OuterRight
};

struct SubRouting
{
	double left = 0.0;
	double right = 0.0;
};

enum class Side
{
	Left,
	Right
};

struct ImpulseSpec
{
	ImpulseType type;
	Side side;
	double distance_m;
	SubZone subZone;
	int subClass = 0;
};

inline SubZone mapSubZone(double distance_m)
{
	if (distance_m < WATER_DROP_M * 4.0) return SubZone::InnerLeft;
	if (distance_m < WATER_DROP_M * 5.5) return SubZone::InnerRight;
	if (distance_m < WATER_DROP_M * 9.0) return SubZone::Center;
	if (distance_m < WATER_DROP_M * 12.0) return SubZone::OuterLeft;
	if (distance_m < WATER_DROP_M * 16.0) return SubZone::OuterRight;
	return SubZone::OuterRight;
}

void generateImpulseTable(std::vector<ImpulseSpec> & table, double waterDropM)
{
	table.clear();
	for (double factor : DIST_FACTORS_SUBS)
	{
		double dist = waterDropM * factor;
		SubZone sz = mapSubZone(dist);
		for (Side side : { Side::Left, Side::Right })
		{
			table.push_back({ ImpulseType::Subs, side, dist, sz });
		}
	}
}

inline double computeWaterNorm(double waterDropM)
{
	return ofClamp((waterDropM - WATER_DROP_MIN) / (WATER_DROP_MAX - WATER_DROP_MIN),
		0.0, 1.0);
}

inline double computeTimeDilation(double waterDropM)
{
	double wNorm = computeWaterNorm(waterDropM);
	return ofLerp(1.0, 0.08, std::pow(wNorm, 1.4));
}


namespace DamPhysics
{
inline double computeDNorm(double distance_m, double minDist, double maxDist)
{
	return ofClamp((distance_m - minDist) / (maxDist - minDist), 0.0, 1.0);
}

struct ImpulseParams
{
	double pan;			// 0..1
	double amp;			// 0..1
	double freqHz;		// Hz
	double duration;	// sec
	double lpf;			// Hz
	double hpf;			// Hz
	double drive;		// Gain
	double rateHz;		// Trigger-Rate (Hz)
	double dNorm;		// 0..1
};

inline ImpulseParams computeImpulseParams(
	bool isRight,
	double distance_m,
	double minDist,
	double maxDist,
	double maxPanWidth,
	ImpulseType type)
	{
		double dNorm = computeDNorm(distance_m, minDist, maxDist);

		ImpulseParams p;
		p.dNorm = dNorm;

		double side = isRight ? +1.0 : -1.0;
		p.pan = ofClamp(0.5 + side * dNorm * maxPanWidth, 0.0, 1.0);

		if (type == ImpulseType::Tops)
			p.amp = ofLerp(0.020, 0.008, dNorm);
		else
			p.amp = ofLerp(0.030, 0.015, dNorm);

		if (type == ImpulseType::Tops)
			p.freqHz = ofLerp(4000.0, 1500.0, dNorm);
		else
			p.freqHz = ofLerp(40.0, 18.0, dNorm);

		if (type == ImpulseType::Tops)
			p.duration = ofLerp(0.020, 0.050, dNorm);
		else
			p.duration = ofLerp(0.3, 2.5, dNorm);

		if (type == ImpulseType::Tops)
		{
			p.lpf = ofLerp(5000.0, 2000.0, dNorm);
			p.hpf = ofLerp(300.0, 150.0, dNorm);
			p.drive = 1.5 + dNorm * 2.0;
		}
		else
		{
			p.lpf = ofLerp(140.0, 60.0, dNorm);
			p.hpf = ofLerp(35.0, 18.0, dNorm);
			p.drive = 0.8;
		}

		if (type == ImpulseType::Tops)
			p.rateHz = ofLerp(4.0, 0.4, dNorm);
		else
			p.rateHz = ofLerp(1.2, 0.15, dNorm);

		return p;
	}
}

class Resonator
{
public:
	Resonator(double sampleRate = 44100.0)
		: fs(sampleRate)
		, a1(0.0)
		, a2(0.0)
		, b0(0.0)
		, y1(0.0)
		, y2(0.0)
		, drive(1.0)
		, saturate(true)
		, feedback(0) { }

	void setParams(double f0, double bw)
	{
		f0 = std::fmax(1.0, std::fmin(f0, fs * 0.45));
		bw = std::fmax(0.1, bw);

		double omega = 2.0 * M_PI * f0 / fs;
		double r = std::exp(-M_PI * bw / fs);

		a1 = -2.0 * r * std::cos(omega);
		a2 = r * r;

		b0 = std::sqrt(1.0 - r * r);
	}

	void setDrive(double d) { drive = d; }
	void enableSaturation(bool e) { saturate = e; }

	double play(double x) {
		double fb = feedback * y1;
		double y = b0 * (x * drive + fb) - a1 * y1 - a2 * y2;

		if (saturate)
			y = std::tanh(y);

		y2 = y1;
		y1 = y;
		return y;
	}

	void reset()
	{
		y1 = y2 = 0.0;
	}

private:
	double fs;
	double a1, a2, b0;
	double y1, y2;

	double drive;
	bool saturate;
	double feedback;
};

class ImpulseVoice : public Voice
{
public:
	ImpulseVoice(double sampleRate = 48000.0)
		: sampleRate(sampleRate)
		, pulse(sampleRate)
		, lpf(sampleRate)
		, hpf(sampleRate)
		, exciteHPF(sampleRate)
		, lpfBaseFreq(0)
		, hpfBaseFreq(0)
		, env()
		, amp(1.0)
		, freq(0)
		, resMix(0.6)
		, resFreq(60.0)
		, resBW(10.0) { }

	void start(double frequencyHz, double durationSec, double amplitude = 1.0)
	{
		Voice::start(frequencyHz, durationSec, sampleRate);
		freq = frequencyHz;
		amp = amplitude;

		pulse.reset();
		lpf.reset();
		hpf.reset();
		exciteHPF.reset();
		lowRes.reset();
		env.reset();

		env.set({ { 1.0, 1.0 },
			{ 10.0, 0.0 } });

		lowRes.setParams(freq, resBW);
		lowRes.setDrive(1.0);
		lowRes.enableSaturation(true);
	}

	void setFilterBaseFreqs(double lpfFreq, double hpfFreq)
	{
		lpfBaseFreq = lpfFreq;
		hpfBaseFreq = hpfFreq;
	}

	void setResonator(double freq, double bw, double mix)
	{
		resFreq = freq;
		resBW = bw;
		resMix = mix;
	}

	void setSubRouting(const SubRouting & r)
	{
		subRouting = r;
	}

	void setAmp(double a) { amp = a; }
	void setFreq(double f) { freq = f; }

	double getAmplitude() const { return amp; }
	double getFreqHz() const { return freq; }

	std::pair<double, double> play(double dt, double & subL, double & subR, double filterFactor = 1.0, double panDyn = 0.5) {
		if (!isActive()) return { 0.0, 0.0 };

		double src = pulse.play(freq) * amp;

		double excite = exciteHPF.play(src, 180.0);
		double low = lowRes.play(excite) * 2.0;
		double sample = src + low * resMix;

		double dynLPF = std::max(lpfBaseFreq, 200.0) * (0.3 + 0.7 * filterFactor);
		double dynHPF = std::min(hpfBaseFreq, 20.0) * (0.3 + 0.7 * filterFactor);
		sample = lpf.play(sample, dynLPF);
		sample = hpf.play(sample, dynHPF);
		sample *= env.play(dt);

		subL += sample * subRouting.left;
		subR += sample * subRouting.right;

		Voice::play();
		return { 0.0, 0.0 };
	}

private:
	double sampleRate;
	double lpfBaseFreq;
	double hpfBaseFreq;
	double amp;
	double freq;
	SubRouting subRouting;

	double resMix;
	double resFreq;
	double resBW;

	PulseWaveGenerator pulse;
	OnePoleLoPassFilter lpf;
	OnePoleHiPassFilter hpf;
	OnePoleHiPassFilter exciteHPF;
	Resonator lowRes;
	LinearEnvelope env;
};

class OvertoneVoice
{
public:
	OvertoneVoice(double sampleRate = 48000.0)
		: sampleRate(sampleRate)
		, pulse(sampleRate)
		, lpf(sampleRate)
		, hpf(sampleRate)
		, env()
		, pan(0.5)
		, amp(0.1)
		, freq(440.0)
		, drive(0) { }

	void start(double frequencyHz, double amplitude = 0.05)
	{
		freq = frequencyHz;
		amp = amplitude;

		pulse.reset();
		lpf.reset();
		hpf.reset();
		env.reset();

		env.set({ { 1.0, 1.0 },
			{ 10.0, 0.0 } });
	}

	void setFreq(double f) { freq = f; }
	void setAmp(double a) { amp = a; }
	void setPan(double p) { pan = std::clamp(p, 0.0, 1.0); }
	double getFreq() const { return freq; }
	double getAmp() const { return amp; }
	double getPan() const { return pan; }
	void setDrive(double d) { drive = d; }
	void setFilterBaseFreqs(double lpfFreq, double hpfFreq)
	{
		lpfBaseFreq = lpfFreq;
		hpfBaseFreq = hpfFreq;
	}

	std::pair<double, double> play(double dt, double filterFactor = 1.0, double panDyn = 0.5)
	{
		double src = pulse.play(freq) * amp;

		src *= (1.0 + drive);

		double dynLPF = lpfBaseFreq * (0.3 + 0.7 * filterFactor);
		double dynHPF = hpfBaseFreq * (0.3 + 0.7 * filterFactor);

		double filtered = lpf.play(src, dynLPF);
		filtered = std::tanh(filtered * 2.0);
		filtered = hpf.play(filtered, dynHPF);
		filtered = std::tanh(filtered * 1.2);

		filtered *= env.play(dt);

		double outL = filtered * std::sqrt(1.0 - pan);
		double outR = filtered * std::sqrt(pan);

		return { outL, outR };
	}

private:
	double sampleRate;
	double freq;
	double amp;
	double pan;
	double lpfBaseFreq = 5000.0;
	double hpfBaseFreq = 300.0;
	double drive;

	PulseWaveGenerator pulse;
	OnePoleLoPassFilter lpf;
	OnePoleHiPassFilter hpf;
	LinearEnvelope env;
};

class ofApp : public ofBaseApp
{
public:
	void setup();
	void audioOut(ofSoundBuffer & buffer);
	void disableAllImpulses();
	void keyPressed(int key);
	void updatePhase(double elapsedSeconds);

private:
	ofSoundStream soundStream;

	std::vector<ImpulseSpec> impulseTable;
	int numImpulses = 0;

	VoicePool<ImpulseVoice, MAX_IMPULSES> impulseVoices;
	std::vector<OvertoneVoice> overtones;
	int numOvertones = 8;

	std::vector<Metronome> metros;
	std::vector<SineToneGenerator> modOsc;

	double airTempC = 6.0;
	double tempDrift = 0.3;

	double filterFactor = 0;
	double tempo = 1;
	double panDyn = 0.5;

	std::vector<bool> impulseEnabled;
	std::vector<bool> overtonesEnabled;

	double elapsedTime = 0.0;
	double scoreTime = 0.0;
};
