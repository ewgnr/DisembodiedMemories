#include "ofApp.h"
#include <iostream>

//--------------------------------------------------------------
void ofApp::setup()
{
	ofSoundStreamSettings settings;
	settings.setApi(ofSoundDevice::Api::MS_DS);

	auto devices = soundStream.getDeviceList(ofSoundDevice::Api::MS_DS);
	for (size_t i = 0; i < devices.size(); ++i)
	{
		auto & d = devices[i];
		std::cout << "Index: " << i << " | Name: " << d.name << std::endl;
	}

	settings.setOutDevice(devices[1]);
	settings.numOutputChannels = 2;
	settings.sampleRate = SAMPLE_RATE;
	settings.bufferSize = 1024;
	settings.numBuffers = 4;
	settings.setOutListener(this);

	soundStream.setup(settings);

	generateImpulseTable(impulseTable, WATER_DROP_M);
	numImpulses = impulseTable.size();

	metros.resize(numImpulses);
	modOsc.resize(numImpulses);
	impulseEnabled.resize(numImpulses, false);

    for (int i = 0; i < numImpulses; ++i)
	{
		metros[i].setSampleRate(SAMPLE_RATE);
		modOsc[i].setSampleRate(SAMPLE_RATE);
	}

	currentPhase = static_cast<Phase>(-1);
	updatePhase(0.0);
}

//--------------------------------------------------------------
void ofApp::audioOut(ofSoundBuffer & buffer)
{
	int nChannels = buffer.getNumChannels();
	int bufferSize = buffer.getNumFrames();
	double dt = 1.0 / SAMPLE_RATE;

	elapsedTime += bufferSize * dt;
	updatePhase(elapsedTime);

	double phaseDuration = 100.0;
	double phaseProgress = ofClamp((elapsedTime - phaseStartTime) / phaseDuration, 0.0, 1.0);
	double filterCycles = 4.0;

	double currentFilterFactor = ofClamp(filterFactor + 0.3 * sin(phaseProgress * TWO_PI * filterCycles), 0.0, 1.0);

	for (int i = 0; i < bufferSize; ++i)
	{
		double sampleL = 0.0;
		double sampleR = 0.0;

		double subL = 0.0;
		double subR = 0.0;

		for (int j = 0; j < numImpulses; ++j)
		{
			if (!impulseEnabled[j]) continue;

			double minDist = (impulseTable[j].type == ImpulseType::Tops)
				? WATER_DROP_M * DIST_FACTORS_TOPS[0]
				: WATER_DROP_M * DIST_FACTORS_SUBS[0];

			double maxDist = (impulseTable[j].type == ImpulseType::Tops)
				? WATER_DROP_M * DIST_FACTORS_TOPS[4]
				: WATER_DROP_M * DIST_FACTORS_SUBS[4];

			auto p = DamPhysics::computeImpulseParams(
				impulseTable[j].side == Side::Right,
				impulseTable[j].distance_m,
				minDist,
				maxDist,
				0.9,
				impulseTable[j].type);

			double tempoMod = 1.0 + 0.02 * modOsc[j].play(0.2);
			double trigger = metros[j].play(tempo * p.rateHz * tempoMod);

			if (trigger <= 0.0) continue;

			if (ImpulseVoice * v = impulseVoices.allocate())
			{
				v->start(p.freqHz, p.duration, p.amp, impulseTable[j].type);
				v->setFilterBaseFreqs(p.lpf, p.hpf);

				if (impulseTable[j].type == ImpulseType::Tops)
				{
					v->setPan(p.pan);
				}
				else
				{
					SubRouting sr;
					switch (impulseTable[j].subZone)
					{
						case SubZone::InnerLeft: sr.left = 1.0; sr.right = 0.0; break;
						case SubZone::InnerRight: sr.left = 0.0; sr.right = 1.0; break;
						case SubZone::Center: sr.left = 0.5; sr.right = 0.5; break;
						case SubZone::OuterLeft: sr.left = 0.8; sr.right = 0.2; break;
						case SubZone::OuterRight: sr.left = 0.2; sr.right = 0.8; break;
					}
					v->setSubRouting(sr);
				}
			}
		}

		for (int v = 0; v < impulseVoices.size(); ++v)
		{
			if (!impulseVoices[v].isActive()) continue;

			auto [l, r] = impulseVoices[v].play(dt, subL, subR, currentFilterFactor, panDyn);
			sampleL += l;
			sampleR += r;
		}

		sampleL += subL * 0.8;
		sampleR += subR * 0.8;

		buffer.getSample(i, 0) = sampleL;
		buffer.getSample(i, 1) = sampleR;
	}
}


//--------------------------------------------------------------
void ofApp::disableAllImpulses()
{
	std::fill(impulseEnabled.begin(), impulseEnabled.end(), false);
}

//--------------------------------------------------------------
void ofApp::keyPressed(int key)
{
	if (key == OF_KEY_UP)
	{
		tempo *= 1.1;
		tempo = ofClamp(tempo, 0.1, 10.0);
		std::cout << "Tempo: " << tempo << std::endl;
		return;
	}
	if (key == OF_KEY_DOWN)
	{
		tempo /= 1.1;
		tempo = ofClamp(tempo, 0.1, 10.0);
		std::cout << "Tempo: " << tempo << std::endl;
		return;
	}

	if (key == '0')
	{
		disableAllImpulses();
		std::cout << "Alle Stimmen AUS" << std::endl;
		return;
	}

	if (key >= '1' && key <= '9')
	{
		int index = key - '1';
		if (index < numImpulses)
		{
			impulseEnabled[index] = !impulseEnabled[index];
			std::cout << "Stimme " << (index + 1)
					  << (impulseEnabled[index] ? " AN" : " AUS") << std::endl;
		}
		return;
	}

	const char subKeys[] = { 'q', 'w', 'e', 'r', 't', 'z', 'u', 'i' };
	for (int i = 0; i < 8; ++i)
	{
		if (key == subKeys[i])
		{
			int index = numImpulses - 8 + i;
			if (index < numImpulses)
			{
				impulseEnabled[index] = !impulseEnabled[index];
				std::cout << "Sub " << (i + 1)
						  << (impulseEnabled[index] ? " AN" : " AUS") << std::endl;
			}
			return;
		}
	}
}

void ofApp::updatePhase(double elapsedSeconds)
{
	Phase newPhase = currentPhase;

if (elapsedSeconds < 100)
		newPhase = Phase::PhaseI_Ortung;
	else if (elapsedSeconds < 200)
		newPhase = Phase::PhaseII_Wasserreaktion;
	else if (elapsedSeconds < 300)
		newPhase = Phase::PhaseIII_StabilerPuls;
	else if (elapsedSeconds < 400)
		newPhase = Phase::PhaseIV_Entkopplung;
	else if (elapsedSeconds < 500)
		newPhase = Phase::PhaseV_Seeraum;
	else if (elapsedSeconds <= 600)
		newPhase = Phase::PhaseVI_Rueckbindung;
	else
		newPhase = Phase::PhaseVII_Stop;

if (newPhase != currentPhase)
{
		currentPhase = newPhase;
		disableAllImpulses();

		auto enableTops = [&](int startFactor, int endFactor)
		{
			for (int i = 0; i < impulseTable.size(); ++i)
			{
				if (impulseTable[i].type == ImpulseType::Tops && impulseTable[i].distance_m >= DIST_FACTORS_TOPS[startFactor] * WATER_DROP_M && impulseTable[i].distance_m <= DIST_FACTORS_TOPS[endFactor] * WATER_DROP_M)
				{
					impulseEnabled[i] = true;
				}
			}
		};

		auto enableSubs = [&](int startFactor, int endFactor)
		{
			for (int i = 0; i < impulseTable.size(); ++i)
			{
				if (impulseTable[i].type == ImpulseType::Subs && impulseTable[i].distance_m >= DIST_FACTORS_SUBS[startFactor] * WATER_DROP_M && impulseTable[i].distance_m <= DIST_FACTORS_SUBS[endFactor] * WATER_DROP_M)
				{
					impulseEnabled[i] = true;
				}
			}
		};

		switch (currentPhase)
		{
		case Phase::PhaseI_Ortung:
			enableTops(0, 0);
			filterFactor = 0;
			break;

		case Phase::PhaseII_Wasserreaktion:
			enableTops(0, 1);
			enableSubs(0, 0);
			filterFactor = 0.2;
			break;

		case Phase::PhaseIII_StabilerPuls:
			enableTops(1, 2);
			enableSubs(0, 2);
			filterFactor = 0.4;
			break;

		case Phase::PhaseIV_Entkopplung:
			enableTops(2, 3);
			enableSubs(2, 3);
			filterFactor = 0.6;
			break;

		case Phase::PhaseV_Seeraum:
			enableSubs(3, 4);
			filterFactor = 0.8;
			break;

		case Phase::PhaseVI_Rueckbindung:
			enableTops(0, 0);
			enableSubs(3, 3);
			filterFactor = 0.0;
			break;

		case Phase::PhaseVII_Stop:
			filterFactor = 0.0;
			std::cout << "Stop-Phase erreicht – alle Impulse deaktiviert." << std::endl;
			break;
		}

		std::cout << "Phase gewechselt zu " << static_cast<int>(currentPhase)
				  << " bei " << elapsedTime << "s" << std::endl;
	}
}
