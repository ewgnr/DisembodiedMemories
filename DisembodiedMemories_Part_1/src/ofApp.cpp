#include "ofApp.h"
#include <iostream>

//--------------------------------------------------------------
void ofApp::setup()
{
	ofSoundStreamSettings settings;
	settings.setApi(ofSoundDevice::Api::MS_ASIO);
	auto devices = soundStream.getDeviceList(ofSoundDevice::Api::MS_ASIO);

	int deviceIndex = -1;
	for (size_t i = 0; i < devices.size(); ++i)
	{
		if (devices[i].name.find("Fireface") != std::string::npos && devices[i].outputChannels >= 2)
		{
			deviceIndex = i;
			break;
		}
	}

	if (deviceIndex < 0)
	{
		ofLogError() << "Fireface ASIO nicht gefunden";
		return;
	}

	settings.setOutDevice(devices[deviceIndex]);
	settings.numOutputChannels = 2;
	settings.bufferSize = 512;
	settings.numBuffers = 3;
	settings.sampleRate = SAMPLE_RATE;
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

	overtones.resize(numOvertones);
	overtonesEnabled.resize(numOvertones, true);

	for (int i = 0; i < numOvertones; ++i) {
		overtones[i] = OvertoneVoice(SAMPLE_RATE);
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

	double timeDilation = computeTimeDilation(WATER_DROP_M);

	elapsedTime += bufferSize * dt;

	scoreTime += bufferSize * dt;
	updatePhase(scoreTime);

	double phaseDuration = 100.0;
	double phaseProgress = ofClamp((elapsedTime - phaseStartTime) / phaseDuration, 0.0, 1.0);
	double filterCycles = 4.0;

	double currentFilterFactor = ofClamp(
		filterFactor + 0.3 * sin(phaseProgress * TWO_PI * filterCycles), 0.0, 1.0);

	for (int i = 0; i < bufferSize; ++i)
	{
		double sampleL = 0.0;
		double sampleR = 0.0;
		double subL = 0.0;
		double subR = 0.0;

		double dtDilated = dt * timeDilation;

		for (int j = 0; j < numImpulses; ++j)
		{
			if (!impulseEnabled[j] || impulseTable[j].type != ImpulseType::Subs) continue;

			auto p = DamPhysics::computeImpulseParams(
				impulseTable[j].side == Side::Right,
				impulseTable[j].distance_m,
				WATER_DROP_M * DIST_FACTORS_SUBS[0],
				WATER_DROP_M * DIST_FACTORS_SUBS[4],
				0.9,
				ImpulseType::Subs);

			double tempoMod = 1.0 + 0.02 * modOsc[j].play(0.2);
			double trigger = metros[j].play(
				tempo * p.rateHz * tempoMod * PHYSICS_TIME_DILATION * timeDilation);

			if (trigger <= 0.0) continue;

			if (ImpulseVoice * v = impulseVoices.allocate())
			{
				double baseDur = ofLerp(25.0, 90.0, p.dNorm);
				double durDrift = 1.0 + 0.15 * sin(elapsedTime * 0.01 + j);

				v->start(p.freqHz, baseDur * durDrift, p.amp);
				v->setFilterBaseFreqs(p.lpf, p.hpf);

				SubRouting sr;
				double widthL = 0.5, widthR = 0.5;

				switch (impulseTable[j].subZone)
				{
				case SubZone::InnerLeft:
					widthL = 0.9;
					widthR = 0.1;
					break;
				case SubZone::InnerRight:
					widthL = 0.1;
					widthR = 0.9;
					break;
				case SubZone::Center:
					widthL = 0.5;
					widthR = 0.5;
					break;
				case SubZone::OuterLeft:
					widthL = 0.7;
					widthR = 0.3;
					break;
				case SubZone::OuterRight:
					widthL = 0.3;
					widthR = 0.7;
					break;
				}

				if (impulseTable[j].side == Side::Left)
				{
					sr.left = widthL;
					sr.right = widthR * 0.5;
				}
				else
				{
					sr.left = widthL * 0.5;
					sr.right = widthR;
				}

				double drift = 0.05 * sin(elapsedTime * 0.02 + j);
				sr.left *= (1.0 - drift);
				sr.right *= (1.0 + drift);

				v->setSubRouting(sr);
			}
		}

		for (int v = 0; v < impulseVoices.size(); ++v)
		{
			if (!impulseVoices[v].isActive()) continue;
			auto [l, r] = impulseVoices[v].play(dtDilated, subL, subR, currentFilterFactor, panDyn);
			sampleL += l;
			sampleR += r;
		}

		for (int j = 0; j < numOvertones; ++j)
		{
			if (!overtonesEnabled[j]) continue;

			double overtoneL = 0.0;
			double overtoneR = 0.0;

			for (int v = 0; v < impulseVoices.size(); ++v)
			{
				if (!impulseVoices[v].isActive()) continue;

				double subAmp = impulseVoices[v].getAmplitude();
				double subFreq = impulseVoices[v].getFreqHz();
				double dNorm = ofClamp(j / double(numOvertones), 0.0, 1.0);

				double overtoneFreq = subFreq * ofLerp(1.01, 1.05, dNorm);
				double overtoneAmp = subAmp * ofLerp(0.02, 0.05, dNorm);
				double lpf = ofLerp(5000.0, 2000.0, dNorm);
				double hpf = ofLerp(300.0, 150.0, dNorm);
				double drive = 1.0 + dNorm;

				overtones[j].setFreq(overtoneFreq);
				overtones[j].setAmp(overtoneAmp);
				overtones[j].setFilterBaseFreqs(lpf, hpf);
				overtones[j].setDrive(drive);

				double pan = ofClamp(0.2 + 0.6 * j / double(numOvertones), 0.0, 1.0);
				overtones[j].setPan(pan);

				auto [l, r] = overtones[j].play(dtDilated, currentFilterFactor, panDyn);
				overtoneL += l;
				overtoneR += r;
			}

			sampleL += overtoneL;
			sampleR += overtoneR;
		}

		sampleL += subL * 0.8;
		sampleR += subR * 0.8;

		buffer.getSample(i, 0) = sampleL;
		buffer.getSample(i, 1) = sampleR;

		elapsedTime += dtDilated;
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

	if (key >= '1' && key <= '8')
	{
		int index = key - '1';
		if (index < numOvertones)
		{
			overtonesEnabled[index] = !overtonesEnabled[index];
			std::cout << "Overtone " << (index + 1)
					  << (overtonesEnabled[index] ? " AN" : " AUS") << std::endl;
		}
		return;
	}

	const char subKeys[] = { 'q', 'w', 'e', 'r', 't', 'z', 'u', 'i' };
	for (int i = 0; i < 8; ++i)
	{
		if (key == subKeys[i])
		{
			int index = numImpulses - 8 + i;
			if (index < numImpulses) {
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

		auto enableSubs = [&](int startFactor, int endFactor)
		{
			for (int i = 0; i < impulseTable.size(); ++i)
			{
				if (impulseTable[i].type == ImpulseType::Subs && impulseTable[i].distance_m >= DIST_FACTORS_SUBS[startFactor] * WATER_DROP_M && impulseTable[i].distance_m <= DIST_FACTORS_SUBS[endFactor] * WATER_DROP_M) {
					impulseEnabled[i] = true;
				}
			}
		};

		auto enableTopsRelativeToSubs = [&](int subStartFactor, int subEndFactor)
		{
			for (int i = 0; i < impulseTable.size(); ++i)
			{
				if (impulseTable[i].type == ImpulseType::Tops)
				{
					for (int s = 0; s < impulseTable.size(); ++s)
					{
						if (impulseTable[s].type == ImpulseType::Subs && impulseTable[s].distance_m >= DIST_FACTORS_SUBS[subStartFactor] * WATER_DROP_M && impulseTable[s].distance_m <= DIST_FACTORS_SUBS[subEndFactor] * WATER_DROP_M)
						{
							impulseEnabled[i] = true;
							break;
						}
					}
				}
			}
		};

		switch (currentPhase)
		{
		case Phase::PhaseI_Ortung:
			enableSubs(0, 0);
			filterFactor = 0.0;
			break;

		case Phase::PhaseII_Wasserreaktion:
			enableSubs(0, 0);
			enableTopsRelativeToSubs(0, 0);
			filterFactor = 0.2;
			break;

		case Phase::PhaseIII_StabilerPuls:
			enableSubs(0, 2);
			enableTopsRelativeToSubs(0, 2);
			filterFactor = 0.4;
			break;

		case Phase::PhaseIV_Entkopplung:
			enableSubs(2, 3);
			enableTopsRelativeToSubs(2, 3);
			filterFactor = 0.6;
			break;

		case Phase::PhaseV_Seeraum:
			enableSubs(3, 4);
			enableTopsRelativeToSubs(3, 4);
			filterFactor = 0.8;
			break;

		case Phase::PhaseVI_Rueckbindung:
			enableSubs(3, 3);
			enableTopsRelativeToSubs(3, 3);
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
