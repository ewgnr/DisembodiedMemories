#include "ofApp.h"


void generateImpulseTable(std::vector<ImpulseSpec>& table)
{
    table.clear();

    // Tops
    table.push_back({ImpulseType::Tops, Side::Left,  -5.0,  5.0});
    table.push_back({ImpulseType::Tops, Side::Right,  5.0,  5.0});

    // Subs
    table.push_back({ImpulseType::Subs, Side::Left,  -30.0, 30.0});
    table.push_back({ImpulseType::Subs, Side::Left,  -15.0, 15.0});
    table.push_back({ImpulseType::Subs, Side::Right,  15.0, 15.0});
    table.push_back({ImpulseType::Subs, Side::Right,  30.0, 30.0});
}

double computeAirAttenuation(double distance_m, bool isTop)
{
    double alpha = isTop ? ABSORB_TOP : ABSORB_SUB;
    return exp(-alpha * distance_m);
}

// -----------------------------------------------------------------------------
// Setup
// -----------------------------------------------------------------------------
void ofApp::setup()
{
    ofSetFrameRate(FPS);
    ofEnableAlphaBlending();
    ofBackground(0,0,0,0);
	ofSetCircleResolution(100);

    generateImpulseTable(impulseTable);
    impulseEnabled.resize(impulseTable.size(), false);
    frameImpulses.resize(impulseTable.size());

    microphones = {
        {-150, 25}, {150, 25},
        {-160, 50}, {160, 50},
        {-180, 100}, {180, 100}
    };

    radialMesh.setMode(OF_PRIMITIVE_LINES);
    fbo.allocate(ofGetWidth(), ofGetHeight(), GL_RGBA);
    font.load("C:\\Windows\\Fonts\\arial.ttf", 16, true, true); 

    elapsedTime = 0.0;
    updatePhase(0.0);
}

// -----------------------------------------------------------------------------
// Update
// -----------------------------------------------------------------------------
void ofApp::update()
{
    elapsedTime += 1.0 / FPS;
    updatePhase(elapsedTime);
    simulateImpulses(elapsedTime);

    if (elapsedTime > TOTAL_DURATION)
        ofExit();
}

// -----------------------------------------------------------------------------
// Phase-Logik
// -----------------------------------------------------------------------------
void ofApp::updatePhase(double t)
{
    Phase newPhase;

    if      (t < 100) newPhase = Phase::PhaseI_Ortung;
    else if (t < 200) newPhase = Phase::PhaseII_Wasserreaktion;
    else if (t < 300) newPhase = Phase::PhaseIII_StabilerPuls;
    else if (t < 400) newPhase = Phase::PhaseIV_Entkopplung;
    else if (t < 500) newPhase = Phase::PhaseV_Seeraum;
    else if (t < 600) newPhase = Phase::PhaseVI_Rueckbindung;
    else              newPhase = Phase::PhaseVII_Stop;

    if (newPhase != currentPhase)
    {
        currentPhase = newPhase;
        std::fill(impulseEnabled.begin(), impulseEnabled.end(), false);

        auto enableTops = [&](double min_m, double max_m)
        {
            for (int i = 0; i < impulseTable.size(); ++i)
            {
                if (impulseTable[i].type == ImpulseType::Tops &&
                    impulseTable[i].distance_m >= min_m &&
                    impulseTable[i].distance_m <= max_m)
                {
                    impulseEnabled[i] = true;
                }
            }
        };

        auto enableSubs = [&](bool left, bool right, std::vector<double> distances)
        {
            for (int i = 0; i < impulseTable.size(); ++i)
            {
                if (impulseTable[i].type == ImpulseType::Subs)
                {
                    bool matchSide = (left && impulseTable[i].side == Side::Left) ||
                                     (right && impulseTable[i].side == Side::Right);

                    double d = std::abs(impulseTable[i].distance_m);
                    bool matchDist = std::find(distances.begin(), distances.end(), d) != distances.end();

                    if (matchSide && matchDist)
                        impulseEnabled[i] = true;
                }
            }
        };

		subLeft.triggerTimes.clear();
		subRight.triggerTimes.clear();
		topLeft.triggerTimes.clear();
		topRight.triggerTimes.clear();

		subLeft.active = false;
		subRight.active = false;
		topLeft.active = false;
		topRight.active = false;


        switch(currentPhase)
        {
            case Phase::PhaseI_Ortung:
                enableTops(-5.0, 5.0);
                filterFactor = 0;
                break;

            case Phase::PhaseII_Wasserreaktion:
                enableTops(-5.0, 5.0);
                enableSubs(false, true, {15.0, 30.0});
                filterFactor = 0.2;
                break;

            case Phase::PhaseIII_StabilerPuls:
                enableTops(-5.0, 5.0);
                enableSubs(true, true, {15.0, 30.0});
                filterFactor = 0.4;
                break;

            case Phase::PhaseIV_Entkopplung:
                enableTops(-5.0, 5.0);
                enableSubs(true, true, {15.0, 30.0});
                filterFactor = 0.6;
                break;

            case Phase::PhaseV_Seeraum:
                enableSubs(true, true, {15.0, 30.0});
                filterFactor = 0.8;
                break;

            case Phase::PhaseVI_Rueckbindung:
                enableTops(-5.0, 5.0);
                enableSubs(true, true, {15.0, 30.0});
                filterFactor = 0.0;
                break;

            case Phase::PhaseVII_Stop:
                filterFactor = 0.0;
                std::cout << "Stop-Phase erreicht – alle Impulse deaktiviert." << std::endl;
                break;
        }

        int count = std::count(impulseEnabled.begin(), impulseEnabled.end(), true);
        ofLogNotice() << "Phase " << (int)currentPhase << " enabled impulses: " << count;
    }
}

// -----------------------------------------------------------------------------
// Simulation
// -----------------------------------------------------------------------------
void updateTriggerGroup(TriggerGroup& g, double rateHz, double elapsedTime)
{
	if(rateHz <= 0) return;

	double period = 1.0 / rateHz;

	if(!g.active)
	{
		g.active = true;
		g.rateHz = rateHz;
		g.period = period;
		g.triggerTimes.clear();

		double first = floor(elapsedTime / period) * period;
		g.triggerTimes.push_back(first);
	}

	while(elapsedTime >= g.triggerTimes.back() + period)
	{
		g.triggerTimes.push_back(g.triggerTimes.back() + period);
	}

	while(!g.triggerTimes.empty() &&
			elapsedTime - g.triggerTimes.front() > 6.0)
	{
		g.triggerTimes.erase(g.triggerTimes.begin());
	}
}

void ofApp::simulateImpulses(double time)
{
	const double minDist = WATER_DROP_M;
	const double maxDist = WATER_DROP_M * 16.0;

	// Temporäre Variablen für die Gruppenraten
	double subLeftRate  = 0;
	double subRightRate = 0;
	double topLeftRate  = 0;
	double topRightRate = 0;

	// Erst Parameter berechnen
	for(int i=0; i<impulseTable.size(); ++i)
	{
		auto &spec = impulseTable[i];
		auto &imp  = frameImpulses[i];

		if(!impulseEnabled[i])
		{
			imp.active = false;
			continue;
		}

		auto params = DamPhysics::computeImpulseParams(
			spec.side == Side::Right,
			spec.distance_m,
			minDist,
			maxDist,
			0.9,
			spec.type
		);

		imp.type      = spec.type;
		imp.side      = spec.side;
		imp.x_m       = spec.x_m;
		imp.pan       = params.pan;
		imp.amplitude = params.amp;
		imp.frequency = params.freqHz;
		imp.duration  = params.duration;
		imp.lpf       = params.lpf;
		imp.hpf       = params.hpf;
		imp.drive     = params.drive;
		imp.rateHz    = params.rateHz;
		imp.active    = true;

		// Gruppenrate merken, nur einmal pro Seite
		if(spec.type == ImpulseType::Subs)
		{
			if(spec.side == Side::Left)  subLeftRate  = std::max(subLeftRate, params.rateHz);
			else                          subRightRate = std::max(subRightRate, params.rateHz);
		}
		else
		{
			if(spec.side == Side::Left)  topLeftRate  = std::max(topLeftRate, params.rateHz);
			else                          topRightRate = std::max(topRightRate, params.rateHz);
		}
	}

	// Gruppenrate setzen **nur einmal pro Seite**
	subLeft.rateHz  = subLeftRate;
	subRight.rateHz = subRightRate;
	topLeft.rateHz  = topLeftRate;
	topRight.rateHz = topRightRate;

	// Gruppen triggern
	updateTriggerGroup(subLeft,  subLeft.rateHz, elapsedTime);
	updateTriggerGroup(subRight, subRight.rateHz, elapsedTime);
	updateTriggerGroup(topLeft,  topLeft.rateHz, elapsedTime);
	updateTriggerGroup(topRight, topRight.rateHz, elapsedTime);

	// TriggerTimes zuweisen
	for(int i=0; i<impulseTable.size(); ++i)
	{
		auto &spec = impulseTable[i];
		auto &imp  = frameImpulses[i];

		if(!imp.active) continue;

		if(spec.type == ImpulseType::Subs)
		{
			if(spec.side == Side::Left)  imp.triggerTimes = subLeft.triggerTimes;
			else                         imp.triggerTimes = subRight.triggerTimes;
		}
		else
		{
			if(spec.side == Side::Left)  imp.triggerTimes = topLeft.triggerTimes;
			else                         imp.triggerTimes = topRight.triggerTimes;
		}
	}
}

// -----------------------------------------------------------------------------
// Draw
// -----------------------------------------------------------------------------
void ofApp::draw()
{
    renderToFbo();
    fbo.draw(0,0);
    saveFrame();
    currentFrame++;
}

// -----------------------------------------------------------------------------
// Render
// -----------------------------------------------------------------------------
void ofApp::renderToFbo()
{
    const double c = 343.0;
    const double meterToPixel = 4.0;
    const double visual_scale = 1.0;

    fbo.begin();
    ofClear(0,0,0,0);
	// ofClear(255,255,255,255);

    ofPushMatrix();
    ofTranslate(ofGetWidth()/2, ofGetHeight()*0.25);

    // Wasserlinie
    ofPushStyle();
    ofSetColor(120);
    ofSetLineWidth(2);
    ofDrawLine(-1200,0,1200,0);
    ofPopStyle();

    for(int i=0;i<impulseTable.size();++i)
    {
        auto &spec = impulseTable[i];
        auto &imp  = frameImpulses[i];

        ofPushStyle();

        double speakerX = spec.x_m * meterToPixel;

        // reale Höhen
        double speakerY_m = (spec.type == ImpulseType::Tops ? 2.0 : 0.0);
        double mirrorSpeakerY_m = -speakerY_m;

        double speakerY = speakerY_m * meterToPixel;
        double mirrorSpeakerY = mirrorSpeakerY_m * meterToPixel;

        // Lautsprecher
        ofFill();
        ofSetColor(200);
        ofDrawCircle(speakerX, speakerY, 5);

        if(imp.active)
        {
            for(double t0 : imp.triggerTimes)
            {
                double dt = elapsedTime - t0;
                if(dt < 0) continue;

                double radius_m  = dt * c;
                double radius_px = radius_m * meterToPixel * visual_scale;

                bool isTop = (spec.type == ImpulseType::Tops);

                // Luftdämpfung
                double airAttenuation = computeAirAttenuation(radius_m, isTop);

                // geometrische Abschwächung
                float alpha = 255.0 / (1.0 + radius_m * 0.02);

                float alphaFinal = alpha * airAttenuation;

                float freqNorm = ofClamp((imp.frequency - 20.0) / (20000.0 - 20.0), 0.0, 1.0);
                int grey  = ofMap(freqNorm, 0.0, 1.0, 80, 220);

                ofNoFill();
                ofSetLineWidth(2);

                // Tops = Halbwelle nach unten
                if(spec.type == ImpulseType::Tops)
                {
                    ofSetColor(grey, alphaFinal);

                    int segments = 120;

                    for(int s=0; s<segments; s++)
                    {
                        double t1 = PI * s / segments;
                        double t2 = PI * (s+1) / segments;

                        double x1 = speakerX + radius_px * cos(t1);
                        double y1 = speakerY + radius_px * sin(t1);
                        double x2 = speakerX + radius_px * cos(t2);
                        double y2 = speakerY + radius_px * sin(t2);

                        ofDrawLine(x1,y1,x2,y2);
                    }
                }
                else
                {
                    // Subs = Vollkreis
                    ofSetColor(grey, alphaFinal);
                    ofDrawCircle(speakerX, speakerY, radius_px);
                }

                // Mikrofonprüfung
                for(auto &mic : microphones)
                {
                    double micX_m = mic.x_m;
                    double micY_m = mic.y_m;

                    double dx = micX_m - spec.x_m;
                    double dy = micY_m - speakerY_m;

                    double distDirect_m = sqrt(dx*dx + dy*dy);

                    double dxEcho = micX_m - spec.x_m;
                    double dyEcho = micY_m - (-speakerY_m);

                    double distEcho_m = sqrt(dxEcho*dxEcho + dyEcho*dyEcho);

                    double tolerance_m = 2.0;

                    if (radius_m >= distDirect_m - tolerance_m &&
                        radius_m <= distDirect_m + tolerance_m)
                    {
                        ofFill();
                        ofSetColor(255);
                        ofDrawCircle(micX_m * meterToPixel,
                                     micY_m * meterToPixel, 6);
                    }

                    if (radius_m >= distEcho_m - tolerance_m &&
                        radius_m <= distEcho_m + tolerance_m)
                    {
                        ofFill();
                        ofSetColor(180);
                        ofDrawCircle(micX_m * meterToPixel,
                                     micY_m * meterToPixel, 6);
                    }
                }

                // Spiegelwelle (Echo)
                ofNoFill();
                ofSetLineWidth(1);

                if(spec.type == ImpulseType::Tops)
                    ofSetColor(120, alphaFinal * 0.7);
                else
                    ofSetColor(100, alphaFinal * 0.7);

                ofDrawCircle(speakerX, mirrorSpeakerY, radius_px);
            }
        }

        ofPopStyle();
    }

    // Mikrofone
    ofPushStyle();
    ofFill();
    ofSetColor(220);

    for(auto &mic : microphones)
    {
        ofDrawCircle(mic.x_m * meterToPixel,
                     mic.y_m * meterToPixel, 3);
    }

    ofPopStyle();

	ofPopMatrix();

	// -----------------------
	// Numerische Anzeige pro Klangquelle (SUB L, TOP L, TOP R, SUB R)
	// -----------------------
	ofPushStyle();
	ofSetColor(200); // Textfarbe

	float blockBaseX = 200;                 // Start X über der Pegelanzeige
	float blockBaseY = ofGetHeight() - 300; // oberhalb der Pegel
	float lineHeight = 18.0f;               // Abstand zwischen Zeilen
	float blockSpacing = 300;               // Abstand zwischen Blöcken

	// Reihenfolge: SUB L, TOP L, TOP R, SUB R
	std::vector<std::pair<ImpulseType, Side>> layout = {
		{ImpulseType::Subs, Side::Left},
		{ImpulseType::Tops, Side::Left},
		{ImpulseType::Tops, Side::Right},
		{ImpulseType::Subs, Side::Right}
	};

	for(int b=0; b<layout.size(); ++b)
	{
		ImpulseType type = layout[b].first;
		Side side       = layout[b].second;

		float x = blockBaseX + b*blockSpacing;
		float y = blockBaseY;

		// Standard-Text für inaktive Impulse
		std::vector<std::string> lines = {
			(type==ImpulseType::Subs ? "SUB " : "TOP ") + std::string(side==Side::Left ? "L: --" : "R: --"),
			"pan: --",
			"amp: --",
			"freq: --",
			"dur: --",
			"lpf: --",
			"hpf: --",
			"drive: --",
			"rate: --"
		};

		// Suche den ersten aktiven Impuls für diesen Typ/Side
		for(int i=0; i<frameImpulses.size(); ++i)
		{
			auto &imp = frameImpulses[i];
			if(!imp.active) continue;
			if(imp.type != type || imp.side != side) continue;

			std::string prefix = (type==ImpulseType::Tops ? "TOP " : "SUB ");
			prefix += (side==Side::Left ? "L: " : "R: ");

			lines = {
				prefix + "--", // Kopfzeile ohne Werte
				"pan: "   + ofToString(imp.pan, 2),
				"amp: "   + ofToString(imp.amplitude, 3),
				"freq: "  + ofToString(imp.frequency, 1) + " Hz",
				"dur: "   + ofToString(imp.duration, 3) + " s",
				"lpf: "   + ofToString(imp.lpf, 1) + " Hz",
				"hpf: "   + ofToString(imp.hpf, 1) + " Hz",
				"drive: " + ofToString(imp.drive, 2),
				"rate: "  + ofToString(imp.rateHz, 2) + " Hz"
			};

			break; // nur der erste aktive Impuls pro Block
		}

		// Zeichne alle Zeilen für diesen Block
		for(const auto &line : lines)
		{
			font.drawString(line, x, y);
			y += lineHeight;
		}
	}

	ofPopStyle();

	// -----------------------
	// Pegelanzeige mit Glättung, stärkerem Ausschlag und Grautönen
	// -----------------------
	ofPushStyle();

	float baseX = 200;                 // Startpunkt links (hinter Beschriftung)
	float baseY = ofGetHeight() - 50; 
	float barHeight = 20.0f;           // Höhe pro Kanal
	float scaleFactor = 12000.0f;      // viel stärkere horizontale Ausschläge
	float smoothing = 0.1f;            // Glättungsfaktor (0-1)

	// Beschriftung links zeichnen
	ofSetColor(200);
	font.drawString("Direktschall", baseX-180, baseY - barHeight*0 + barHeight*0.75);
	font.drawString("Mauer-Echo",   baseX-180, baseY - barHeight*1 + barHeight*0.75);
	font.drawString("Seeraum-Echo", baseX-180, baseY - barHeight*2 + barHeight*0.75);

	// Summierte Amplituden berechnen und glätten
	static std::vector<float> smoothedDirect;
	static std::vector<float> smoothedWall;
	static std::vector<float> smoothedSea;

	if(smoothedDirect.size() != impulseTable.size())
	{
		smoothedDirect.assign(impulseTable.size(), 0.0f);
		smoothedWall.assign(impulseTable.size(), 0.0f);
		smoothedSea.assign(impulseTable.size(), 0.0f);
	}

	for(int i=0; i<impulseTable.size(); ++i)
	{
		auto &spec = impulseTable[i];
		auto &imp  = frameImpulses[i];

		if(!imp.active) continue;

		double sumDirect = 0;
		double sumWall   = 0;
		double sumSea    = 0;

		for(auto &mic : microphones)
		{
			double dx = mic.x_m - spec.x_m;
			double dyDirect = mic.y_m - (spec.type==ImpulseType::Tops ? 2.0 : 0.0);
			double dyWall   = mic.y_m - (spec.type==ImpulseType::Tops ? -2.0 : 0.0);
			double dySea    = mic.y_m - (spec.type==ImpulseType::Tops ? -52.0 : 50.0);

			double distDirect = sqrt(dx*dx + dyDirect*dyDirect);
			double distWall   = sqrt(dx*dx + dyWall*dyWall);
			double distSea    = sqrt(dx*dx + dySea*dySea);

			for(double t0 : imp.triggerTimes)
			{
				double dt = elapsedTime - t0;
				if(dt < 0) continue;

				double decay = exp(-dt*2.0);

				if(fabs(dt*343.0 - distDirect) < 2.0)
					sumDirect += imp.amplitude * computeAirAttenuation(distDirect, spec.type==ImpulseType::Tops) * decay;
				if(fabs(dt*343.0 - distWall) < 2.0)
					sumWall += imp.amplitude * computeAirAttenuation(distWall, spec.type==ImpulseType::Tops) * decay;
				if(fabs(dt*343.0 - distSea) < 2.0)
					sumSea += imp.amplitude * computeAirAttenuation(distSea, spec.type==ImpulseType::Tops) * decay;
			}
		}

		// Glätten
		smoothedDirect[i] = smoothedDirect[i]*(1.0f-smoothing) + sumDirect*smoothing;
		smoothedWall[i]   = smoothedWall[i]*(1.0f-smoothing)   + sumWall*smoothing;
		smoothedSea[i]    = smoothedSea[i]*(1.0f-smoothing)    + sumSea*smoothing;

		// Y-Position der Balken (übereinander)
		float yDirect = baseY - barHeight*0;
		float yWall   = baseY - barHeight*1;
		float ySea    = baseY - barHeight*2;

		// Balken zeichnen hinter Text
		float scaledDirect = pow(smoothedDirect[i] * 100.0f, 2) * scaleFactor;
		float scaledWall   = pow(smoothedWall[i]   * 100.0f, 2) * scaleFactor;
		float scaledSea    = pow(smoothedSea[i]    * 100.0f, 2) * scaleFactor;

		// Balken zeichnen
		ofSetColor(180); // Direktschall
		ofDrawRectangle(baseX, yDirect, scaledDirect, barHeight);

		ofSetColor(130); // Mauer-Echo
		ofDrawRectangle(baseX, yWall, scaledWall, barHeight);

		ofSetColor(80);  // Seeraum-Echo
		ofDrawRectangle(baseX, ySea, scaledSea, barHeight);
	}

	ofPopStyle();

    // Phase
    ofPushStyle();
    ofSetColor(200);
    font.drawString("Phase: " + ofToString((int)currentPhase), 30,30);
    ofPopStyle();

    fbo.end();
}

// -----------------------------------------------------------------------------
// PNG Export
// -----------------------------------------------------------------------------
void ofApp::saveFrame()
{
    // ofPixels pixels;
    // fbo.readToPixels(pixels);

    // ofSaveImage(pixels, "frames/frame_" + ofToString(currentFrame, 5, '0') + ".png");
}
