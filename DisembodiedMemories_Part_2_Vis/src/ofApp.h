#pragma once
#include "ofMain.h"
#include <vector>
#include <cmath>

#define TOTAL_DURATION 600.0
#define FPS 30.0

// -----------------------------------------------------------------------------
// Structural System
// -----------------------------------------------------------------------------

constexpr double WATER_DROP_M = 30.0;

constexpr double DIST_FACTORS_TOPS[] = { 1, 2, 4, 8, 16 };
constexpr double DIST_FACTORS_SUBS[] = { 2, 4, 5.33, 8.9, 16 };

// Frequenzen der Systeme (vereinfachtes Modell)
const double FREQ_SUB = 80.0;    // Hz
const double FREQ_TOP = 3000.0;  // Hz

// Luftabsorptionskoeffizienten (ca. Werte bei 20°C)
const double ABSORB_SUB = 0.000045;  // ~0.005 dB/m
const double ABSORB_TOP = 0.0013;    // ~0.15 dB/m

// -----------------------------------------------------------------------------
// Phase System
// -----------------------------------------------------------------------------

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

enum class ImpulseType
{
    Tops,
    Subs
};

enum class Side
{
    Left,
    Right
};

// -----------------------------------------------------------------------------
// Impulse Specification (static layout)
// -----------------------------------------------------------------------------

struct ImpulseSpec
{
    ImpulseType type;
	Side side;
    double x_m;
	double distance_m;
};

struct TriggerGroup
{
    double rateHz = 0.0;
    double period = 0.0;
    std::vector<double> triggerTimes;
    bool active = false;
};

TriggerGroup subLeft;
TriggerGroup subRight;
TriggerGroup topLeft;
TriggerGroup topRight;

// -----------------------------------------------------------------------------
// Dam physics helper functions for visualization/audio
// -----------------------------------------------------------------------------

namespace DamPhysics
{
    // normalize distance into 0..1
    inline double computeDNorm(double distance_m, double minDist, double maxDist)
    {
        return ofClamp((distance_m - minDist) / (maxDist - minDist), 0.0, 1.0);
    }

    // parameters describing each impulse
    struct ImpulseParams
    {
        double pan;      // 0..1
        double amp;      // 0..1
        double freqHz;   // Hz
        double duration; // sec
        double lpf;      // Hz
        double hpf;      // Hz
        double drive;    // Gain
        double rateHz;   // Trigger-Rate (Hz)
    };

    // compute all impulse parameters from type, distance and side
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

        double side = isRight ? +1.0 : -1.0;
        p.pan = ofClamp(0.5 + side * dNorm * maxPanWidth, 0.0, 1.0);

        if (type == ImpulseType::Tops)
        {
            p.amp = ofLerp(0.020, 0.008, dNorm);
            p.freqHz = ofLerp(4000.0, 1500.0, dNorm);
            p.duration = ofLerp(0.020, 0.050, dNorm);
            p.lpf = ofLerp(5000.0, 2000.0, dNorm);
            p.hpf = ofLerp(300.0, 150.0, dNorm);
            p.drive = 1.5 + dNorm * 2.0;
            p.rateHz = ofLerp(4.0, 0.4, dNorm);
        }
        else // Subs
        {
            p.amp = ofLerp(0.030, 0.015, dNorm);
            p.freqHz = ofLerp(120.0, 50.0, dNorm);
            p.duration = ofLerp(0.080, 0.180, dNorm);
            p.lpf = ofLerp(140.0, 60.0, dNorm);
            p.hpf = ofLerp(35.0, 18.0, dNorm);
            p.drive = 0.8;
            p.rateHz = ofLerp(1.2, 0.15, dNorm);
        }

        return p;
    }
}

void generateImpulseTable(std::vector<ImpulseSpec>& table);

// -----------------------------------------------------------------------------
// Per-Frame Visual Impulse State
// -----------------------------------------------------------------------------

struct VisualImpulse
{
    bool active = false;
    ImpulseType type = ImpulseType::Subs;
    double x_m = 0.0;        // horizontale Position
    Side side = Side::Left;

    // Audio/Visual Parameter
    double pan = 0.0;
    double amplitude = 0.0;
    double frequency = 0.0;
    double duration = 0.0;
    double lpf = 0.0;
    double hpf = 0.0;
    double drive = 0.0;
    double rateHz = 0.0;

    // Trigger-Zeiten
    std::vector<double> triggerTimes;

    // Wann der Impuls aktiv wurde
    double startTime = -1.0;
};

struct Mic
{
    double x_m;
    double y_m;
};

// -----------------------------------------------------------------------------
// Application
// -----------------------------------------------------------------------------

class ofApp : public ofBaseApp
{
public:
    void setup();
    void update();
    void draw();
    void updatePhase(double elapsedSeconds);

private:

    // deterministic timeline
    int currentFrame = 0;
    double elapsedTime = 0.0;

    Phase currentPhase = Phase::PhaseVII_Stop;
    double filterFactor = 0.0;

    // impulse system
    std::vector<ImpulseSpec> impulseTable;
    std::vector<bool> impulseEnabled;
    std::vector<VisualImpulse> frameImpulses;
	std::vector<Mic> microphones;

    // rendering
    ofVboMesh radialMesh;
    ofFbo fbo;
    ofTrueTypeFont font;

    void simulateImpulses(double time);
    void renderToFbo();
    void saveFrame();
};
