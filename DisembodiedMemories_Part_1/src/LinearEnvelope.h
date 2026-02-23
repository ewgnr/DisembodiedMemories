#pragma once

#include <vector>
#include <utility>

class LinearEnvelope 
{
public:
	LinearEnvelope()
		: currentTime(0.0)
		, startValue(0.0), active(false)
		, currentSegment(0) { }

    void set(const std::vector<std::pair<double, double>>& segments) 
    {
        this->segments = segments;
        currentTime = 0.0;
        currentSegment = 0;
        startValue = 0.0;
        active = !segments.empty();
    }

    void reset() 
    {
        currentTime = 0.0;
        currentSegment = 0;
        if (!segments.empty()) startValue = segments[0].second;
        active = !segments.empty();
    }

	double play(double dt)
	{
		if (!active || segments.empty())
			return segments.empty() ? 0.0 : segments.back().second;

		double value = startValue;

		while (dt > 0.0 && active)
		{
			auto [segDuration, segTarget] = segments[currentSegment];

			// instant segment
			if (segDuration <= 0.0)
			{
				startValue = segTarget;
				currentTime = 0.0;
				currentSegment++;
				if (currentSegment >= segments.size())
					active = false;
				continue;
			}

			double remaining = segDuration - currentTime;
			double step = std::min(dt, remaining);

			currentTime += step;
			dt -= step;

			double t = currentTime / segDuration;
			value = startValue + (segTarget - startValue) * t;

			if (currentTime >= segDuration)
			{
				currentTime = 0.0;
				startValue = segTarget;
				currentSegment++;
				if (currentSegment >= segments.size())
					active = false;
			}
		}
		return value;
	}


    bool isActive() const { return active; }

private:
    std::vector<std::pair<double, double>> segments;
    double currentTime;
    double startValue;
    size_t currentSegment;
    bool active;
};
