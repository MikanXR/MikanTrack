#pragma once

#include <algorithm>

#include "TrackingTypes.h"

// Watches the body solver's forearm reach over a run of fused frames. An elbow
// ray out of the forearm's reach for k_minRunMs on either arm raises a
// warning, which stays for k_holdMs after the last such frame so a lift that
// has ended can still be read. It runs on the frames' own timestamps, so a
// replay reads as live does, and it starts over when they jump.
class ForearmReachWatch
{
public:
	// A shortfall under this is the elbow landmark's own noise
	static constexpr float k_minShortfallMeters= 0.015f;
	// A ray further out than this share of the forearm is a landmark the model
	// placed off the arm, not a length to correct
	static constexpr float k_maxShortfallFraction= 0.5f;
	static constexpr double k_minRunMs= 300.0;
	static constexpr double k_holdMs= 5000.0;
	static constexpr double k_maxGapMs= 1000.0;

	// The forearm length the landmarks need, meters, while the warning stands,
	// and zero otherwise: the length in use plus the largest shortfall of the
	// runs behind the warning
	float update(const TrackingFrameResult& fused, float forearmLengthMeters)
	{
		const double nowMs= fused.timestampMs;
		if (m_lastTimestampMs < 0.0 || nowMs < m_lastTimestampMs || nowMs - m_lastTimestampMs > k_maxGapMs)
			*this= ForearmReachWatch();
		m_lastTimestampMs= nowMs;

		bool bRunning= false;
		for (int sideIndex= 0; sideIndex < 2; ++sideIndex)
		{
			const float shortfall= fused.armSolve[sideIndex].forearmReachShortfallMeters;
			if (shortfall <= k_minShortfallMeters || shortfall > forearmLengthMeters * k_maxShortfallFraction)
			{
				m_runStartMs[sideIndex]= -1.0;
				continue;
			}

			bRunning= true;
			if (m_runStartMs[sideIndex] < 0.0)
				m_runStartMs[sideIndex]= nowMs;
			m_peakShortfallMeters= std::max(m_peakShortfallMeters, shortfall);
			if (nowMs - m_runStartMs[sideIndex] >= k_minRunMs)
				m_warnUntilMs= nowMs + k_holdMs;
		}

		const bool bWarning= nowMs <= m_warnUntilMs;
		if (!bWarning && !bRunning)
			m_peakShortfallMeters= 0.f;
		return bWarning ? forearmLengthMeters + m_peakShortfallMeters : 0.f;
	}

private:
	double m_lastTimestampMs= -1.0;
	double m_runStartMs[2]= {-1.0, -1.0};
	double m_warnUntilMs= -1.0;
	float m_peakShortfallMeters= 0.f;
};
