#ifndef __ZWOMount__
#define __ZWOMount__
#pragma once

#include "OnStep.h"

// Ranges from ZWO protocol v2.1 (docs/zwo-protocol/).
#define ZWO_HEIGHT_UPPER_MIN	60
#define ZWO_HEIGHT_UPPER_MAX	90
#define ZWO_HEIGHT_LOWER_MIN	0
#define ZWO_HEIGHT_LOWER_MAX	30
#define ZWO_MERIDIAN_LIMIT_MIN	-15
#define ZWO_MERIDIAN_LIMIT_MAX	15
#define ZWO_BUZZER_OFF			0
#define ZWO_BUZZER_HIGH			2

class ZWOMount : public OnStep
{
public:
public:
	int Connect(std::string sPort) override;
	int getLimits(double &dHoursEast, double &dHoursWest) override;
	int getflipHourAngle(double &dHourAngle) override;
	int isAligned(bool &bAligned) override;
	int gotoPark() override;
	int isParkingComplete(bool &bComplete) override;
	int unPark() override;
	int isUnparkDone(bool &bComplete) override;
	int getDeviceName(std::string &sName) override;
	int getAtPark(bool &bParked) override;
	int isTrackingOn(bool &bTrackOn) override;
	int gotoParkPos(double dAlt, double dAz) override;
	int finalizepark() override;
	int setCurentPosAsPark() override;
	int getHeightLimits(bool &bEnabled, int &nUpperDeg, int &nLowerDeg) override;
	int setHeightLimits(bool bEnable, int nUpperDeg, int nLowerDeg) override;
	int getMeridianConfig(bool &bFlip, bool &bTrack, int &nLimitDeg) override;
	int setMeridianConfig(bool bFlip, bool bTrack, int nLimitDeg) override;
	int getRaAndDec(double &dRa, double &dDec) override;
	int clearAlignmentData() override;
	int getBuzzerVolume(int &nVolume) override;
	int setBuzzerVolume(int nVolume) override;
	int getGuideRate(double &dRate) override;
	int setGuideRate(double dRate) override;
	int homeMount() override;
	int isHomingDone(bool &bIsHomed) override;
	int getRateName(int nZeroBasedIndex, std::string &sOut) override;
	// Rates 0-9 are :R0#..:R9#; one extra index selects firmware pulse guiding (:Mg).
	int getNbSlewRates() override;
	int pulseGuideRateIndex() const override { return PLUGIN_NB_SLEW_SPEEDS; }
	int startSlewTo(double dRa, double dDec) override;

	bool supportsDriverSlewsToParkPosition() const override { return false; }
	bool supportsFindHome() const override { return true; }
	bool supportsMotorStatus() const override { return true; }
	bool isZWOVariant() const override { return true; }
	// USB serial: no inter-command gap needed.
	bool useFastMotionCommands() const override { return true; }
	int interCommandWaitMs() const override { return 0; }

private:
	// Persistent parked flag — not reset by getStatus() which never sees 'P' in :GU# on ZWO.
	// Set true by finalizepark(), false by gotoPark() and unPark().
	// getAtPark() falls back to this when :Gps# returns empty.
	bool m_bZWOParked = false;

	// :GTa# cache: only changes via setMeridianConfig(), but TSX polls it constantly.
	bool        m_bMeridianRespCached = false;
	std::string m_sMeridianResp;
	int         getMeridianResponse(std::string &sResp, bool bForceRefresh);
	static bool parseMeridianResponse(const std::string &sResp, bool &bFlip, bool &bTrack, int &nLimitDeg);
	static bool parseHeightLimit(const std::string &sResp, int nMin, int nMax, int &nDeg);
	int         sendSetCommand(const std::string &sCmd);

	// Last :GAT# error ("e8" etc.), so a firmware tracking stop is logged once, not on every poll.
	std::string m_sLastTrackingError;
};

#endif // __ZWOMount__
