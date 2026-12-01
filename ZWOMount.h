#ifndef __ZWOMount__
#define __ZWOMount__
#pragma once

#include "OnStep.h"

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
	int getMeridianConfig(int &nTrackPastDeg, int &nSlewPastDeg) override;
	int setMeridianConfig(int nTrackPastDeg, int nSlewPastDeg) override;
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
	// ZWO is USB serial, not WiFi: no need for the inter-command wait on guide moves.
	bool useFastMotionCommands() const override { return true; }
	// USB serial, and every query waits for its reply anyway: no extra gap. TheSkyX polls
	// back-to-back, and a 100 ms gap per query held the mutex and delayed guide-move stops.
	int interCommandWaitMs() const override { return 0; }

private:
	// Persistent parked flag — not reset by getStatus() which never sees 'P' in :GU# on ZWO.
	// Set true by finalizepark(), false by gotoPark() and unPark().
	// getAtPark() falls back to this when :Gps# returns empty.
	bool m_bZWOParked = false;

	// :GTa# (meridian flags + limit) only changes through setMeridianConfig(), but
	// TheSkyX polls it twice per cycle via getLimits()/getflipHourAngle(). Cache it.
	// Cleared on Connect() and setMeridianConfig().
	bool        m_bMeridianRespCached = false;
	std::string m_sMeridianResp;
	int         getMeridianResponse(std::string &sResp, bool bForceRefresh);
};

#endif // __ZWOMount__
