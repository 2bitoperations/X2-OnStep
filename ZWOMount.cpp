#include "ZWOMount.h"
#include <cctype>
#include <cstdio>
#include <cstdlib>

int ZWOMount::Connect(std::string sPort)
{
	std::string sResp;
	int nErr = PLUGIN_OK;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. port=" << sPort << std::endl;
		m_sLogFile.flush();
	}

	m_sPort.assign(sPort);
	m_bIsConnected = false;
	m_bMeridianRespCached = false;

	if(openSerialPort())
		return ERR_COMMNOLINK;

	{
		double dLongitude = m_pTsx->longitude();
		double dLatitude = m_pTsx->latitude();
		double dTimeZone = m_pTsx->timeZone();

		int yy, mm, dd, h, min, dst;
		double sec;
		m_pTsx->localDateTime(yy, mm, dd, h, min, sec, dst);

		if(dst)
			dTimeZone += 1.0;
		double dTzForMount = -dTimeZone;
		char cTzSign = dTzForMount >= 0 ? '+' : '-';
		int nTzHH = (int)std::fabs(dTzForMount);
		int nTzMM = (int)((std::fabs(dTzForMount) - nTzHH) * 60.0);

		std::string sLat, sLong;
		convertDecDegToDDMMSS(dLatitude, sLat);
		convertDecDegToDDMMSS(dLongitude, sLong);

		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] sLong : " << sLong << std::endl;
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] sLat  : " << sLat << std::endl;
			m_sLogFile.flush();
		}

		// ZWO compound command: :SMGEsDD*MM:SS&sDDD*MM:SS#
		// Longitude needs 3-digit degrees (DDD), pad if needed
		std::string sLongPadded = sLong;
		char cLongSign = sLongPadded[0];
		std::string sLongBody = sLongPadded.substr(1);
		size_t nStarPos = sLongBody.find('*');
		if(nStarPos != std::string::npos && nStarPos < 3) {
			sLongBody = std::string(3 - nStarPos, '0') + sLongBody;
		}
		sLongPadded = cLongSign + sLongBody;

		std::stringstream ssGeoCmd;
		ssGeoCmd << ":SMGE" << sLat << "&" << sLongPadded << "#";
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] SMGE cmd : " << ssGeoCmd.str() << std::endl;
			m_sLogFile.flush();
		}
		nErr = sendCommand(ssGeoCmd.str(), sResp, MAX_TIMEOUT, SHORT_RESPONSE, 1);
		if(nErr == COMMAND_TIMEOUT)
			nErr = PLUGIN_OK;
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] SMGE response : '" << sResp << "' (nErr=" << nErr << ")" << std::endl;
			m_sLogFile.flush();
		}
		if(nErr) {
			if(m_nDebugLevel >= 1) {
				m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] SMGE error " << nErr << std::endl;
				m_sLogFile.flush();
			}
			closeSerialPort();
			return nErr;
		}

		yy = yy - (int(yy / 1000) * 1000);
		int nSec = (int)sec;

		// ZWO compound command: :SMTIMM/DD/YY&HH:MM:SS&sHH:MM#
		std::stringstream ssCmd;
		ssCmd << ":SMTI"
			<< std::setfill('0') << std::setw(2) << mm << "/"
			<< std::setfill('0') << std::setw(2) << dd << "/"
			<< std::setfill('0') << std::setw(2) << yy << "&"
			<< std::setfill('0') << std::setw(2) << h << ":"
			<< std::setfill('0') << std::setw(2) << min << ":"
			<< std::setfill('0') << std::setw(2) << nSec << "&"
			<< cTzSign
			<< std::setfill('0') << std::setw(2) << nTzHH << ":"
			<< std::setfill('0') << std::setw(2) << nTzMM << "#";

		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] SMTI cmd : " << ssCmd.str() << std::endl;
			m_sLogFile.flush();
		}

		nErr = sendCommand(ssCmd.str(), sResp, MAX_TIMEOUT, SHORT_RESPONSE, 1);
		if(nErr == COMMAND_TIMEOUT)
			nErr = PLUGIN_OK;
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] SMTI response : '" << sResp << "' (nErr=" << nErr << ")" << std::endl;
			m_sLogFile.flush();
		}

		if(nErr) {
			if(m_nDebugLevel >= 1) {
				m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] SMTI error " << nErr << std::endl;
				m_sLogFile.flush();
			}
			closeSerialPort();
			return nErr;
		}
	}

	// Query current homing state without moving the mount.
	nErr = isHomingDone(m_bIsAtHome);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] isHomingDone error : " << nErr << std::endl;
			m_sLogFile.flush();
		}
		closeSerialPort();
		return nErr;
	}
	if(m_bIsAtHome && !m_bHasBeenHomed) {
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bHasBeenHomed: No -> Yes (at home at connect)" << std::endl;
			m_sLogFile.flush();
		}
		m_bHasBeenHomed = true;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bIsAtHome=" << (m_bIsAtHome?"Yes":"No") << " m_bHasBeenHomed=" << (m_bHasBeenHomed?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}

	setSlewRate(m_nGoToSlewRate);

	// Read guide rate from mount so m_dZWOGuideRate reflects actual hardware state.
	double dGuideRate;
	if(getGuideRate(dGuideRate) != PLUGIN_OK) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] getGuideRate failed, keeping default" << std::endl;
			m_sLogFile.flush();
		}
	}

	// Initialize m_bIsParked from :Gps# — ZWO firmware does not set the P flag in
	// :GU#, so getStatus() (called inside isHomingDone above) leaves m_bIsParked
	// incorrect. getAtPark() queries :Gps# and syncs m_bIsParked as a side-effect.
	{ bool bDummy; getAtPark(bDummy); }

	// NOTE: This function deliberately does not call OnStep::Connect() because the
	// base would call setSiteData() (separate :Sg/:St/:SG commands), which ZWO
	// firmware does not support. ZWO requires the compound SMGE+SMTI commands sent
	// above instead. If OnStep::Connect() gains new init in the future, replicate
	// the relevant parts here.

	return nErr;
}

int ZWOMount::getDeviceName(std::string &sName)
{
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}
	int nErr = sendCommand(":GVP#", sName);
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] sName='" << sName << "' nErr=" << nErr << std::endl;
		m_sLogFile.flush();
	}
	return nErr;
}

int ZWOMount::getAtPark(bool &bParked)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	bParked = false;

	// ZWO uses :Gps# for park status, not the P/p flag in :GU#
	// :Gps# returns: 0=not parked, 1=park in progress, 2=park completed, 3=park error
	nErr = sendCommand(":Gps#", sResp);
	if(nErr || sResp.empty()) {
		// :Gps# unreliable on this firmware — fall back to m_bZWOParked which is
		// set by finalizepark() and cleared by gotoPark()/unPark().
		bParked = m_bZWOParked;
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Gps# failed (nErr=" << nErr << "), fallback bParked=" << (bParked?"Yes":"No") << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}

	bParked = (sResp[0] == '2');
	m_bIsParked = bParked;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Gps# response='" << sResp << "' bParked=" << (bParked?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}

	return PLUGIN_OK;
}

int ZWOMount::isTrackingOn(bool &bTrackOn)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	bTrackOn = false;

	// ZWO uses :GAT# for tracking status rather than the 'n' flag in :GU#.
	// Spec v2.1: "0#" = off, "1#" = on, "e<code>#" = tracking stopped abnormally
	// (e.g. e8 = passed the meridian limit, e5 = below the horizon).
	nErr = sendCommand(":GAT#", sResp);
	if(nErr || sResp.empty()) {
		// Fall back to cached state from last :GU# parse
		bTrackOn = m_bIsTracking;
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GAT# failed (nErr=" << nErr << "), fallback bTrackOn=" << (bTrackOn?"Yes":"No") << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}

	bTrackOn = (sResp[0] == '1');
	if(sResp[0] == 'e' && sResp != m_sLastTrackingError) {
		// Log once per distinct error; TSX polls this several times a second.
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] tracking stopped by firmware, :GAT# error " << sResp.substr(1) << (sResp == "e8" ? " (meridian limit)" : "") << std::endl;
			m_sLogFile.flush();
		}
	}
	m_sLastTrackingError = (sResp[0] == 'e') ? sResp : std::string();

	if(m_nDebugLevel >= 2) {
		if(m_bIsTracking != bTrackOn)
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bIsTracking: " << (m_bIsTracking?"Yes":"No") << " -> " << (bTrackOn?"Yes":"No") << std::endl;
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GAT# response='" << sResp << "' bTrackOn=" << (bTrackOn?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}
	m_bIsTracking = bTrackOn;

	return PLUGIN_OK;
}

int ZWOMount::getMeridianResponse(std::string &sResp, bool bForceRefresh)
{
	int nErr = PLUGIN_OK;

	if(m_bMeridianRespCached && !bForceRefresh) {
		sResp = m_sMeridianResp;
		// TSX polls the limits several times a second: cached hits only at level 3.
		if(m_nDebugLevel >= 3) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] sResp='" << sResp << "' (cached)" << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. bForceRefresh=" << (bForceRefresh?"Yes":"No") << " m_bMeridianRespCached=" << (m_bMeridianRespCached?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}

	nErr = sendCommand(":GTa#", sResp);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GTa# error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}

	bool bFlip, bTrack;
	int nLimitDeg;
	if(!parseMeridianResponse(sResp, bFlip, bTrack, nLimitDeg)) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GTa# bad response '" << sResp << "'" << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_BAD_CMD_RESPONSE;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_sMeridianResp: '" << m_sMeridianResp << "' -> '" << sResp << "'" << std::endl;
		m_sLogFile.flush();
	}
	m_sMeridianResp = sResp;
	m_bMeridianRespCached = true;
	return PLUGIN_OK;
}

// :GTa# response "nnsnn": digit 1 = flip at limit, digit 2 = keep tracking past the meridian,
// "snn" = signed limit in degrees past the meridian (spec v2.1: 0..15; negative = before it).
bool ZWOMount::parseMeridianResponse(const std::string &sResp, bool &bFlip, bool &bTrack, int &nLimitDeg)
{
	if(sResp.size() != 5)
		return false;
	if((sResp[0] != '0' && sResp[0] != '1') || (sResp[1] != '0' && sResp[1] != '1'))
		return false;
	if((sResp[2] != '+' && sResp[2] != '-') || !isdigit((unsigned char)sResp[3]) || !isdigit((unsigned char)sResp[4]))
		return false;
	bFlip = (sResp[0] == '1');
	bTrack = (sResp[1] == '1');
	nLimitDeg = (sResp[3] - '0') * 10 + (sResp[4] - '0');
	if(sResp[2] == '-')
		nLimitDeg = -nLimitDeg;
	return true;
}

int ZWOMount::getLimits(double &dHoursEast, double &dHoursWest)
{
	int nErr = PLUGIN_OK;
	std::string sResp;
	bool bFlip, bTrack;
	int nLimitDeg = 0;

	if(m_nDebugLevel >= 3) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called."<< std::endl;
		m_sLogFile.flush();
	}

	dHoursEast = 6.0;
	dHoursWest = 6.0;

	nErr = getMeridianResponse(sResp, false);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GTa# error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}

	if(parseMeridianResponse(sResp, bFlip, bTrack, nLimitDeg)) {
		// Signed: negative = the mount stops before the meridian.
		dHoursEast = nLimitDeg / 15.0;
		dHoursWest = nLimitDeg / 15.0;
	}

	if(m_nDebugLevel >= 3) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] dHoursEast  : " << std::fixed << std::setprecision(8) << dHoursEast << std::endl;
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] dHoursWest  : " << std::fixed << std::setprecision(8) << dHoursWest << std::endl;
		m_sLogFile.flush();
	}

	return PLUGIN_OK;
}

int ZWOMount::gotoPark()
{
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}
	invalidateSlewRateCache(__func__); // firmware may change the move speed during this operation
	cancelDeferredPulses(__func__);

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bIsParking: " << (m_bIsParking?"Yes":"No") << " -> Yes" << std::endl;
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bIsParked: " << (m_bIsParked?"Yes":"No") << " -> No" << std::endl;
		m_sLogFile.flush();
	}
	m_bIsParking = true;
	m_bIsParked = false;
	m_bZWOParked = false;

	// TSX has already slewed the mount to the park position.
	// Register the current position as custom park 1, then execute the park.
	// :Sp01# requires homing to have been done (error 5 = PARK_NOT_GO_HOME).
	// :hP# has no response — fire-and-forget (spec §Park command).
	sendCommand(":Sp01#", sResp);
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Sp01# response='" << sResp << "'" << std::endl;
		m_sLogFile.flush();
	}
	sendCommand(":hP#", sResp, 0);

	return PLUGIN_OK;
}

int ZWOMount::isParkingComplete(bool &bComplete)
{
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	// ZWO :Gps# is unreliable on this firmware (always returns empty).
	// TSX has already slewed the mount to the park position before calling startPark;
	// :Sp01# + :hP# in gotoPark() complete essentially instantly since the mount is
	// already there. Declare success immediately so TSX advances to endPark.
	bComplete = true;
	m_bIsParking = false;
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] bComplete=Yes (ZWO: already at park position)" << std::endl;
		m_sLogFile.flush();
	}
	return PLUGIN_OK;
}
int ZWOMount::unPark()
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(!m_bIsConnected)
		return ERR_COMMNOLINK;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}
	invalidateSlewRateCache(__func__); // firmware may change the move speed during this operation
	cancelDeferredPulses(__func__);

	m_bZWOParked = false;

	// ZWO-specific unpark — :Spu# sends no response, fire-and-forget like :hP#
	nErr = sendCommand(":Spu#", sResp, 0);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Spu# ERROR : " << nErr << " , sResp : " << sResp << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Spu# success" << std::endl;
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bIsParked: " << (m_bIsParked?"Yes":"No") << " -> No" << std::endl;
		m_sLogFile.flush();
	}
	m_bIsParked = false;
	setTrackingRates(true, true, 0.0, 0.0);
	return PLUGIN_OK;
}

int ZWOMount::isUnparkDone(bool &bComplete)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(!m_bIsConnected)
		return ERR_COMMNOLINK;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	// ZWO doesn't have an unparking state, it's instantaneous.
	// But we can check if it's still parked just in case.
	nErr = sendCommand(":Gps#", sResp);
	if(nErr) {
		// Fallback if Gps fails
		nErr = getStatus();
		bComplete = !m_bIsParked;
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Gps# failed, fallback bComplete=" << (bComplete?"Yes":"No") << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}

	if (sResp.length() >= 1) {
		int parkStatus = sResp[0] - '0';
		if (parkStatus == 2) {
			// Still parked
			bComplete = false;
			if(m_nDebugLevel >= 2) {
				m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] bComplete=No (still parked per :Gps#)" << std::endl;
				m_sLogFile.flush();
			}
			return PLUGIN_OK;
		}
	}

	bComplete = true;
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] bComplete=Yes" << std::endl;
		m_sLogFile.flush();
	}
	return PLUGIN_OK;
}

int ZWOMount::homeMount()
{
	std::string sResp;
	int nErr = PLUGIN_OK;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. m_bIsAtHome=" << (m_bIsAtHome?"Yes":"No") << " m_bHasBeenHomed=" << (m_bHasBeenHomed?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}
	invalidateSlewRateCache(__func__); // firmware may change the move speed during this operation
	cancelDeferredPulses(__func__);

	// The ZWO firmware sets the H flag in :GU# at power-up even before a physical
	// homing sweep, so m_bIsAtHome cannot be used to skip sending :hC#.
	// Always send the homing command when explicitly requested.
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bHasBeenHomed: " << (m_bHasBeenHomed?"Yes":"No") << " -> No" << std::endl;
		m_sLogFile.flush();
	}
	m_bHasBeenHomed = false;

	nErr = sendCommand(":hC#", sResp, 0);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :hC# error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}

	// Give the mount time to start moving before the first isHomingDone poll.
	// Without this, getStatus() immediately after :hC# may still see H=set, h=clear.
	std::this_thread::sleep_for(std::chrono::milliseconds(500));

	return nErr;
}

int ZWOMount::isHomingDone(bool &bIsHomed)
{
	int nErr = PLUGIN_OK;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	bIsHomed = false;

	nErr = getStatus();
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] getStatus error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bIsHoming=" << (m_bIsHoming?"Yes":"No") << " m_bIsSlewing=" << (m_bIsSlewing?"Yes":"No") << " m_bIsAtHome=" << (m_bIsAtHome?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}

	// Still homing or still moving — not done yet
	if(m_bIsHoming || m_bIsSlewing) {
		bIsHomed = false;
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] homing in progress, bIsHomed=No" << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}

	bIsHomed = m_bIsAtHome;
	if(bIsHomed && !m_bHasBeenHomed) {
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bHasBeenHomed: No -> Yes" << std::endl;
			m_sLogFile.flush();
		}
		m_bHasBeenHomed = true;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] bIsHomed=" << (bIsHomed?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}

	return PLUGIN_OK;
}

int ZWOMount::isAligned(bool &bAligned)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}
	if(m_nDebugLevel >= 3) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bHasBeenHomed=" << (m_bHasBeenHomed?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}

	// Once homed the answer is always Yes; skip :Gh# (TSX polls this during guide moves).
	if(m_bHasBeenHomed) {
		bAligned = true;
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] bAligned : Yes (cached, m_bHasBeenHomed)" << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}

	nErr = sendCommand(":Gh#", sResp);
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Gh# nErr=" << nErr << " sResp='" << sResp << "'" << std::endl;
		m_sLogFile.flush();
	}
	if(!nErr && sResp == "1")
		bAligned = true;
	else
		bAligned = m_bHasBeenHomed;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] bAligned : " << (bAligned?"Yes":"No") << std::endl;
		m_sLogFile.flush();
	}

	return PLUGIN_OK;
}
int ZWOMount::gotoParkPos(double dAlt, double dAz)
{
	// ZWO has no AltAz GOTO (:MA# doesn't exist). Ignore the TSX-provided coordinates
	// and use the mount's stored park position via :hP# instead.
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. Alt=" << dAlt << " Az=" << dAz << " (ignoring coords — no AltAz slew on ZWO, delegating to gotoPark())" << std::endl;
		m_sLogFile.flush();
	}
	(void)dAlt; (void)dAz;
	return gotoPark();
}

int ZWOMount::finalizepark()
{
	// TSX calls endPark() after isCompletePark() returns true.
	// Set m_bZWOParked so getAtPark() returns true even though :Gps# and
	// :GU# are unreliable on this ZWO firmware.
	m_bZWOParked = true;
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. m_bZWOParked=true." << std::endl;
		m_sLogFile.flush();
	}
	return PLUGIN_OK;
}

int ZWOMount::setCurentPosAsPark()
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(!m_bIsConnected)
		return ERR_COMMNOLINK;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	// ZWO sets custom park position 1 (assuming index 01)
	// command format: :Sp01#
	nErr = sendCommand(":Sp01#", sResp);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Sp01# ERROR " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Sp01# success" << std::endl;
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bIsParked: " << (m_bIsParked?"Yes":"No") << " -> No" << std::endl;
		m_sLogFile.flush();
	}
	m_bIsParked = false;
	return PLUGIN_OK;
}

int ZWOMount::getHeightLimits(bool &bEnabled, int &nUpperDeg, int &nLowerDeg)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	// Spec v2.1: :GLC# -> "0#"/"1#", :GLH# -> "nn#" (60-90), :GLL# -> "nn#" (0-30).
	// Some firmware answers :GLH#/:GLL# with the local time ("08:19:02#"), so each reply must be
	// exactly what the spec says. Returns PLUGIN_BAD_CMD_RESPONSE if any value can't be read.
	nErr = sendCommand(":GLC#", sResp);
	if(nErr)
		return nErr;
	if(sResp != "0" && sResp != "1") {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GLC# bad response '" << sResp << "'" << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_BAD_CMD_RESPONSE;
	}
	bEnabled = (sResp == "1");

	nErr = sendCommand(":GLH#", sResp);
	if(nErr)
		return nErr;
	if(!parseHeightLimit(sResp, ZWO_HEIGHT_UPPER_MIN, ZWO_HEIGHT_UPPER_MAX, nUpperDeg)) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GLH# bad response '" << sResp << "'" << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_BAD_CMD_RESPONSE;
	}

	nErr = sendCommand(":GLL#", sResp);
	if(nErr)
		return nErr;
	if(!parseHeightLimit(sResp, ZWO_HEIGHT_LOWER_MIN, ZWO_HEIGHT_LOWER_MAX, nLowerDeg)) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GLL# bad response '" << sResp << "'" << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_BAD_CMD_RESPONSE;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] bEnabled=" << (bEnabled?"Yes":"No") << " upper=" << nUpperDeg << " lower=" << nLowerDeg << std::endl;
		m_sLogFile.flush();
	}

	return PLUGIN_OK;
}

// One or two digits, nothing else, within [nMin, nMax].
bool ZWOMount::parseHeightLimit(const std::string &sResp, int nMin, int nMax, int &nDeg)
{
	if(sResp.empty() || sResp.size() > 2)
		return false;
	int nVal = 0;
	for(char c : sResp) {
		if(!isdigit((unsigned char)c))
			return false;
		nVal = nVal * 10 + (c - '0');
	}
	if(nVal < nMin || nVal > nMax)
		return false;
	nDeg = nVal;
	return true;
}

// :STa, :SLE, :SLD, :SLH and :SLL reply with a bare "1" (ok) or "0" (rejected), no '#'.
int ZWOMount::sendSetCommand(const std::string &sCmd)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	nErr = sendCommand(sCmd, sResp, MAX_TIMEOUT, SHORT_RESPONSE, 1);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] " << sCmd << " error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}
	if(sResp != "1") {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] " << sCmd << " rejected, response '" << sResp << "' error " << COMMAND_FAILED << std::endl;
			m_sLogFile.flush();
		}
		return COMMAND_FAILED;
	}
	return PLUGIN_OK;
}

int ZWOMount::setHeightLimits(bool bEnable, int nUpperDeg, int nLowerDeg)
{
	int nErr = PLUGIN_OK;
	int nFirstErr = PLUGIN_OK;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. bEnable=" << (bEnable?"Yes":"No") << " upper=" << nUpperDeg << " lower=" << nLowerDeg << std::endl;
		m_sLogFile.flush();
	}

	// Spec v2.1 ranges: upper 60-90, lower 0-30. Never send anything outside them.
	if(nUpperDeg < ZWO_HEIGHT_UPPER_MIN || nUpperDeg > ZWO_HEIGHT_UPPER_MAX || nLowerDeg < ZWO_HEIGHT_LOWER_MIN || nLowerDeg > ZWO_HEIGHT_LOWER_MAX) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] out of range, nothing sent, error " << COMMAND_FAILED << std::endl;
			m_sLogFile.flush();
		}
		return COMMAND_FAILED;
	}

	// Set the values before enabling so the mount never enforces a half-updated pair.
	{
		std::ostringstream oss;
		oss << ":SLH" << std::setw(2) << std::setfill('0') << nUpperDeg << "#";
		nErr = sendSetCommand(oss.str());
		if(nErr && !nFirstErr)
			nFirstErr = nErr;
	}
	{
		std::ostringstream oss;
		oss << ":SLL" << std::setw(2) << std::setfill('0') << nLowerDeg << "#";
		nErr = sendSetCommand(oss.str());
		if(nErr && !nFirstErr)
			nFirstErr = nErr;
	}
	nErr = sendSetCommand(bEnable ? ":SLE#" : ":SLD#");
	if(nErr && !nFirstErr)
		nFirstErr = nErr;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] nErr=" << nFirstErr << std::endl;
		m_sLogFile.flush();
	}

	return nFirstErr;
}

int ZWOMount::getMeridianConfig(bool &bFlip, bool &bTrack, int &nLimitDeg)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	nErr = getMeridianResponse(sResp, true); // read live
	if(nErr)
		return nErr;
	if(!parseMeridianResponse(sResp, bFlip, bTrack, nLimitDeg))
		return PLUGIN_BAD_CMD_RESPONSE;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] bFlip=" << (bFlip?"Yes":"No") << " bTrack=" << (bTrack?"Yes":"No") << " nLimitDeg=" << nLimitDeg << std::endl;
		m_sLogFile.flush();
	}

	return PLUGIN_OK;
}

int ZWOMount::setMeridianConfig(bool bFlip, bool bTrack, int nLimitDeg)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. bFlip=" << (bFlip?"Yes":"No") << " bTrack=" << (bTrack?"Yes":"No") << " nLimitDeg=" << nLimitDeg << std::endl;
		m_sLogFile.flush();
	}

	// :STannsnn# (spec v2.1): digit 1 = flip at the limit, digit 2 = keep tracking past the meridian
	// (0 = stop 1 deg past it), snn = signed limit, 0..15 deg past the meridian (negative = before).
	if(nLimitDeg < ZWO_MERIDIAN_LIMIT_MIN || nLimitDeg > ZWO_MERIDIAN_LIMIT_MAX) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] nLimitDeg out of range, nothing sent, error " << COMMAND_FAILED << std::endl;
			m_sLogFile.flush();
		}
		return COMMAND_FAILED;
	}

	std::ostringstream oss;
	oss << ":STa" << (bFlip ? '1' : '0') << (bTrack ? '1' : '0')
	    << (nLimitDeg < 0 ? '-' : '+') << std::setw(2) << std::setfill('0') << std::abs(nLimitDeg) << "#";
	nErr = sendSetCommand(oss.str());

	// Read back (also refreshes the :GTa# cache) even if :STa failed.
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_bMeridianRespCached: " << (m_bMeridianRespCached?"Yes":"No") << " -> No" << std::endl;
		m_sLogFile.flush();
	}
	m_bMeridianRespCached = false;
	if(getMeridianResponse(sResp, true) == PLUGIN_OK) {
		std::string sExpected = oss.str().substr(4, 5);
		if(sResp != sExpected) {
			if(m_nDebugLevel >= 1) {
				m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GTa# read back '" << sResp << "', expected '" << sExpected << "', error " << COMMAND_FAILED << std::endl;
				m_sLogFile.flush();
			}
			if(!nErr)
				nErr = COMMAND_FAILED;
		}
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] nErr=" << nErr << std::endl;
		m_sLogFile.flush();
	}

	return nErr;
}

// :GMEQ# returns RA and Dec in one reply ("HH:MM:SS&sDD*MM:SS"), halving the round trips of
// TSX's position polling. Same precision as :GRH#/:GDH# on ZWO (whole seconds). Retries once,
// then falls back to the base :GRH#/:GDH# path, which returns cached values on failure.
int ZWOMount::getRaAndDec(double &dRa, double &dDec)
{
	int nErr = PLUGIN_OK;
	std::string sResp;
	double dNewRa = 0.0, dNewDec = 0.0;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	for(int nTry = 0; nTry < 2; nTry++) {
		if(nTry) {
			std::this_thread::sleep_for(std::chrono::milliseconds(200));
			std::this_thread::yield();
		}
		nErr = sendCommand(":GMEQ#", sResp);
		if(nErr)
			continue;
		size_t nSep = sResp.find('&');
		if(nSep == std::string::npos || nSep == 0 || nSep + 1 >= sResp.size()) {
			nErr = PLUGIN_BAD_CMD_RESPONSE;
			continue;
		}
		nErr = convertHHMMSStToRa(sResp.substr(0, nSep), dNewRa);
		if(!nErr)
			nErr = convertDDMMSSToDecDeg(sResp.substr(nSep + 1), dNewDec);
		if(!nErr)
			break;
	}

	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GMEQ# error " << nErr << " , sResp : '" << sResp << "', falling back to :GRH#/:GDH#" << std::endl;
			m_sLogFile.flush();
		}
		return OnStep::getRaAndDec(dRa, dDec);
	}

	dRa = m_dRa = dNewRa;
	dDec = m_dDec = dNewDec;
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] dRa : " << std::fixed << std::setprecision(12) << dRa << " dDec : " << dDec << std::endl;
		m_sLogFile.flush();
	}
	return PLUGIN_OK;
}

// :NSC# clears the mount's own multi-star alignment points. Each :CM# sync adds one, and they can
// only be removed all at once (ZWO protocol, undocumented-commands notes). Replies a bare "1".
int ZWOMount::clearAlignmentData()
{
	int nErr = PLUGIN_OK;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	nErr = sendSetCommand(":NSC#");

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] nErr=" << nErr << std::endl;
		m_sLogFile.flush();
	}
	return nErr;
}

// :GBu# -> "0#" off, "1#" low, "2#" high (unofficial extended spec; INDI and INDIGO agree).
int ZWOMount::getBuzzerVolume(int &nVolume)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	nErr = sendCommand(":GBu#", sResp);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GBu# error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}
	if(sResp.size() != 1 || sResp[0] < '0' + ZWO_BUZZER_OFF || sResp[0] > '0' + ZWO_BUZZER_HIGH) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GBu# bad response '" << sResp << "' error " << PLUGIN_BAD_CMD_RESPONSE << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_BAD_CMD_RESPONSE;
	}
	nVolume = sResp[0] - '0';

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] nVolume=" << nVolume << std::endl;
		m_sLogFile.flush();
	}
	return PLUGIN_OK;
}

// :SBun# isn't in the official spec and its reply is undocumented (INDI and INDIGO don't read one),
// so send it without waiting and verify with :GBu#. sendCommand() purges any late reply byte.
int ZWOMount::setBuzzerVolume(int nVolume)
{
	int nErr = PLUGIN_OK;
	std::string sResp;
	int nReadBack = -1;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. nVolume=" << nVolume << std::endl;
		m_sLogFile.flush();
	}

	if(nVolume < ZWO_BUZZER_OFF || nVolume > ZWO_BUZZER_HIGH) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] out of range, nothing sent, error " << COMMAND_FAILED << std::endl;
			m_sLogFile.flush();
		}
		return COMMAND_FAILED;
	}

	std::string sCmd = ":SBu" + std::to_string(nVolume) + "#";
	nErr = sendCommand(sCmd, sResp, 0);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] " << sCmd << " error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}

	nErr = getBuzzerVolume(nReadBack);
	if(!nErr && nReadBack != nVolume) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] read back " << nReadBack << ", expected " << nVolume << ", error " << COMMAND_FAILED << std::endl;
			m_sLogFile.flush();
		}
		nErr = COMMAND_FAILED;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] nErr=" << nErr << std::endl;
		m_sLogFile.flush();
	}
	return nErr;
}

int ZWOMount::getGuideRate(double &dRate)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called." << std::endl;
		m_sLogFile.flush();
	}

	nErr = sendCommand(":Ggr#", sResp);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :Ggr# ERROR " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}

	try {
		dRate = std::stod(sResp);
	} catch(...) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] parse error sResp='" << sResp << "'" << std::endl;
			m_sLogFile.flush();
		}
		return COMMAND_FAILED;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_dZWOGuideRate: " << m_dZWOGuideRate << " -> " << dRate << std::endl;
		m_sLogFile.flush();
	}
	m_dZWOGuideRate = dRate;

	return PLUGIN_OK;
}

int ZWOMount::setGuideRate(double dRate)
{
	int nErr = PLUGIN_OK;
	std::string sResp;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. dRate=" << dRate << std::endl;
		m_sLogFile.flush();
	}

	std::ostringstream oss;
	oss << std::fixed << std::setprecision(2) << ":Rg" << dRate << "#";
	std::string cmd = oss.str();
	// :Rg has no response.
	nErr = sendCommand(cmd, sResp, MAX_TIMEOUT, SHORT_RESPONSE, 0);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] " << cmd << " ERROR " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] m_dZWOGuideRate: " << m_dZWOGuideRate << " -> " << dRate << std::endl;
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] cmd='" << cmd << "'" << std::endl;
		m_sLogFile.flush();
	}
	m_dZWOGuideRate = dRate;

	return PLUGIN_OK;
}

int ZWOMount::getflipHourAngle(double &dHourAngle)
{
	int nErr = PLUGIN_OK;
	std::string sResp;
	bool bFlip, bTrack;
	int nLimitDeg = 0;

	if(m_nDebugLevel >= 3) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called."<< std::endl;
		m_sLogFile.flush();
	}

	dHourAngle = 0.0;

	nErr = getMeridianResponse(sResp, false);
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] :GTa# error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}

	// Signed like getLimits(): hour angle past the meridian where the mount stops (or flips).
	if(parseMeridianResponse(sResp, bFlip, bTrack, nLimitDeg))
		dHourAngle = nLimitDeg / 15.0;

	if(m_nDebugLevel >= 3) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] dHourAngle  : " << std::fixed << std::setprecision(8) << dHourAngle << std::endl;
		m_sLogFile.flush();
	}

	return PLUGIN_OK;
}

// ZWO spec v2.1: :Rn# speed levels 0-9 = 0.25x, 0.5x, 1x, 2x, 4x, 8x, 20x, 60x, 720x, 1440x sidereal.
// These differ from standard OnStep at indices 6-9 (OnStep: 24x, 48x, Half-Max, Max).
static const std::vector<std::string> s_ZWOSlewRateNames = {
	"0.25x", "0.5x", "1x", "2x", "4x", "8x", "20x", "60x", "720x", "1440x"
};

int ZWOMount::getRateName(int nZeroBasedIndex, std::string &sOut)
{
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. nZeroBasedIndex=" << nZeroBasedIndex << std::endl;
		m_sLogFile.flush();
	}
	if(nZeroBasedIndex == pulseGuideRateIndex()) {
		sOut = "Pulse guide (ZWO rate)";
		if(m_nDebugLevel >= 2) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] sOut=" << sOut << std::endl;
			m_sLogFile.flush();
		}
		return PLUGIN_OK;
	}
	if(nZeroBasedIndex < 0 || nZeroBasedIndex >= (int)s_ZWOSlewRateNames.size())
		return PLUGIN_ERROR;
	sOut = s_ZWOSlewRateNames[nZeroBasedIndex];
	return PLUGIN_OK;
}

int ZWOMount::getNbSlewRates()
{
	int nRates = (int)s_ZWOSlewRateNames.size() + 1; // + firmware pulse guide
	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. nRates=" << nRates << std::endl;
		m_sLogFile.flush();
	}
	return nRates;
}

// ZWO GOTO always runs at firmware-fixed maximum speed.
// Per ZWO protocol spec v2.1 procedure example: GOTO flow is :Sr# -> :Sd# -> :MS#.
// :Rn# is never part of the GOTO sequence — it only controls OLM (manual move) speed.
// Do NOT call setSlewRate() here; it would clobber the user's OLM rate setting for no benefit.
int ZWOMount::startSlewTo(double dRa, double dDec)
{
	int nErr = PLUGIN_OK;
	bool bAligned;

	if(m_nDebugLevel >= 2) {
		m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Called. dRa=" << dRa << " dDec=" << dDec << std::endl;
		m_sLogFile.flush();
	}
	invalidateSlewRateCache(__func__); // firmware may change the move speed during this operation
	cancelDeferredPulses(__func__);

	nErr = isAligned(bAligned);
	if(nErr)
		return nErr;
	if(!bAligned) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] Mount not homed/aligned, refusing slew." << std::endl;
			m_sLogFile.flush();
		}
		return ERR_MOUNTNOTHOMED;
	}

	nErr = setTarget(dRa, dDec);
	if(nErr)
		return nErr;

	nErr = slewTargetRaDecEpochNow();
	if(nErr) {
		if(m_nDebugLevel >= 1) {
			m_sLogFile << "["<<getTimeStamp()<<"]"<< " [" << __func__ << "] error " << nErr << std::endl;
			m_sLogFile.flush();
		}
		return nErr;
	}
	m_bIsSlewing = true;
	return PLUGIN_OK;
}
