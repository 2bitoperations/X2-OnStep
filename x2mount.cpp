#include "x2mount.h"

X2Mount::X2Mount(const char* pszDriverSelection,
				 const int& nInstanceIndex,
				 SerXInterface					* pSerX,
				 TheSkyXFacadeForDriversInterface	* pTheSkyX,
				 SleeperInterface					* pSleeper,
				 BasicIniUtilInterface			* pIniUtil,
				 LoggerInterface					* pLogger,
				 MutexInterface					* pIOMutex,
				 TickCountInterface				* pTickCount)
{

	m_nPrivateMulitInstanceIndex	= nInstanceIndex;
	m_pSerX							= pSerX;
	m_pTheSkyXForMounts				= pTheSkyX;
	m_pSleeper						= pSleeper;
	m_pIniUtil						= pIniUtil;
	m_pLogger						= pLogger;
	m_pIOMutex						= pIOMutex;
	m_pTickCount					= pTickCount;

	m_bSynced = false;
	m_bParked = false;
	m_bLinked = false;
	m_bFindHomeInitiated = false;
	m_bSyncOnConnect = false;
	m_bStopTrackingOnDisconnect = false;
	m_nDebugLevel = 0;

	m_nParkPosIndex = 0;

	m_bZWOHeightConfigured = false;
	m_bZWOHeightLimitsEnabled = false;
	m_nZWOHeightLimitUpper = ZWO_HEIGHT_UPPER_MAX;
	m_nZWOHeightLimitLower = ZWO_HEIGHT_LOWER_MIN;
	m_bZWOMeridianConfigured = false;
	m_bZWOMeridianFlip = false;
	m_bZWOMeridianTrack = false;
	m_nZWOMeridianLimit = 0;
	m_bRestEnabled = false;
	m_nRestPort = REST_DEFAULT_PORT;
	m_sRestBind = "127.0.0.1";

	std::string sSelection(pszDriverSelection);
	if(sSelection.find("ZWO") != std::string::npos)
		m_pMount = new ZWOMount();
	else
		m_pMount = new OnStep();

	m_pMount->setSerxPointer(m_pSerX);
	m_pMount->setTSX(m_pTheSkyXForMounts);
	m_CurrentRateIndex = 0;

	if (m_pIniUtil)
	{
		m_bSyncOnConnect = (m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_SYNC_TIME, 0) == 0 ? false : true);
		m_bStopTrackingOnDisconnect = (m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_STOP_TRK, 1) == 0 ? false : true);
		m_nPortSpeed = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_PORT_SPEED, 9600);
		m_pMount->setPortSpeed(m_nPortSpeed);
		m_nSlewRateIndex = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_SLEW_RATE, 6);
		m_pMount->setGoToSlewRate(m_nSlewRateIndex);
		m_GuideRateIndex = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_GUIDE_RATE, 2);
		m_dZWOGuideRate = m_pIniUtil->readDouble(PARENT_KEY, CHILD_KEY_ZWO_GUIDE_RATE, 0.5);
		m_pMount->setZWOGuideRate(m_dZWOGuideRate);
		m_nParkPosIndex = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_PARK_POS, 0);
		m_nDebugLevel = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_DEBUG_LVL, 0);
		m_pMount->setDebugLevel(m_nDebugLevel);
		m_pMount->log(std::string("pszDriverSelection = '") + sSelection + "'");

		if(m_pMount->isZWOVariant())
			readZWOLimitSettings();
		char szBuf[256];
		m_bRestEnabled = (m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_REST_ENABLED, 0) != 0);
		m_nRestPort = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_REST_PORT, REST_DEFAULT_PORT);
		m_pIniUtil->readString(PARENT_KEY, CHILD_KEY_REST_BIND, "127.0.0.1", szBuf, sizeof szBuf);
		m_sRestBind = szBuf;
		m_pIniUtil->readString(PARENT_KEY, CHILD_KEY_REST_TOKEN, "", szBuf, sizeof szBuf);
		m_sRestToken = szBuf;
	}

	m_pMount->setSyncLocationDataConnect(m_bSyncOnConnect);
	m_pMount->setStopTrackingOnDisconnect(m_bStopTrackingOnDisconnect);
	startRestServer();
}

X2Mount::~X2Mount()
{
	m_Rest.stop();
	// Write the stored values

	if(m_bLinked)
		m_pMount->Disconnect();

	if (m_pMount)
		delete m_pMount;
	if (m_pSerX)
		delete m_pSerX;
	if (m_pTheSkyXForMounts)
		delete m_pTheSkyXForMounts;
	if (m_pSleeper)
		delete m_pSleeper;
	if (m_pIniUtil)
		delete m_pIniUtil;
	if (m_pLogger)
		delete m_pLogger;
	if (m_pIOMutex)
		delete m_pIOMutex;
	if (m_pTickCount)
		delete m_pTickCount;


}

int X2Mount::queryAbstraction(const char* pszName, void** ppVal)
{
	// Polled ~10x/s.
	if(m_nDebugLevel >= 3)
		m_pMount->log("[queryAbstraction] queried for: " + std::string(pszName));
	*ppVal = NULL;

	if (!strcmp(pszName, SyncMountInterface_Name))
		*ppVal = dynamic_cast<SyncMountInterface*>(this);
	if (!strcmp(pszName, SlewToInterface_Name))
		*ppVal = dynamic_cast<SlewToInterface*>(this);
	else if (!strcmp(pszName, AsymmetricalEquatorialInterface_Name))
		*ppVal = dynamic_cast<AsymmetricalEquatorialInterface*>(this);
	else if (!strcmp(pszName, OpenLoopMoveInterface_Name))
		*ppVal = dynamic_cast<OpenLoopMoveInterface*>(this);
	else if (!strcmp(pszName, PulseGuideInterface2_Name))
		*ppVal = dynamic_cast<PulseGuideInterface2*>(this);
	else if (!strcmp(pszName, NeedsRefractionInterface_Name))
		*ppVal = dynamic_cast<NeedsRefractionInterface*>(this);
	else if (!strcmp(pszName, ModalSettingsDialogInterface_Name))
		*ppVal = dynamic_cast<ModalSettingsDialogInterface*>(this);
	else if (!strcmp(pszName, X2GUIEventInterface_Name))
		*ppVal = dynamic_cast<X2GUIEventInterface*>(this);
	else if (!strcmp(pszName, TrackingRatesInterface_Name))
		*ppVal = dynamic_cast<TrackingRatesInterface*>(this);
	else if (!strcmp(pszName, ParkInterface_Name))
		*ppVal = dynamic_cast<ParkInterface*>(this);
	else if (!strcmp(pszName, UnparkInterface_Name))
		*ppVal = dynamic_cast<UnparkInterface*>(this);
	else if (!strcmp(pszName, LoggerInterface_Name))
		*ppVal = GetLogger();
	else if (!strcmp(pszName, SerialPortParams2Interface_Name))
		*ppVal = dynamic_cast<SerialPortParams2Interface*>(this);
	else if (!strcmp(pszName, DriverSlewsToParkPositionInterface_Name) && m_pMount->supportsDriverSlewsToParkPosition())
		*ppVal = dynamic_cast<DriverSlewsToParkPositionInterface*>(this);
	else if (!strcmp(pszName, "FindHomeInterface") && m_pMount->supportsFindHome())
		*ppVal = static_cast<FindHomeInterface*>(this);
	else if (!strcmp(pszName, "MotorStatusInterface") && m_pMount->supportsMotorStatus())
		*ppVal = static_cast<MotorStatusInterface*>(this);

	return SB_OK;
}

// --- OpenLoopMoveInterface ---

int X2Mount::startOpenLoopMove(const MountDriverInterface::MoveDir& Dir, const int& nRateIndex)
{
	int nErr = SB_OK;
	// Timestamp before the mutex so contention doesn't skew the pulse.
	std::chrono::steady_clock::time_point tStart = std::chrono::steady_clock::now();
	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());

	if(m_nDebugLevel >= 2)
		m_pMount->log("[startOpenLoopMove] Called. Dir=" + std::to_string((int)Dir) + " nRateIndex=" + std::to_string(nRateIndex));

	m_CurrentRateIndex = nRateIndex;
	if(m_pMount->isPulseGuideRateIndex(nRateIndex))
		nErr = m_pMount->startDeferredPulse(Dir, tStart);
	else
		nErr = m_pMount->startOpenLoopMove(Dir, nRateIndex);
	if(nErr) {
		if(m_nDebugLevel >= 1)
			m_pMount->log("[startOpenLoopMove] error " + std::to_string(nErr));
		return ERR_CMDFAILED;
	}
	return SB_OK;
}

int X2Mount::endOpenLoopMove(void)
{
	int nErr = SB_OK;
	int nWaitMs = 0;
	std::chrono::steady_clock::time_point tStop = std::chrono::steady_clock::now();
	if(!m_bLinked)
		return ERR_NOLINK;

	{
		X2MutexLocker ml(GetMutex());
		if(m_nDebugLevel >= 2)
			m_pMount->log("[endOpenLoopMove] Called.");
		m_pMount->stopDeferredPulses(tStop);
		nErr = m_pMount->stopOpenLoopMove();
		if(nErr) {
			if(m_nDebugLevel >= 1)
				m_pMount->log("[endOpenLoopMove] stopOpenLoopMove error " + std::to_string(nErr));
			m_pMount->cancelDeferredPulses("endOpenLoopMove");
			return ERR_CMDFAILED;
		}
	}

	// Send pulses one at a time and wait for each to finish; mutex released while waiting.
	while(true) {
		{
			X2MutexLocker ml(GetMutex());
			nErr = m_pMount->sendNextDeferredPulse(nWaitMs);
		}
		if(nErr) {
			if(m_nDebugLevel >= 1)
				m_pMount->log("[endOpenLoopMove] sendNextDeferredPulse error " + std::to_string(nErr));
			return ERR_CMDFAILED;
		}
		if(nWaitMs <= 0)
			break;
		std::this_thread::sleep_for(std::chrono::milliseconds(nWaitMs + PULSE_GUIDE_SETTLE_MS));
	}
	return SB_OK;
}

int X2Mount::rateCountOpenLoopMove(void) const
{
	X2Mount* pMe = (X2Mount*)this;

	X2MutexLocker ml(pMe->GetMutex());
	return pMe->m_pMount->getNbSlewRates();
}

int X2Mount::rateNameFromIndexOpenLoopMove(const int& nZeroBasedIndex, char* pszOut, const int& nOutMaxSize)
{
	int nErr = SB_OK;
	std::string sTmp;

	X2MutexLocker ml(GetMutex());

	nErr = m_pMount->getRateName(nZeroBasedIndex, sTmp);
	if(nErr) {
		return ERR_CMDFAILED;
	}
	strncpy(pszOut, sTmp.c_str(), nOutMaxSize);
	return nErr;
}

int X2Mount::rateIndexOpenLoopMove(void)
{
	return m_CurrentRateIndex;
}

int X2Mount::useOpenLoopMoveInterface(int& nGuideRateIndex, OpenLoopMoveInterface** pOLSI)
{
	nGuideRateIndex = guideRateIndexForTsx();
	if(m_nDebugLevel >= 2)
		m_pMount->log("[useOpenLoopMoveInterface] m_GuideRateIndex=" + std::to_string(m_GuideRateIndex) + " nGuideRateIndex=" + std::to_string(nGuideRateIndex));
	return queryAbstraction(OpenLoopMoveInterface_Name, (void**)pOLSI);
}

// Dropdown: 0.25x, 0.5x, 1x (OLM 0-2), plus "Pulse guide" on mounts that support it.
#define GUIDE_COMBO_PULSE_INDEX 3
int X2Mount::guideRateIndexForTsx() const
{
	int nPulseIndex = m_pMount->pulseGuideRateIndex();
	int nIndex = m_GuideRateIndex;
	if(m_GuideRateIndex == GUIDE_COMBO_PULSE_INDEX)
		nIndex = (nPulseIndex >= 0) ? nPulseIndex : 2; // pulse not supported: fall back to 1x
	if(m_nDebugLevel >= 2)
		m_pMount->log("[guideRateIndexForTsx] Called. m_GuideRateIndex=" + std::to_string(m_GuideRateIndex) + " -> " + std::to_string(nIndex));
	return nIndex;
}

// --- FindHomeInterface ---

int X2Mount::startFindHome()
{
	int nErr = SB_OK;
	m_pMount->log("[startFindHome] Called. m_bLinked=" + std::string(m_bLinked ? "Yes" : "No"));
	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());
	m_bFindHomeInitiated = true;
	m_pMount->log("[startFindHome] m_bFindHomeInitiated set to true");
	nErr = m_pMount->homeMount();
	m_pMount->log("[startFindHome] homeMount returned nErr=" + std::to_string(nErr));
	if(nErr) {
		m_bFindHomeInitiated = false;
		return ERR_CMDFAILED;
	}
	return nErr;
}

int X2Mount::isCompleteFindHome(bool& bComplete) const
{
	int nErr = SB_OK;
	if(!m_bLinked)
		return ERR_NOLINK;

	X2Mount* pMe = (X2Mount*)this;
	X2MutexLocker ml(pMe->GetMutex());

	// TSX calls this both from findHomeLoop (after startFindHome) and from background
	// polls / slot_SC_TELE_CONNECT (without a prior startFindHome) to determine whether
	// the mount is currently at the home position.  In both cases we should return the
	// real homed state.  When no active homing is in progress we return the cached value
	// so we don't send a serial command on every poll.
	if(!pMe->m_bFindHomeInitiated) {
		bComplete = pMe->m_pMount->cachedHasBeenHomed();
		pMe->m_pMount->log("[isCompleteFindHome] no active homing — bComplete=" + std::string(bComplete ? "Yes" : "No"));
		return SB_OK;
	}

	nErr = pMe->m_pMount->isHomingDone(bComplete);
	pMe->m_pMount->log("[isCompleteFindHome] bComplete=" + std::string(bComplete ? "Yes" : "No") + " nErr=" + std::to_string(nErr));
	return nErr;
}

int X2Mount::endFindHome()
{
	m_pMount->log("[endFindHome] Called. m_bFindHomeInitiated was=" + std::string(m_bFindHomeInitiated ? "Yes" : "No"));
	m_bFindHomeInitiated = false;
	return SB_OK;
}

// --- MotorStatusInterface ---

int X2Mount::motorStatus(unsigned short& u1, unsigned short& u2)
{
	// poll1HomeAndJoysticking (0x634c40) checks bit 0x1000 in BOTH u1 AND u2.
	// If either bit is clear → mount state = 7 (NOT_HOMED) → ERR_MOUNTNOTHOMED on slew.
	// All known call sites pass valid stack addresses for x2, so writing u2 is safe here.
	// (The "do not write u2" restriction only applies to motorStatus2 in updateHomeStatus.)
	u1 = 0;
	u2 = 0;
	if(m_bLinked && m_pMount->cachedHasBeenHomed()) {
		u1 = 0x1000;
		u2 = 0x1000;
	}
	m_pMount->log("[motorStatus] u1=" + std::to_string(u1));
	return SB_OK;
}

int X2Mount::motorStatus2(unsigned short& u1, unsigned short& u2)
{
	// TSX's updateHomeStatus() calls this and treats u1 != 0 as "Mount is homed." (green).
	// findHomeLoop also calls this every 100ms: u1/u2 == 0xfa2 means motor position error.
	// Must NOT issue serial commands — called at ~10Hz. Use cached state only.
	//
	// Do NOT write to u2 — TSX passes only one output arg (x1=sp+63). At the call site,
	// x2 holds the motorStatus2 thunk address, not a second output pointer. Writing u2
	// would corrupt the thunk's machine code (sub x0,x0,#0xa0 → sub x0,x0,#0x20) via COW.
	(void)u2;
	u1 = 0;
	if(m_bLinked && m_pMount->cachedHasBeenHomed())
		u1 = 1;
	if(m_nDebugLevel >= 3)
		m_pMount->log("[motorStatus2] u1=" + std::to_string(u1));
	return SB_OK;
}

// --- UI binding ---

int X2Mount::execModalSettingsDialog(void)
{
	bool bRestChanged = false;
	int nErr = execModalSettingsDialogImpl(bRestChanged);
	// Outside the mutex: a REST request may be waiting for it, and stop() joins the REST thread.
	if(bRestChanged)
		startRestServer();
	return nErr;
}

int X2Mount::execModalSettingsDialogImpl(bool &bRestChanged)
{
	int nErr = SB_OK;
	X2ModalUIUtil uiutil(this, m_pTheSkyXForMounts);
	X2GUIInterface*					ui = uiutil.X2UI();
	X2GUIExchangeInterface*			dx = NULL;//Comes after ui is loaded
	bool bPressedOK = false;
	int nPortSpeedIndex;
	std::string sTmp;
	std::string sTime;
	std::string sDate;
	std::string sLongitude;
	std::string sLatitude;
	std::string sTimeZone;
	int nZWOBuzzerShown = -1;	// buzzer index shown in the dialog, -1 = unknown (control disabled)

	if (NULL == ui) return ERR_POINTER;

	if ((nErr = ui->loadUserInterface("OnStep.ui", deviceType(), m_nPrivateMulitInstanceIndex)))
		return nErr;

	if (NULL == (dx = uiutil.X2DX())) {
		return ERR_POINTER;
	}

	X2MutexLocker ml(GetMutex());

	m_bHoming = false;
	// Set values in the userinterface
	if(m_bLinked) {
		dx->setEnabled("pushButton_syncNow",true);
		dx->setEnabled("pushButton_gotoPark",true);
		dx->setEnabled("pushButton_homeMount",true);
		dx->setEnabled("pushButton_setCurrentPark",true);
		dx->setEnabled("comboBox_parkPosition", true);

		nErr = m_pMount->getLocalTime(sTime);
		nErr |= m_pMount->getLocalDate(sDate);
		if(!nErr) {
			sTmp = sDate + " - " + sTime.substr(0,8);
			dx->setText("time_date", sTmp.c_str());
		}
		m_pMount->getSiteData(sLongitude, sLatitude, sTimeZone);
		sTimeZone = std::string("GMT ") + sTimeZone;

		dx->setText("longitude", sLongitude.c_str());
		dx->setText("latitude", sLatitude.c_str());
		dx->setText("timezone", sTimeZone.c_str());
	}
	else {
		dx->setEnabled("pushButton_syncNow",false);
		dx->setEnabled("pushButton_gotoPark",false);
		dx->setEnabled("pushButton_homeMount",false);
		dx->setEnabled("pushButton_setCurrentPark",false);
		dx->setEnabled("comboBox_parkPosition", false);
		dx->setText("time_date", "");
		dx->setText("siteName", "");
		dx->setText("longitude", "");
		dx->setText("latitude", "");
		dx->setText("timezone", "");
	}
	
	// what is our port speed
	nPortSpeedIndex = 0;
	for(int &i : m_svPortSpeed){
		if (i == m_nPortSpeed)
			break;
		nPortSpeedIndex ++;
	}
	dx->setCurrentIndex("comboBox_connectionSpeed", nPortSpeedIndex);

	dx->setEnabled("comboBox_slewRate", true);
	m_nSlewRateIndex = m_pMount->getGoToSlewRate();
	dx->setCurrentIndex("comboBox_slewRate", m_nSlewRateIndex);
	dx->setCurrentIndex("comboBox_parkPosition", m_nParkPosIndex);

	dx->setEnabled("comboBox_guideRate", true);
	if(m_pMount->pulseGuideRateIndex() >= 0) {
		dx->comboBoxAppendString("comboBox_guideRate", "Pulse guide (ZWO rate below)");
		dx->setPropertyString("comboBox_guideRate", "toolTip", "Speed TheSkyX uses when it autoguides through the mount.\n"
			"Pulse guide: the mount's own timed pulse command (:Mg) at the ZWO pulse guide rate below. Recommended.\n"
			"0.25x / 0.5x: do not use on ZWO. The firmware stops RA tracking during sub-sidereal moves,\n"
			"so East and West both push the star the same way and calibration fails.\n"
			"Recalibrate the autoguider after changing this.");
	}
	else if(m_GuideRateIndex == GUIDE_COMBO_PULSE_INDEX)
		m_GuideRateIndex = 2;
	dx->setCurrentIndex("comboBox_guideRate", m_GuideRateIndex);

	if (m_pMount->isZWOVariant()) {
		// Swap logo to ZWO branding
		dx->setPropertyString("label_logo", "X2_PhotoFileName", "ZWO.png");
		// Populate mount status info
		if(m_bLinked) {
			std::string sFirmware, sProduct;
			bool bHomed = false;
			m_pMount->getFirmwareVersion(sFirmware);
			m_pMount->getDeviceName(sProduct);
			m_pMount->isAligned(bHomed);
			dx->setText("label_zwoFirmwareValue", sFirmware.c_str());
			dx->setText("label_zwoProductValue",  sProduct.c_str());
			dx->setText("label_zwoHomedValue", bHomed ? "Yes" : "No — use Startup > Find Home");
		} else {
			dx->setText("label_zwoFirmwareValue", "Not connected");
			dx->setText("label_zwoProductValue",  "Not connected");
			dx->setText("label_zwoHomedValue",    "Not connected");
		}
		// ZWO guide rate (value is set below, after the live read from the mount)
		dx->setEnabled("spinBox_zwoGuideRate", true);
		// ZWO always syncs on connect — time/location section not needed
		dx->setPropertyInt("groupBox_timeLocation", "visible", 0);
		// Connection speed is fixed at 9600 for ZWO — hide the selector
		dx->setPropertyInt("label_connectionSpeed", "visible", 0);
		dx->setPropertyInt("comboBox_connectionSpeed", "visible", 0);
		dx->setPropertyInt("label_connectionSpeedHint", "visible", 0);
		// Alignment star sync not applicable to ZWO protocol
		dx->setPropertyInt("checkBox_addAlignStars", "visible", 0);
		// Home and park are handled by TheSkyX via FindHomeInterface/ParkInterface
		dx->setPropertyInt("pushButton_homeMount", "visible", 0);
		dx->setPropertyInt("homingProgress", "visible", 0);
		dx->setPropertyInt("groupBox_parking", "visible", 0);
		// ZWO: :Rn# only sets manual-move speed; GOTO always runs at firmware max speed
		dx->setText("label_slewRate", "Manual move rate :");
		dx->setPropertyString("label_slewRate", "toolTip", "Speed used for N/S/E/W manual moves only.\nZWO GOTO always runs at maximum speed — this setting has no effect on GOTO slews.");
		dx->setPropertyString("comboBox_slewRate", "toolTip", "Speed used for N/S/E/W manual moves only.\nZWO GOTO always runs at maximum speed — this setting has no effect on GOTO slews.");

		// Limits: show the saved (INI) values. Only a group that was never saved is read from the
		// mount, and only if the read is valid (some firmware answers :GLH#/:GLL# with the time).
		if(m_bLinked) {
			m_pMount->getGuideRate(m_dZWOGuideRate);
			if(!m_bZWOHeightConfigured) {
				bool bEnabled;
				int nUpper, nLower;
				if(m_pMount->getHeightLimits(bEnabled, nUpper, nLower) == PLUGIN_OK) {
					m_bZWOHeightLimitsEnabled = bEnabled;
					m_nZWOHeightLimitUpper = nUpper;
					m_nZWOHeightLimitLower = nLower;
				}
			}
			if(!m_bZWOMeridianConfigured) {
				bool bFlip, bTrack;
				int nLimit;
				if(m_pMount->getMeridianConfig(bFlip, bTrack, nLimit) == PLUGIN_OK) {
					m_bZWOMeridianFlip = bFlip;
					m_bZWOMeridianTrack = bTrack;
					m_nZWOMeridianLimit = nLimit;
				}
			}
		}
		dx->setPropertyDouble("spinBox_zwoGuideRate", "value", m_dZWOGuideRate);
		dx->setChecked("checkBox_zwoHeightLimitsEnabled", m_bZWOHeightLimitsEnabled ? 1 : 0);
		dx->setPropertyInt("spinBox_zwoHeightLimitUpper", "value", m_nZWOHeightLimitUpper);
		dx->setPropertyInt("spinBox_zwoHeightLimitLower", "value", m_nZWOHeightLimitLower);
		dx->setChecked("checkBox_zwoMeridianFlip", m_bZWOMeridianFlip ? 1 : 0);
		dx->setChecked("checkBox_zwoMeridianTrack", m_bZWOMeridianTrack ? 1 : 0);
		dx->setPropertyInt("spinBox_zwoMeridianLimit", "value", m_nZWOMeridianLimit);
		// Set Park button only useful when connected (mount must be at the desired park position)
		dx->setEnabled("pushButton_zwoSetPark", m_bLinked);
		dx->setEnabled("pushButton_zwoClearAlignment", m_bLinked);
		// Buzzer volume lives in the mount: read it, and only offer the control if that worked.
		nZWOBuzzerShown = -1;
		if(m_bLinked && m_pMount->getBuzzerVolume(nZWOBuzzerShown) == PLUGIN_OK)
			dx->setCurrentIndex("comboBox_zwoBuzzer", nZWOBuzzerShown);
		else
			nZWOBuzzerShown = -1;
		dx->setEnabled("comboBox_zwoBuzzer", nZWOBuzzerShown >= 0);
	} else {
		// Hide ZWO-specific controls for standard OnStep mounts
		dx->setPropertyInt("label_zwoGuideRate", "visible", 0);
		dx->setPropertyInt("spinBox_zwoGuideRate", "visible", 0);
		// "Set to current position" uses ZWO-specific :Sp01# — hide for standard OnStep
		dx->setPropertyInt("pushButton_setCurrentPark", "visible", 0);
		dx->setEnabled("checkBox_addAlignStars", false); // not supported yet
		// ZWO-only groups
		dx->setPropertyInt("groupBox_zwoInfo", "visible", 0);
		dx->setPropertyInt("groupBox_zwoAdvanced", "visible", 0);
	}

	dx->setCurrentIndex("comboBox_debugLevel", m_nDebugLevel);
	dx->setChecked("checkBox_restEnabled", m_bRestEnabled ? 1 : 0);
	dx->setText("lineEdit_restBind", m_sRestBind.c_str());
	dx->setPropertyInt("spinBox_restPort", "value", m_nRestPort);
	dx->setText("lineEdit_restToken", m_sRestToken.c_str());
	{
		std::string sStatus;
		if(m_Rest.running())
			sStatus = "Running on " + m_sRestBind + ":" + std::to_string(m_Rest.port()) + ". Alpaca telescope/0 (actions zwo:getsettings, zwo:setsettings)";
		else if(m_bRestEnabled)
			sStatus = "Not running: " + m_sRestError;
		else
			sStatus = "Off";
		dx->setText("label_restStatus", sStatus.c_str());
	}

	dx->setChecked("checkBox_syncOnConnect", (m_bSyncOnConnect?1:0));
	dx->setChecked("checkBox_stopTrackingOnDisconnect", (m_bStopTrackingOnDisconnect?1:0));
	dx->setText("homingProgress","");
	dx->setText("parkingProgress","");

	//Display the user interface
	if ((nErr = ui->exec(bPressedOK)))
		return nErr;

	//Retreive values from the user interface
	if (bPressedOK) {
		m_bSyncOnConnect = (dx->isChecked("checkBox_syncOnConnect")==1?true:false);
		nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_SYNC_TIME, (m_bSyncOnConnect?1:0));

		m_bStopTrackingOnDisconnect = (dx->isChecked("checkBox_stopTrackingOnDisconnect")==1?true:false);
		m_pMount->setStopTrackingOnDisconnect(m_bStopTrackingOnDisconnect);
		nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_STOP_TRK, (m_bStopTrackingOnDisconnect?1:0));

		nPortSpeedIndex = dx->currentIndex("comboBox_connectionSpeed");
		m_nPortSpeed = m_svPortSpeed.at(nPortSpeedIndex);
		m_pMount->Reconnect(m_nPortSpeed);
		nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_PORT_SPEED, m_nPortSpeed);

		m_nParkPosIndex = dx->currentIndex("comboBox_parkPosition");
		nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_PARK_POS, m_nParkPosIndex);

		m_nSlewRateIndex =  dx->currentIndex("comboBox_slewRate");
		m_pMount->setGoToSlewRate(m_nSlewRateIndex);
		m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_SLEW_RATE, m_nSlewRateIndex);

		m_GuideRateIndex =  dx->currentIndex("comboBox_guideRate");
		m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_GUIDE_RATE, m_GuideRateIndex);

		if (m_pMount->isZWOVariant()) {
			dx->propertyDouble("spinBox_zwoGuideRate", "value", m_dZWOGuideRate);
			nErr |= m_pIniUtil->writeDouble(PARENT_KEY, CHILD_KEY_ZWO_GUIDE_RATE, m_dZWOGuideRate);

			if(m_bLinked)
				m_pMount->setGuideRate(m_dZWOGuideRate);

			if(m_bLinked && nZWOBuzzerShown >= 0) {
				int nBuzzer = dx->currentIndex("comboBox_zwoBuzzer");
				if(nBuzzer != nZWOBuzzerShown) {
					if(m_nDebugLevel >= 2)
						m_pMount->log("[execModalSettingsDialog] buzzer volume: " + std::to_string(nZWOBuzzerShown) + " -> " + std::to_string(nBuzzer));
					int nBuzzerErr = m_pMount->setBuzzerVolume(nBuzzer);
					if(nBuzzerErr && m_nDebugLevel >= 1)
						m_pMount->log("[execModalSettingsDialog] setBuzzerVolume error " + std::to_string(nBuzzerErr));
				}
			}

			// Save and send a limits group only if the user changed something in it.
			bool bHeightEnabled = (dx->isChecked("checkBox_zwoHeightLimitsEnabled") == 1);
			int nHeightUpper = m_nZWOHeightLimitUpper;
			int nHeightLower = m_nZWOHeightLimitLower;
			dx->propertyInt("spinBox_zwoHeightLimitUpper", "value", nHeightUpper);
			dx->propertyInt("spinBox_zwoHeightLimitLower", "value", nHeightLower);
			nHeightUpper = std::max(ZWO_HEIGHT_UPPER_MIN, std::min(ZWO_HEIGHT_UPPER_MAX, nHeightUpper));
			nHeightLower = std::max(ZWO_HEIGHT_LOWER_MIN, std::min(ZWO_HEIGHT_LOWER_MAX, nHeightLower));
			if(bHeightEnabled != m_bZWOHeightLimitsEnabled || nHeightUpper != m_nZWOHeightLimitUpper || nHeightLower != m_nZWOHeightLimitLower) {
				nErr |= applyZWOHeightLimits(bHeightEnabled, nHeightUpper, nHeightLower, "execModalSettingsDialog");
			}

			bool bMeridianFlip = (dx->isChecked("checkBox_zwoMeridianFlip") == 1);
			bool bMeridianTrack = (dx->isChecked("checkBox_zwoMeridianTrack") == 1);
			int nMeridianLimit = m_nZWOMeridianLimit;
			dx->propertyInt("spinBox_zwoMeridianLimit", "value", nMeridianLimit);
			nMeridianLimit = std::max(ZWO_MERIDIAN_LIMIT_MIN, std::min(ZWO_MERIDIAN_LIMIT_MAX, nMeridianLimit));
			if(bMeridianFlip != m_bZWOMeridianFlip || bMeridianTrack != m_bZWOMeridianTrack || nMeridianLimit != m_nZWOMeridianLimit) {
				nErr |= applyZWOMeridian(bMeridianFlip, bMeridianTrack, nMeridianLimit, "execModalSettingsDialog");
			}
		}

		{
			char szBuf[256];
			bool bEnabled = (dx->isChecked("checkBox_restEnabled") == 1);
			int nPort = m_nRestPort;
			dx->propertyInt("spinBox_restPort", "value", nPort);
			dx->text("lineEdit_restBind", szBuf, sizeof szBuf);
			std::string sBind(szBuf);
			dx->text("lineEdit_restToken", szBuf, sizeof szBuf);
			std::string sToken(szBuf);
			if(sBind.empty())
				sBind = "127.0.0.1";
			if(bEnabled && sToken.size() < 16) {
				sToken = RestServer::randomToken();      // never run without a usable token
				m_pMount->log("[execModalSettingsDialog] REST token was shorter than 16 characters: generated a new one");
			}
			if(bEnabled != m_bRestEnabled || nPort != m_nRestPort || sBind != m_sRestBind || sToken != m_sRestToken) {
				m_bRestEnabled = bEnabled;
				m_nRestPort = nPort;
				m_sRestBind = sBind;
				m_sRestToken = sToken;
				nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_REST_ENABLED, m_bRestEnabled ? 1 : 0);
				nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_REST_PORT, m_nRestPort);
				nErr |= m_pIniUtil->writeString(PARENT_KEY, CHILD_KEY_REST_BIND, m_sRestBind.c_str());
				nErr |= m_pIniUtil->writeString(PARENT_KEY, CHILD_KEY_REST_TOKEN, m_sRestToken.c_str());
				bRestChanged = true;
			}
		}
		m_nDebugLevel = dx->currentIndex("comboBox_debugLevel");
		m_pMount->setDebugLevel(m_nDebugLevel);
		nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_DEBUG_LVL, m_nDebugLevel);
	}
	return nErr;
}

void X2Mount::uiEvent(X2GUIExchangeInterface* uiex, const char* pszEvent)
{
	int nErr = SB_OK;
	std::string sLongitude;
	std::string sLatitude;
	std::string sTimeZone;
	std::string sTime;
	std::string sDate;
	std::string sTmp;
	std::stringstream sErrorMessage;
	std::stringstream ssTmp;
	double dAlt, dAz;
	int nParkPosIndex;
	bool bComplete;
	char c;

	if (!strcmp(pszEvent, "on_pushButton_restNewToken_clicked")) {
		uiex->setText("lineEdit_restToken", RestServer::randomToken().c_str());
		return;
	}

	if(!m_bLinked)
		return ;

	if (!strcmp(pszEvent, "on_timer")) {
		nErr = m_pMount->getLocalTime(sTime);
		nErr |= m_pMount->getLocalDate(sDate);
		if(!nErr) {
			sTmp = sDate + " - " + sTime.substr(0,8);
			uiex->setText("time_date", sTmp.c_str());
		}
		// Homing
		if(m_bHoming) {
			nErr = m_pMount->isHomingDone(bComplete);
			if(nErr) {
				sErrorMessage << "Error while homing : " << nErr;
				uiex->messageBox("OnStep Homing", sErrorMessage.str().c_str());
				setHomingButton(uiex, false);
				m_bHoming = false;
				return;
			}
			if(!bComplete) {
				getProgress(c);
				ssTmp <<  "Homing " << c;
				uiex->setText("homingProgress",ssTmp.str().c_str());
				return;
			}
			// enable buttons
			setHomingButton(uiex, true);
			m_bHoming = false;
			uiex->setText("homingProgress","Homing done");
		}
		// Parking
		if(m_bSettingPark) {
			nErr = m_pMount->isSlewToComplete(bComplete);
			if(nErr) {
				sErrorMessage << "Error while parking : " << nErr;
				uiex->messageBox("OnStep Parking", sErrorMessage.str().c_str());
				setParkingButton(uiex, true);
				m_bSettingPark = false;
				return;
			}
			if(!bComplete) {
				getProgress(c);
				ssTmp <<  "Slewing to new park position " << c;
				uiex->setText("parkingProgress",ssTmp.str().c_str());
				return;
			}
			// set the current postion as the park postion
			m_pMount->setCurentPosAsPark();
			setParkingButton(uiex, true);
			m_bSettingPark = false;
			uiex->setText("parkingProgress","New parking position set");
		}
	}
	// Sync
	if (!strcmp(pszEvent, "on_pushButton_syncNow_clicked")) {
		m_pMount->syncDate();
		m_pMount->syncTime();
		nErr = m_pMount->getLocalTime(sTime);
		nErr |= m_pMount->getLocalDate(sDate);
		if(!nErr) {
			sTmp =sDate + " - " + sTime.substr(0,8);
			uiex->setText("time_date", sTmp.c_str());
		}

		m_pMount->setSiteData( m_pTheSkyXForMounts->longitude(),
							 m_pTheSkyXForMounts->latitude(),
							 m_pTheSkyXForMounts->timeZone());
		m_pMount->getSiteData(sLongitude, sLatitude, sTimeZone);
		sTimeZone = std::string("GMT ") + sTimeZone;

		uiex->setText("longitude", sLongitude.c_str());
		uiex->setText("latitude", sLatitude.c_str());
		uiex->setText("timezone", sTimeZone.c_str());
	}
	// Home
	if (!strcmp(pszEvent, "on_pushButton_homeMount_clicked")) {
		if( m_bHoming) { // Abort
			// enable buttons
			setHomingButton(uiex, true);
		} else {								// home
			// disable buttons
			setHomingButton(uiex, false);
			m_bHoming = true;
			m_pMount->homeMount();
			getProgress(c, true);
			ssTmp <<  "Homing " << c;
			uiex->setText("homingProgress",ssTmp.str().c_str());
		}
	}
	// Goto new  Park
	if (!strcmp(pszEvent, "on_pushButton_gotoPark_clicked")) {
		if( m_bSettingPark) { // Abort
			// enable buttons
			setParkingButton(uiex, true);
		} else {								// park
			// disable buttons
			setParkingButton(uiex, false);
			nParkPosIndex = uiex->currentIndex("comboBox_parkPosition");
			switch(nParkPosIndex) {
				case 0:
					dAlt = 0.0;
					dAz = 270.0;
					break;
				case 1:
					dAlt = 0.0;
					dAz = 180.0;
					break;
				case 2:
					dAlt = 0.0;
					dAz = 90.0;
					break;
				default:
					dAlt = 0.0;
					dAz = 270.0;
					break;
			}
			nErr = m_pMount->gotoParkPos(dAlt, dAz);
			m_bSettingPark = true;
			getProgress(c, true);
			ssTmp <<  "Slewing to new park position " << c;
			uiex->setText("parkingProgress",ssTmp.str().c_str());
		}
	}
	// Set park to current
	if (!strcmp(pszEvent, "on_pushButton_setCurrentPark_clicked")) {
		m_pMount->setCurentPosAsPark();
		setParkingButton(uiex, true);
		m_bSettingPark = false;
		uiex->setText("parkingProgress","New parking position set");
	}
	// ZWO: clear the mount's own alignment points (:NSC#). No motion.
	if (!strcmp(pszEvent, "on_pushButton_zwoClearAlignment_clicked")) {
		nErr = m_pMount->clearAlignmentData();
		if(nErr)
			uiex->messageBox("ZWO Alignment", "Error clearing the mount's alignment points.");
		else
			uiex->messageBox("ZWO Alignment", "Mount alignment points cleared.");
	}
	// ZWO: set current position as park position in mount
	if (!strcmp(pszEvent, "on_pushButton_zwoSetPark_clicked")) {
		nErr = m_pMount->setCurentPosAsPark();
		if(nErr)
			uiex->messageBox("ZWO Park", "Error setting park position.");
		else
			uiex->messageBox("ZWO Park", "Park position set to current mount position.");
	}
	return;
}

void X2Mount::setHomingButton(X2GUIExchangeInterface* uiex, bool bEnable)
{
	uiex->setEnabled("pushButtonOK",bEnable);
	uiex->setEnabled("pushButtonCancel", bEnable);
	uiex->setEnabled("pushButton_syncNow", bEnable);
	uiex->setEnabled("pushButton_gotoPark", bEnable);
	uiex->setEnabled("pushButton_setCurrentPark", bEnable);
	if(bEnable)
		uiex->setText("pushButton_homeMount", "Home mount");
	else
		uiex->setText("pushButton_homeMount", "Abort");
}

void X2Mount::setParkingButton(X2GUIExchangeInterface* uiex, bool bEnable)
{
	uiex->setEnabled("pushButtonOK",bEnable);
	uiex->setEnabled("pushButtonCancel", bEnable);
	uiex->setEnabled("pushButton_syncNow", bEnable);
	uiex->setEnabled("pushButton_homeMount", bEnable);
	uiex->setEnabled("pushButton_setCurrentPark", bEnable);
	uiex->setEnabled("comboBox_parkPosition", bEnable);
	if(bEnable)
		uiex->setText("pushButton_gotoPark", "Goto park position and set in mount");
	else
		uiex->setText("pushButton_gotoPark", "Abort");
}

void X2Mount::getProgress(char &c, bool bReset)
{
	if(bReset) {
		m_nProgress_index = 0;
	}
	m_nProgress_index = m_nProgress_index % 4;
	c = m_svProgressState.at(m_nProgress_index);
	m_nProgress_index++;
}

// --- LinkInterface ---
int X2Mount::establishLink(void)
{
	int nErr;
	std::string sPortName;

	m_pMount->log("[establishLink] Called");
	X2MutexLocker ml(GetMutex());

	// get serial port device name
	getPortName(sPortName);

	nErr =  m_pMount->Connect(sPortName);
	if(nErr) {
		m_bLinked = false;
	}
	else {
		m_bLinked = true;
		// Sync guide rate from mount (ZWO reads actual hardware value during Connect)
		if(m_pMount->isZWOVariant()) {
			m_dZWOGuideRate = m_pMount->getZWOGuideRate();
			pushZWOLimitSettings();
		}
	}
	m_pMount->log("[establishLink] m_bLinked=" + std::string(m_bLinked ? "Yes" : "No") + " nErr=" + std::to_string(nErr));
	return nErr;
}

// Reads the ZWO limit settings from the INI. A group counts as configured only if every key is
// present and valid; old builds could save out-of-range values (e.g. height 8/8, see ZWO_TODO.md).
void X2Mount::readZWOLimitSettings()
{
	int nEnabled = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_ZWO_HEIGHT_ENABLED, -1);
	int nUpper = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_ZWO_HEIGHT_UPPER, -1);
	int nLower = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_ZWO_HEIGHT_LOWER, -1);
	m_bZWOHeightConfigured = (nEnabled == 0 || nEnabled == 1)
		&& nUpper >= ZWO_HEIGHT_UPPER_MIN && nUpper <= ZWO_HEIGHT_UPPER_MAX
		&& nLower >= ZWO_HEIGHT_LOWER_MIN && nLower <= ZWO_HEIGHT_LOWER_MAX;
	if(m_bZWOHeightConfigured) {
		m_bZWOHeightLimitsEnabled = (nEnabled == 1);
		m_nZWOHeightLimitUpper = nUpper;
		m_nZWOHeightLimitLower = nLower;
	}

	int nFlags = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_ZWO_MERIDIAN_TRACK, -1);
	int nLimit = m_pIniUtil->readInt(PARENT_KEY, CHILD_KEY_ZWO_MERIDIAN_SLEW, -999);
	m_bZWOMeridianConfigured = (nFlags == 0 || nFlags == 1 || nFlags == 10 || nFlags == 11)
		&& nLimit >= ZWO_MERIDIAN_LIMIT_MIN && nLimit <= ZWO_MERIDIAN_LIMIT_MAX;
	if(m_bZWOMeridianConfigured) {
		m_bZWOMeridianFlip = (nFlags >= 10);
		m_bZWOMeridianTrack = (nFlags % 10 == 1);
		m_nZWOMeridianLimit = nLimit;
	}

	if(m_nDebugLevel >= 2) {
		m_pMount->log("[readZWOLimitSettings] INI height enabled=" + std::to_string(nEnabled) + " upper=" + std::to_string(nUpper) + " lower=" + std::to_string(nLower) + " m_bZWOHeightConfigured=" + (m_bZWOHeightConfigured ? "Yes" : "No"));
		m_pMount->log("[readZWOLimitSettings] INI meridian flags=" + std::to_string(nFlags) + " limit=" + std::to_string(nLimit) + " m_bZWOMeridianConfigured=" + (m_bZWOMeridianConfigured ? "Yes" : "No"));
	}
}

// Called with the mutex held, after a successful Connect(). Settings only, no motion.
void X2Mount::pushZWOLimitSettings()
{
	if(m_nDebugLevel >= 2)
		m_pMount->log(std::string("[pushZWOLimitSettings] Called. height configured=") + (m_bZWOHeightConfigured ? "Yes" : "No") + " meridian configured=" + (m_bZWOMeridianConfigured ? "Yes" : "No"));

	if(m_bZWOHeightConfigured) {
		int nErr = m_pMount->setHeightLimits(m_bZWOHeightLimitsEnabled, m_nZWOHeightLimitUpper, m_nZWOHeightLimitLower);
		if(nErr && m_nDebugLevel >= 1)
			m_pMount->log("[pushZWOLimitSettings] setHeightLimits error " + std::to_string(nErr));
	}
	if(m_bZWOMeridianConfigured) {
		int nErr = m_pMount->setMeridianConfig(m_bZWOMeridianFlip, m_bZWOMeridianTrack, m_nZWOMeridianLimit);
		if(nErr && m_nDebugLevel >= 1)
			m_pMount->log("[pushZWOLimitSettings] setMeridianConfig error " + std::to_string(nErr));
	}
}

int X2Mount::terminateLink(void)
{
	int nErr = SB_OK;

	m_pMount->log("[terminateLink] Called");
	X2MutexLocker ml(GetMutex());

	nErr = m_pMount->Disconnect();
	m_bLinked = false;
	m_pMount->log("[terminateLink] m_bLinked -> false");

	return nErr;
}

bool X2Mount::isLinked(void) const
{
	return m_pMount->isConnected();
}

bool X2Mount::isEstablishLinkAbortable(void) const
{
	return false;
}

// --- AbstractDriverInfo ---

void	X2Mount::driverInfoDetailedInfo(BasicStringInterface& str) const
{
	if(m_nDebugLevel > 0)
		str = "OnStep X2 plugin by Rodolphe Pineau [DEBUG]";
	else
		str = "OnStep X2 plugin by Rodolphe Pineau";
}

double	X2Mount::driverInfoVersion(void) const
{
	return PLUGIN_VERSION;
}

void X2Mount::deviceInfoNameShort(BasicStringInterface& str) const
{
	if(m_bLinked) {
		str = "OnStep";
	}
	else
		str = "Not connected1";
}
void X2Mount::deviceInfoNameLong(BasicStringInterface& str) const
{
	str = "OnStep Mount";

}
void X2Mount::deviceInfoDetailedDescription(BasicStringInterface& str) const
{
	str = "OnStep mount";

}
void X2Mount::deviceInfoFirmwareVersion(BasicStringInterface& str)
{
	if(m_bLinked) {
		std::string sFirmware;
		X2MutexLocker ml(GetMutex());
		m_pMount->getFirmwareVersion(sFirmware);
		str = sFirmware.c_str();
	}
	else
		str = "Not connected";
}
void X2Mount::deviceInfoModel(BasicStringInterface& str)
{
	if(m_bLinked) {
		str = "OnStep";
	}
	else
		str = "Not connected";
}

// --- Common Mount specifics ---
int X2Mount::raDec(double& ra, double& dec, const bool& )
{
	int nErr = 0;

	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());

	// Get the RA and DEC from the mount
	nErr = m_pMount->getRaAndDec(ra, dec);
	if(nErr)
		nErr = ERR_CMDFAILED;

	return nErr;
}

int X2Mount::abort()
{
	int nErr = SB_OK;
	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());

	nErr = m_pMount->Abort();
	if(nErr) {
		nErr = ERR_CMDFAILED;
	}
	return nErr;
}

int X2Mount::startSlewTo(const double& dRa, const double& dDec)
{
	int nErr = SB_OK;

	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());
	nErr = m_pMount->startSlewTo(dRa, dDec);
	if(nErr) {
		return nErr;
	}

	return nErr;
}

int X2Mount::isCompleteSlewTo(bool& bComplete) const
{
	int nErr = SB_OK;
	if(!m_bLinked)
		return ERR_NOLINK;

	X2Mount* pMe = (X2Mount*)this;
	X2MutexLocker ml(pMe->GetMutex());
	nErr = pMe->m_pMount->isSlewToComplete(bComplete);
	return nErr;
}

int X2Mount::endSlewTo(void)
{
	return SB_OK;
}


int X2Mount::syncMount(const double& ra, const double& dec)
{
	int nErr = SB_OK;

	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());
	nErr = m_pMount->syncTo(ra, dec);
	if(nErr) {
		nErr = ERR_CMDFAILED;
	}
	return nErr;
}

bool X2Mount::isSynced(void)
{
	if(!m_bLinked)
		return false;

	X2MutexLocker ml(GetMutex());

	int nErr = m_pMount->isAligned(m_bSynced);
	if(nErr)
		m_pMount->log("isSynced: isAligned error");

	return m_bSynced;
}

// --- TrackingRatesInterface ---
int X2Mount::setTrackingRates(const bool& bSiderialTrackingOn, const bool& bIgnoreRates, const double& dRaRateArcSecPerSec, const double& dDecRateArcSecPerSec)
{
	int nErr = SB_OK;
	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());

	nErr = m_pMount->setTrackingRates(bSiderialTrackingOn, bIgnoreRates, dRaRateArcSecPerSec, dDecRateArcSecPerSec);

	return nErr;
}

int X2Mount::trackingRates(bool& bSiderialTrackingOn, double& dRaRateArcSecPerSec, double& dDecRateArcSecPerSec)
{
	int nErr = SB_OK;

	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());

	nErr = m_pMount->getTrackRates(bSiderialTrackingOn, dRaRateArcSecPerSec, dDecRateArcSecPerSec);
	if(nErr) {
		return ERR_CMDFAILED;
	}

	return nErr;
}

int X2Mount::siderealTrackingOn()
{
	int nErr = SB_OK;
	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());
	nErr = m_pMount->setTrackingRates(true, true, 0.0, 0.0);
	return nErr;
}

int X2Mount::trackingOff()
{
	int nErr = SB_OK;
	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());
	nErr = m_pMount->setTrackingRates(false, true, 0.0, 0.0);
	return nErr;
}

// --- NeedsRefractionInterface ---
bool X2Mount::needsRefactionAdjustments(void)
{

	if(!m_bLinked)
		return false;

	return true;
}

// --- Parking Interface ---
bool X2Mount::isParked(void)
{
	int nErr;

	if(!m_bLinked)
		return false;

	X2MutexLocker ml(GetMutex());
	nErr = m_pMount->getAtPark(m_bParked);
	if(nErr) {
		return false;
	}
	m_pMount->log("[isParked] m_bParked=" + std::string(m_bParked ? "Yes" : "No"));
	return m_bParked;
}

int X2Mount::startPark(const double& /*dAz*/, const double& /*dAlt*/)
{
	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());

	m_bParked = false;
	int nErr = m_pMount->gotoPark();
	if(nErr)
		nErr = ERR_CMDFAILED;
	return nErr;
}


int X2Mount::isCompletePark(bool& bComplete) const
{
	if(!m_bLinked)
		return ERR_NOLINK;

	X2Mount* pMe = (X2Mount*)this;
	X2MutexLocker ml(pMe->GetMutex());

	return pMe->m_pMount->isParkingComplete(bComplete);
}

int X2Mount::endPark(void)
{
	if(m_bLinked)
		m_pMount->finalizepark();
	return SB_OK;
}

int X2Mount::startUnpark(void)
{
	int nErr = SB_OK;
	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());
	nErr = m_pMount->unPark();
	if(nErr) {
		nErr = ERR_CMDFAILED;
	}

	return nErr;
}

/*!Called to monitor the unpark process.
 \param bComplete Set to true if the unpark is complete, otherwise set to false.
 */
int X2Mount::isCompleteUnpark(bool& bComplete) const
{
	int nErr = SB_OK;

	if(!m_bLinked)
		return ERR_NOLINK;

	X2Mount* pMe = (X2Mount*)this;

	X2MutexLocker ml(pMe ->GetMutex());
	bComplete = false;

	nErr = pMe->m_pMount->isUnparkDone(bComplete);

	if(bComplete) { // no longer parked.
		pMe->m_bParked = false;
	}
	else
		pMe->m_bParked = true;

	pMe->m_pMount->log("[isCompleteUnpark] bComplete=" + std::string(bComplete ? "Yes" : "No") + " m_bParked=" + std::string(pMe->m_bParked ? "Yes" : "No"));
	return nErr;
}

/*!Called once the unpark is complete.
 This is called once for every corresponding startUnpark() allowing software implementations of unpark.
 */
int X2Mount::endUnpark(void)
{
	return SB_OK;
}

// --- AsymmetricalEquatorialInterface ---

bool X2Mount::knowsBeyondThePole()
{
	return true;
}

int X2Mount::beyondThePole(bool& bYes) {
	int nErr = SB_OK;

	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());

	// “beyond the pole” =  “telescope west of the pier”,
	nErr = m_pMount->IsBeyondThePole(bYes);
	return nErr;
}


double X2Mount::flipHourAngle()
{
	double dHourAngle = 0.0;

	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());
	int nErr = m_pMount->getflipHourAngle(dHourAngle);
	if(nErr && m_nDebugLevel >= 1)
		m_pMount->log("[flipHourAngle] getflipHourAngle error " + std::to_string(nErr));
	// TSX polls this constantly: level 3 only.
	if(m_nDebugLevel >= 3)
		m_pMount->log("[flipHourAngle] dHourAngle=" + std::to_string(dHourAngle));

	return dHourAngle;
}

MountTypeInterface::Type X2Mount::mountType()
{
	return  MountTypeInterface::Symmetrical_Equatorial;
}

int X2Mount::gemLimits(double& dHoursEast, double& dHoursWest)
{
	int nErr = SB_OK;

	if(!m_bLinked)
		return ERR_NOLINK;

	X2MutexLocker ml(GetMutex());
	nErr = m_pMount->getLimits(dHoursEast, dHoursWest);
	if(nErr)
		return ERR_CMDFAILED;

	return nErr;
}

// --- SerialPortParams2Interface ---

void X2Mount::portName(BasicStringInterface& str) const
{
	std::string sPortName;
	getPortName(sPortName);

	str = sPortName.c_str();
}

void X2Mount::setPortName(const char* pszPort)
{
	if (m_pIniUtil)
		m_pIniUtil->writeString(PARENT_KEY, CHILD_KEY_PORT_NAME, pszPort);

}

void X2Mount::getPortName(std::string &sPortName) const
{
	sPortName.assign(DEF_PORT_NAME);

	if (m_pIniUtil) {
		char port[255];
		m_pIniUtil->readString(PARENT_KEY, CHILD_KEY_PORT_NAME, sPortName.c_str(), port, 255);
		sPortName.assign(port);
	}

}

// ---------------------------------------------------------------------------------------------
// Shared by the settings dialog and the REST API. Mutex must be held. Saves the group to the INI
// (the source of truth, pushed again at every connect) and sends it to the mount if linked.
// Returns INI write errors; mount errors are logged and reported through *pnMountErr.

int X2Mount::applyZWOHeightLimits(bool bEnabled, int nUpper, int nLower, const char *pszWho)
{
	int nErr = SB_OK;
	if(m_nDebugLevel >= 2)
		m_pMount->log(std::string("[") + pszWho + "] height limits: enabled " + std::to_string(m_bZWOHeightLimitsEnabled) + " -> " + std::to_string(bEnabled) + ", upper " + std::to_string(m_nZWOHeightLimitUpper) + " -> " + std::to_string(nUpper) + ", lower " + std::to_string(m_nZWOHeightLimitLower) + " -> " + std::to_string(nLower));
	m_bZWOHeightConfigured = true;
	m_bZWOHeightLimitsEnabled = bEnabled;
	m_nZWOHeightLimitUpper = nUpper;
	m_nZWOHeightLimitLower = nLower;
	nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_ZWO_HEIGHT_ENABLED, m_bZWOHeightLimitsEnabled ? 1 : 0);
	nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_ZWO_HEIGHT_UPPER, m_nZWOHeightLimitUpper);
	nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_ZWO_HEIGHT_LOWER, m_nZWOHeightLimitLower);
	if(m_bLinked) {
		int nSetErr = m_pMount->setHeightLimits(m_bZWOHeightLimitsEnabled, m_nZWOHeightLimitUpper, m_nZWOHeightLimitLower);
		if(nSetErr && m_nDebugLevel >= 1)
			m_pMount->log(std::string("[") + pszWho + "] setHeightLimits error " + std::to_string(nSetErr));
		m_nLastMountErr = nSetErr;
	}
	return nErr;
}

int X2Mount::applyZWOMeridian(bool bFlip, bool bTrack, int nLimit, const char *pszWho)
{
	int nErr = SB_OK;
	if(m_nDebugLevel >= 2)
		m_pMount->log(std::string("[") + pszWho + "] meridian: flip " + std::to_string(m_bZWOMeridianFlip) + " -> " + std::to_string(bFlip) + ", track " + std::to_string(m_bZWOMeridianTrack) + " -> " + std::to_string(bTrack) + ", limit " + std::to_string(m_nZWOMeridianLimit) + " -> " + std::to_string(nLimit));
	m_bZWOMeridianConfigured = true;
	m_bZWOMeridianFlip = bFlip;
	m_bZWOMeridianTrack = bTrack;
	m_nZWOMeridianLimit = nLimit;
	// INI keeps the old encoding: flags as a two-digit number (00/01/10/11).
	nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_ZWO_MERIDIAN_TRACK, (m_bZWOMeridianFlip ? 10 : 0) + (m_bZWOMeridianTrack ? 1 : 0));
	nErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_ZWO_MERIDIAN_SLEW, m_nZWOMeridianLimit);
	if(m_bLinked) {
		int nSetErr = m_pMount->setMeridianConfig(m_bZWOMeridianFlip, m_bZWOMeridianTrack, m_nZWOMeridianLimit);
		if(nSetErr && m_nDebugLevel >= 1)
			m_pMount->log(std::string("[") + pszWho + "] setMeridianConfig error " + std::to_string(nSetErr));
		m_nLastMountErr = nSetErr;
	}
	return nErr;
}

// ---------------------------------------------------------------------------------------------
// REST API (optional). Runs on its own thread; every handler takes the same mutex as TSX's calls.
//
//   GET   /api/v1/status     linked, tracking, RA/Dec, limits as the mount reports them
//   GET   /api/v1/settings   the plugin's settings (INI); token never included
//   PATCH /api/v1/settings   (POST works too) flat JSON, any subset of:
//         meridianFlip, meridianTrack (bool), meridianLimit (int, -15..15, the MOUNT's hour angle),
//         heightLimitsEnabled (bool), heightLimitUpper (60..90), heightLimitLower (0..30),
//         guideRate (0.1..0.9, x sidereal), debugLevel (0..3)
//       Everything is validated before anything is applied. Applied groups are saved to the INI
//       exactly like the dialog's OK, and sent to the mount when linked. The reply says, per group,
//       whether the mount accepted it.

void X2Mount::startRestServer()
{
	m_Rest.stop();
	m_sRestError.clear();
	if(!m_bRestEnabled)
		return;
	if(m_sRestToken.size() < 16) {
		m_sRestError = "no token (set one in the settings dialog)";
		m_pMount->log("[startRestServer] not started: " + m_sRestError);
		return;
	}
	Alpaca::ServerInfo info;
	info.serverName = "TheSkyX OnStep/ZWO mount";
	m_sRestError = m_Rest.start(m_sRestBind, m_nRestPort, m_sRestToken, &m_AlpacaDevice, info,
		[this](const std::string &s) { X2MutexLocker ml(GetMutex()); m_pMount->log(s); });
	if(m_sRestError.empty())
		m_pMount->log("[startRestServer] REST API on " + m_sRestBind + ":" + std::to_string(m_nRestPort));
	else
		m_pMount->log("[startRestServer] not started: " + m_sRestError);
}

static std::string jb(bool b) { return b ? "true" : "false"; }

std::string X2Mount::restSettingsJson()
{
	std::ostringstream o;
	o << "{\"zwo\":" << jb(m_pMount->isZWOVariant())
	  << ",\"meridianConfigured\":" << jb(m_bZWOMeridianConfigured)
	  << ",\"meridianFlip\":" << jb(m_bZWOMeridianFlip)
	  << ",\"meridianTrack\":" << jb(m_bZWOMeridianTrack)
	  << ",\"meridianLimit\":" << m_nZWOMeridianLimit
	  << ",\"heightConfigured\":" << jb(m_bZWOHeightConfigured)
	  << ",\"heightLimitsEnabled\":" << jb(m_bZWOHeightLimitsEnabled)
	  << ",\"heightLimitUpper\":" << m_nZWOHeightLimitUpper
	  << ",\"heightLimitLower\":" << m_nZWOHeightLimitLower
	  << ",\"guideRate\":" << m_dZWOGuideRate
	  << ",\"debugLevel\":" << m_nDebugLevel
	  << ",\"rest\":{\"bind\":\"" << RestServer::jsonEscape(m_sRestBind) << "\",\"port\":" << m_nRestPort << "}}";
	return o.str();
}

static bool parseBool(const std::string &v, bool &b)
{
	if(v == "true" || v == "1") { b = true; return true; }
	if(v == "false" || v == "0") { b = false; return true; }
	return false;
}

static bool parseInt(const std::string &v, int lo, int hi, int &n)
{
	char *end = nullptr;
	long l = strtol(v.c_str(), &end, 10);
	if(v.empty() || *end || l < lo || l > hi) return false;
	n = (int)l;
	return true;
}

static bool parseDouble(const std::string &v, double lo, double hi, double &d)
{
	char *end = nullptr;
	d = strtod(v.c_str(), &end);
	return !v.empty() && !*end && d >= lo && d <= hi;
}

RestResponse X2Mount::restPatchSettings(const std::string &sBody)
{
	RestResponse r;
	std::map<std::string, std::string> kv;
	std::string sErr;
	if(!RestServer::parseFlatJson(sBody, kv, sErr)) {
		r.status = 400;
		r.body = "{\"error\":\"" + RestServer::jsonEscape(sErr) + "\"}";
		return r;
	}
	// Validate everything first.
	bool bFlip = m_bZWOMeridianFlip, bTrack = m_bZWOMeridianTrack;
	int nLimit = m_nZWOMeridianLimit;
	bool bHEn = m_bZWOHeightLimitsEnabled;
	int nUp = m_nZWOHeightLimitUpper, nLo = m_nZWOHeightLimitLower;
	double dGuide = m_dZWOGuideRate;
	int nDebug = m_nDebugLevel;
	bool bMer = false, bHeight = false, bGuide = false, bDebug = false;
	for(auto &p : kv) {
		const std::string &k = p.first, &v = p.second;
		bool ok = true;
		if(k == "meridianFlip") { ok = parseBool(v, bFlip); bMer = true; }
		else if(k == "meridianTrack") { ok = parseBool(v, bTrack); bMer = true; }
		else if(k == "meridianLimit") { ok = parseInt(v, ZWO_MERIDIAN_LIMIT_MIN, ZWO_MERIDIAN_LIMIT_MAX, nLimit); bMer = true; }
		else if(k == "heightLimitsEnabled") { ok = parseBool(v, bHEn); bHeight = true; }
		else if(k == "heightLimitUpper") { ok = parseInt(v, ZWO_HEIGHT_UPPER_MIN, ZWO_HEIGHT_UPPER_MAX, nUp); bHeight = true; }
		else if(k == "heightLimitLower") { ok = parseInt(v, ZWO_HEIGHT_LOWER_MIN, ZWO_HEIGHT_LOWER_MAX, nLo); bHeight = true; }
		else if(k == "guideRate") { ok = parseDouble(v, 0.1, 0.9, dGuide); bGuide = true; }
		else if(k == "debugLevel") { ok = parseInt(v, 0, 3, nDebug); bDebug = true; }
		else {
			r.status = 400;
			r.body = "{\"error\":\"unknown setting '" + RestServer::jsonEscape(k) + "'\"}";
			return r;
		}
		if(!ok) {
			r.status = 400;
			r.body = "{\"error\":\"invalid value for '" + RestServer::jsonEscape(k) + "': " + RestServer::jsonEscape(v) + "\"}";
			return r;
		}
	}
	if((bMer || bHeight || bGuide) && !m_pMount->isZWOVariant()) {
		r.status = 409;
		r.body = "{\"error\":\"meridian, height and guide-rate settings exist only on the ZWO variant\"}";
		return r;
	}
	// Apply.
	std::ostringstream res;
	int nIniErr = SB_OK;
	bool bMountFailed = false;
	res << "{\"applied\":{";
	bool first = true;
	auto group = [&](const char *name, int nMountErr) {
		if(!first) res << ",";
		first = false;
		res << "\"" << name << "\":{\"sentToMount\":" << jb(m_bLinked) << ",\"mountError\":" << nMountErr << "}";
		if(nMountErr) bMountFailed = true;
	};
	if(bMer) {
		m_nLastMountErr = 0;
		nIniErr |= applyZWOMeridian(bFlip, bTrack, nLimit, "REST");
		group("meridian", m_nLastMountErr);
	}
	if(bHeight) {
		m_nLastMountErr = 0;
		nIniErr |= applyZWOHeightLimits(bHEn, nUp, nLo, "REST");
		group("height", m_nLastMountErr);
	}
	if(bGuide) {
		m_dZWOGuideRate = dGuide;
		m_pMount->setZWOGuideRate(m_dZWOGuideRate);
		nIniErr |= m_pIniUtil->writeDouble(PARENT_KEY, CHILD_KEY_ZWO_GUIDE_RATE, m_dZWOGuideRate);
		int nSetErr = m_bLinked ? m_pMount->setGuideRate(m_dZWOGuideRate) : 0;
		m_pMount->log("[REST] guide rate -> " + std::to_string(m_dZWOGuideRate) + " err " + std::to_string(nSetErr));
		group("guideRate", nSetErr);
	}
	if(bDebug) {
		m_nDebugLevel = nDebug;
		m_pMount->setDebugLevel(m_nDebugLevel);
		nIniErr |= m_pIniUtil->writeInt(PARENT_KEY, CHILD_KEY_DEBUG_LVL, m_nDebugLevel);
		group("debugLevel", 0);
	}
	res << "},\"iniError\":" << nIniErr << ",\"settings\":" << restSettingsJson() << "}";
	r.status = (bMountFailed || nIniErr) ? 502 : 200;
	r.body = res.str();
	return r;
}

std::string X2Mount::restStatusJson()
{
	std::ostringstream o;
	o << "{\"linked\":" << jb(m_bLinked) << ",\"zwo\":" << jb(m_pMount->isZWOVariant());
	if(m_bLinked && m_pMount->isZWOVariant()) {
		bool bF = false, bT = false;
		int nL = 0;
		int e3 = m_pMount->getMeridianConfig(bF, bT, nL);
		o << ",\"mountMeridian\":{\"flip\":" << jb(bF) << ",\"track\":" << jb(bT) << ",\"limit\":" << nL << ",\"error\":" << e3 << "}";
	}
	o << ",\"settings\":" << restSettingsJson() << "}";
	return o.str();
}

#pragma mark - Alpaca Telescope

std::string MountTelescope::driverVersion()
{
	char b[32];
	snprintf(b, sizeof b, "%.2f-alpaca", (double)PLUGIN_VERSION);
	return b;
}

bool MountTelescope::connected()
{
	return m_p->m_bLinked;
}

// zwo:getsettings -> JSON string {linked, zwo, mountMeridian (what the MOUNT reports), settings (plugin's saved copy)}
// zwo:setsettings (Parameters = JSON object, keys as in settings) -> same JSON after applying; validated first.
Alpaca::Reply MountTelescope::action(const std::string &sAction, const std::string &sParams)
{
	X2MutexLocker ml(m_p->GetMutex());
	if(sAction == "zwo:getsettings")
		return Alpaca::Reply::string(m_p->restStatusJson());
	if(sAction == "zwo:setsettings") {
		RestResponse r = m_p->restPatchSettings(sParams);
		if(r.status == 200)
			return Alpaca::Reply::string(m_p->restStatusJson());
		int e = r.status == 400 ? Alpaca::InvalidValue : r.status == 409 ? Alpaca::InvalidOperation : Alpaca::DriverError;
		return Alpaca::Reply::error(e, r.body);
	}
	return Alpaca::Reply::error(Alpaca::ActionNotImplemented, "unknown action " + sAction + " (zwo:getsettings, zwo:setsettings)");
}

Alpaca::Reply MountTelescope::member(const std::string &m, bool bPut, const Alpaca::Args &)
{
	if(bPut)
		return Alpaca::Reply::error(Alpaca::NotImplemented, m + ": TheSkyX drives this mount; only settings are writable (zwo:setsettings)");
	X2MutexLocker ml(m_p->GetMutex());
	if(m == "rightascension" || m == "declination" || m == "tracking" || m == "atpark") {
		if(!m_p->m_bLinked)
			return Alpaca::Reply::error(Alpaca::NotConnected, "mount not connected in TheSkyX");
		if(m == "tracking") {
			bool b = false;
			int e = m_p->m_pMount->isTrackingOn(b);
			return e ? Alpaca::Reply::error(Alpaca::DriverError, "mount error " + std::to_string(e)) : Alpaca::Reply::boolean(b);
		}
		if(m == "atpark") {
			bool b = false;
			int e = m_p->m_pMount->getAtPark(b);
			return e ? Alpaca::Reply::error(Alpaca::DriverError, "mount error " + std::to_string(e)) : Alpaca::Reply::boolean(b);
		}
		double dRa = 0, dDec = 0;
		int e = m_p->m_pMount->getRaAndDec(dRa, dDec);
		if(e)
			return Alpaca::Reply::error(Alpaca::DriverError, "mount error " + std::to_string(e));
		return Alpaca::Reply::number(m == "rightascension" ? dRa : dDec);
	}
	return Alpaca::Reply::error(Alpaca::NotImplemented, m + " is not implemented (TheSkyX drives this mount)");
}
