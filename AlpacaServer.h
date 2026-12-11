// ASCOM Alpaca Device API v1 + Management API on top of RestServer, for TheSkyX X2 plugins.
// Canonical copy: tsx-ekos-bridge/x2/alpaca (plugins vendor RestServer.* and AlpacaServer.*).
// Spec and conventions (auth extension, action naming, per-driver maps): tsx-ekos-bridge/docs/DEVICE-API.md.
//
// A plugin implements one AlpacaDevice and hands it to AlpacaServer::start(). The server does routing,
// parameter parsing (GET query / PUT form body, names case-insensitive), transaction ids, the common members
// (name, description, driverinfo, driverversion, interfaceversion, connected, connect, disconnect, connecting,
// supportedactions, action, devicestate, command*) and the management endpoints. Everything device-specific
// goes through AlpacaDevice::member(). Calls arrive on the server thread: the device does its own locking.
#pragma once

#include "RestServer.h"

#include <atomic>
#include <map>
#include <string>
#include <vector>

namespace Alpaca {

enum Error {
	OK = 0,
	NotImplemented = 0x400,
	InvalidValue = 0x401,
	ValueNotSet = 0x402,
	NotConnected = 0x407,
	InvalidWhileParked = 0x408,
	InvalidWhileSlaved = 0x409,
	InvalidOperation = 0x40B,
	ActionNotImplemented = 0x40C,
	OperationCancelled = 0x40E,
	DriverError = 0x500,          // 0x500..0xFFF: driver-specific
};

struct Reply {
	int err = OK;
	std::string msg;
	std::string value;            // raw JSON for "Value"; empty = no Value field (method calls)
	int http = 200;               // 400 = request not understood (bad device/method/missing parameter)

	static Reply ok() { return Reply(); }
	static Reply json(const std::string& j) { Reply r; r.value = j; return r; }
	static Reply boolean(bool b) { return json(b ? "true" : "false"); }
	static Reply integer(long long n) { return json(std::to_string(n)); }
	static Reply number(double d);
	static Reply string(const std::string& s) { return json("\"" + RestServer::jsonEscape(s) + "\""); }
	static Reply strings(const std::vector<std::string>& v);
	static Reply error(int e, const std::string& m) { Reply r; r.err = e; r.msg = m; return r; }
	static Reply badRequest(const std::string& m) { Reply r; r.http = 400; r.msg = m; return r; }
};

// Request parameters with lower-cased names.
class Args {
public:
	explicit Args(std::map<std::string, std::string> m) : m_(std::move(m)) {}
	bool has(const std::string& lcName) const { return m_.count(lcName) != 0; }
	std::string str(const std::string& lcName) const { auto i = m_.find(lcName); return i == m_.end() ? "" : i->second; }
	bool getInt(const std::string& lcName, long long& n) const;
	bool getDouble(const std::string& lcName, double& d) const;
	bool getBool(const std::string& lcName, bool& b) const;   // "true"/"false", any case
private:
	std::map<std::string, std::string> m_;
};

class Device {
public:
	virtual ~Device() {}
	virtual std::string deviceType() const = 0;        // lower case: "switch", "telescope", ...
	virtual std::string displayType() const = 0;       // as in configureddevices: "Switch", "Telescope", ...
	virtual std::string name() = 0;
	virtual std::string description() = 0;
	virtual std::string driverInfo() = 0;
	virtual std::string driverVersion() = 0;
	virtual int interfaceVersion() = 0;
	virtual std::string uniqueId() = 0;
	virtual bool connected() = 0;
	// TheSkyX owns the device's connection; by default Alpaca clients may not change it.
	virtual Reply setConnected(bool) { return Reply::error(InvalidOperation, "connect/disconnect the device in TheSkyX"); }
	virtual std::vector<std::string> supportedActions() { return {}; }
	virtual Reply action(const std::string& sAction, const std::string&) {
		return Reply::error(ActionNotImplemented, "action not implemented: " + sAction);
	}
	virtual Reply deviceState() { return Reply::json("[]"); }
	// Device-specific member (method lower case). Return NotImplemented for unsupported members.
	virtual Reply member(const std::string& method, bool bPut, const Args& args) = 0;
};

struct ServerInfo {
	std::string serverName = "TheSkyX X2 plugin";
	std::string manufacturer = "tsx-ekos-bridge";
	std::string manufacturerVersion = "1";
	std::string location = "";
};

class Server {
public:
	~Server() { stop(); }
	// "" on success, else an error. One device, number 0. Management endpoints need no token; the device API does.
	std::string start(const std::string& sBind, int nPort, const std::string& sToken, Device* pDevice,
	                  const ServerInfo& info, RestServer::Logger logger);
	void stop() { m_Rest.stop(); }
	bool running() const { return m_Rest.running(); }
	int port() const { return m_Rest.port(); }

	// Exposed for tests: route one request (auth already checked).
	RestResponse handle(const RestRequest& req);

	// JSON helper for building objects/arrays of DeviceState entries.
	static std::string stateEntry(const std::string& name, const std::string& rawJsonValue);

private:
	RestResponse envelope(const Reply& r, unsigned long nClientTxn);
	Reply common(const std::string& method, bool bPut, const Args& args, bool& bHandled);

	RestServer m_Rest;
	Device* m_pDevice = nullptr;
	ServerInfo m_Info;
	RestServer::Logger m_Logger;
	std::atomic<unsigned long> m_nServerTxn{0};
};

}  // namespace Alpaca
