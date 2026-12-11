#include "AlpacaServer.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace Alpaca {

Reply Reply::number(double d)
{
	if (!std::isfinite(d))
		return error(ValueNotSet, "value not available");
	char b[64];
	snprintf(b, sizeof b, "%.10g", d);
	return json(b);
}

Reply Reply::strings(const std::vector<std::string>& v)
{
	std::string j = "[";
	for (size_t i = 0; i < v.size(); i++)
		j += (i ? ",\"" : "\"") + RestServer::jsonEscape(v[i]) + "\"";
	return json(j + "]");
}

bool Args::getInt(const std::string& k, long long& n) const
{
	auto i = m_.find(k);
	if (i == m_.end() || i->second.empty()) return false;
	char* end = nullptr;
	n = strtoll(i->second.c_str(), &end, 10);
	return end && *end == 0;
}

bool Args::getDouble(const std::string& k, double& d) const
{
	auto i = m_.find(k);
	if (i == m_.end() || i->second.empty()) return false;
	char* end = nullptr;
	d = strtod(i->second.c_str(), &end);
	return end && *end == 0 && std::isfinite(d);
}

bool Args::getBool(const std::string& k, bool& b) const
{
	auto i = m_.find(k);
	if (i == m_.end()) return false;
	std::string v = i->second;
	for (auto& c : v) c = (char)tolower((unsigned char)c);
	if (v == "true") { b = true; return true; }
	if (v == "false") { b = false; return true; }
	return false;
}

std::string Server::stateEntry(const std::string& name, const std::string& raw)
{
	return "{\"Name\":\"" + RestServer::jsonEscape(name) + "\",\"Value\":" + raw + "}";
}

std::string Server::start(const std::string& sBind, int nPort, const std::string& sToken, Device* pDevice,
                          const ServerInfo& info, RestServer::Logger logger)
{
	stop();
	m_pDevice = pDevice;
	m_Info = info;
	m_Logger = logger;
	return m_Rest.start(sBind, nPort, sToken, [this](const RestRequest& r) { return handle(r); }, logger,
	                    [](const std::string& p) { return p.compare(0, 12, "/management/") == 0; });
}

RestResponse Server::envelope(const Reply& r, unsigned long nClientTxn)
{
	RestResponse out;
	if (r.http != 200) {
		out.status = r.http;
		out.contentType = "text/plain";
		out.body = r.msg;
		return out;
	}
	unsigned long nServer = ++m_nServerTxn;
	std::ostringstream o;
	o << "{";
	if (!r.value.empty())
		o << "\"Value\":" << r.value << ",";
	o << "\"ClientTransactionID\":" << nClientTxn << ",\"ServerTransactionID\":" << nServer
	  << ",\"ErrorNumber\":" << r.err << ",\"ErrorMessage\":\"" << RestServer::jsonEscape(r.err ? r.msg : "") << "\"}";
	out.body = o.str();
	return out;
}

Reply Server::common(const std::string& m, bool bPut, const Args& a, bool& bHandled)
{
	bHandled = true;
	Device& d = *m_pDevice;
	if (!bPut) {
		if (m == "name") return Reply::string(d.name());
		if (m == "description") return Reply::string(d.description());
		if (m == "driverinfo") return Reply::string(d.driverInfo());
		if (m == "driverversion") return Reply::string(d.driverVersion());
		if (m == "interfaceversion") return Reply::integer(d.interfaceVersion());
		if (m == "connected") return Reply::boolean(d.connected());
		if (m == "connecting") return Reply::boolean(false);
		if (m == "supportedactions") return Reply::strings(d.supportedActions());
		if (m == "devicestate") return d.deviceState();
	} else {
		if (m == "connected") {
			bool b;
			if (!a.getBool("connected", b)) return Reply::badRequest("Connected must be true or false");
			return d.setConnected(b);
		}
		if (m == "connect") return d.setConnected(true);
		if (m == "disconnect") return d.setConnected(false);
		if (m == "action") {
			if (!a.has("action")) return Reply::badRequest("missing Action");
			std::string sAction = a.str("action");
			for (auto& c : sAction) c = (char)tolower((unsigned char)c);
			return d.action(sAction, a.str("parameters"));
		}
		if (m == "commandblind" || m == "commandbool" || m == "commandstring")
			return Reply::error(NotImplemented, m + " is not implemented");
	}
	bHandled = false;
	return Reply();
}

RestResponse Server::handle(const RestRequest& req)
{
	const bool bPut = (req.method == "PUT");
	if (req.method != "GET" && !bPut) {
		RestResponse r;
		r.status = 400;
		r.contentType = "text/plain";
		r.body = "Alpaca uses GET and PUT";
		return r;
	}
	Args args(RestServer::parseForm(bPut ? req.body : req.query));
	long long nTxn = 0;
	if (!args.getInt("clienttransactionid", nTxn) || nTxn < 0)
		nTxn = 0;

	// Management API
	if (req.path == "/management/apiversions" && !bPut)
		return envelope(Reply::json("[1]"), (unsigned long)nTxn);
	if (req.path == "/management/v1/description" && !bPut) {
		std::string j = "{\"ServerName\":\"" + RestServer::jsonEscape(m_Info.serverName) +
		                "\",\"Manufacturer\":\"" + RestServer::jsonEscape(m_Info.manufacturer) +
		                "\",\"ManufacturerVersion\":\"" + RestServer::jsonEscape(m_Info.manufacturerVersion) +
		                "\",\"Location\":\"" + RestServer::jsonEscape(m_Info.location) + "\"}";
		return envelope(Reply::json(j), (unsigned long)nTxn);
	}
	if (req.path == "/management/v1/configureddevices" && !bPut) {
		std::string j = "[";
		if (m_pDevice)
			j += "{\"DeviceName\":\"" + RestServer::jsonEscape(m_pDevice->name()) + "\",\"DeviceType\":\"" +
			     m_pDevice->displayType() + "\",\"DeviceNumber\":0,\"UniqueID\":\"" +
			     RestServer::jsonEscape(m_pDevice->uniqueId()) + "\"}";
		return envelope(Reply::json(j + "]"), (unsigned long)nTxn);
	}

	// Device API: /api/v1/{type}/{number}/{method}
	const std::string pre = "/api/v1/";
	if (!m_pDevice || req.path.compare(0, pre.size(), pre) != 0)
		return envelope(Reply::badRequest("unknown path " + req.path), 0);
	std::string rest = req.path.substr(pre.size());
	size_t s1 = rest.find('/'), s2 = s1 == std::string::npos ? s1 : rest.find('/', s1 + 1);
	if (s2 == std::string::npos || rest.find('/', s2 + 1) != std::string::npos)
		return envelope(Reply::badRequest("expected /api/v1/{device_type}/{device_number}/{method}"), 0);
	std::string sType = rest.substr(0, s1), sNum = rest.substr(s1 + 1, s2 - s1 - 1), sMethod = rest.substr(s2 + 1);
	if (sType != m_pDevice->deviceType() || sNum != "0")
		return envelope(Reply::badRequest("no such device: " + sType + "/" + sNum +
		                                  " (this server has " + m_pDevice->deviceType() + "/0)"), 0);
	bool bHandled = false;
	Reply r = common(sMethod, bPut, args, bHandled);
	if (!bHandled)
		r = m_pDevice->member(sMethod, bPut, args);
	if (m_Logger && bPut)
		m_Logger("[Alpaca] PUT " + req.path + " " + req.body + " -> " + std::to_string(r.err) +
		         (r.err ? " " + r.msg : ""));
	return envelope(r, (unsigned long)nTxn);
}

}  // namespace Alpaca
