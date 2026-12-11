// Minimal HTTP/1.1 server: the transport under AlpacaServer (x2/alpaca in tsx-ekos-bridge is the canonical copy;
// plugins vendor it). One background thread, blocking sockets with poll() timeouts, one request per connection.
// Token auth (see docs/DEVICE-API.md): "Authorization: Bearer <token>" or HTTP Basic with the token as the password.
// Paths for which publicPath() returns true skip auth. Binds to 127.0.0.1 unless configured otherwise.
// Linux and macOS only; on Windows start() fails with "not supported".
#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <string>
#include <thread>

struct RestRequest {
	std::string method;      // GET, POST, PATCH, ...
	std::string path;        // without query string
	std::string query;       // raw query string (after '?'), not decoded
	std::map<std::string, std::string> headers;   // lower-case names
	std::string body;
};

struct RestResponse {
	int status = 200;
	std::string body;        // JSON unless contentType says otherwise
	std::string contentType = "application/json";
};

class RestServer {
public:
	typedef std::function<RestResponse(const RestRequest&)> Handler;
	typedef std::function<void(const std::string&)> Logger;
	typedef std::function<bool(const std::string&)> PublicPath;   // true = no auth for this path

	RestServer() {}
	~RestServer() { stop(); }

	// Returns "" on success, else an error message. Restarts if already running.
	std::string start(const std::string& sBind, int nPort, const std::string& sToken, Handler handler, Logger logger,
	                  PublicPath publicPath = nullptr);
	void stop();
	bool running() const { return m_bRunning; }
	int port() const { return m_nPort; }

	// Helpers shared with the handler code.
	static std::string jsonEscape(const std::string& s);
	// Parse a flat JSON object {"k": number|true|false|"string", ...} into raw value strings (strings unquoted).
	// Returns false on malformed input. Nested objects/arrays are rejected.
	static bool parseFlatJson(const std::string& s, std::map<std::string, std::string>& out, std::string& sErr);
	static std::string randomToken();
	static bool tokenEquals(const std::string& a, const std::string& b);   // constant time
	static bool base64Decode(const std::string& in, std::string& out);
	static std::string urlDecode(const std::string& s);                  // '+' -> ' ', %XX
	// "a=1&B=x" -> {"a":"1","b":"x"}: names lower-cased (Alpaca parameter names are case-insensitive).
	static std::map<std::string, std::string> parseForm(const std::string& s);
	// true if the Authorization header carries sToken (Bearer, or Basic with it as the password)
	static bool authorized(const std::string& sAuthHeader, const std::string& sToken);

private:
	void run(int fd);
	void serveClient(int cfd);

	std::thread m_Thread;
	std::atomic<bool> m_bStop{false};
	std::atomic<bool> m_bRunning{false};
	int m_nPort = 0;
	std::string m_sToken;
	Handler m_Handler;
	Logger m_Logger;
	PublicPath m_PublicPath;
};
