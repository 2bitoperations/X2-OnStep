// Minimal HTTP/1.1 REST server for runtime control of the mount plugin (optional; off by default).
// One background thread, blocking sockets with poll() timeouts, one request per connection.
// Bearer-token auth on every request; binds to 127.0.0.1 unless configured otherwise.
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
	std::map<std::string, std::string> headers;   // lower-case names
	std::string body;
};

struct RestResponse {
	int status = 200;
	std::string body;        // JSON
};

class RestServer {
public:
	typedef std::function<RestResponse(const RestRequest&)> Handler;
	typedef std::function<void(const std::string&)> Logger;

	RestServer() {}
	~RestServer() { stop(); }

	// Returns "" on success, else an error message. Restarts if already running.
	std::string start(const std::string& sBind, int nPort, const std::string& sToken, Handler handler, Logger logger);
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
};
