#include "RestServer.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <random>
#include <sstream>

#if defined(SB_LINUX_BUILD) || defined(SB_MAC_BUILD) || defined(__unix__) || defined(__APPLE__)
#define REST_POSIX 1
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

static const size_t MAX_HEADER = 16 * 1024;
static const size_t MAX_BODY = 64 * 1024;

std::string RestServer::jsonEscape(const std::string& s)
{
	std::string o;
	for (char c : s) {
		switch (c) {
			case '"': o += "\\\""; break;
			case '\\': o += "\\\\"; break;
			case '\n': o += "\\n"; break;
			case '\r': o += "\\r"; break;
			case '\t': o += "\\t"; break;
			default:
				if ((unsigned char)c < 0x20) {
					char b[8];
					snprintf(b, sizeof b, "\\u%04x", c);
					o += b;
				} else
					o += c;
		}
	}
	return o;
}

bool RestServer::parseFlatJson(const std::string& s, std::map<std::string, std::string>& out, std::string& sErr)
{
	size_t i = 0, n = s.size();
	auto ws = [&]() { while (i < n && isspace((unsigned char)s[i])) i++; };
	auto str = [&](std::string& v) -> bool {
		if (i >= n || s[i] != '"') return false;
		i++;
		while (i < n && s[i] != '"') {
			if (s[i] == '\\' && i + 1 < n) {
				i++;
				char c = s[i];
				v += (c == 'n') ? '\n' : (c == 't') ? '\t' : (c == 'r') ? '\r' : c;
			} else
				v += s[i];
			i++;
		}
		if (i >= n) return false;
		i++;
		return true;
	};
	ws();
	if (i >= n || s[i] != '{') { sErr = "expected a JSON object"; return false; }
	i++;
	ws();
	if (i < n && s[i] == '}') return true;
	while (i < n) {
		std::string k, v;
		ws();
		if (!str(k)) { sErr = "expected a quoted key"; return false; }
		ws();
		if (i >= n || s[i] != ':') { sErr = "expected ':' after \"" + k + "\""; return false; }
		i++;
		ws();
		if (i < n && s[i] == '"') {
			if (!str(v)) { sErr = "bad string for \"" + k + "\""; return false; }
		} else {
			while (i < n && s[i] != ',' && s[i] != '}' && !isspace((unsigned char)s[i])) {
				if (s[i] == '{' || s[i] == '[') { sErr = "nested values are not supported (\"" + k + "\")"; return false; }
				v += s[i++];
			}
			if (v.empty()) { sErr = "missing value for \"" + k + "\""; return false; }
		}
		out[k] = v;
		ws();
		if (i < n && s[i] == ',') { i++; continue; }
		if (i < n && s[i] == '}') return true;
		sErr = "expected ',' or '}'";
		return false;
	}
	sErr = "unterminated object";
	return false;
}

std::string RestServer::randomToken()
{
	unsigned char b[24];
	bool ok = false;
	std::ifstream f("/dev/urandom", std::ios::binary);
	if (f.read((char*)b, sizeof b)) ok = true;
	if (!ok) {
		std::random_device rd;
		for (auto& c : b) c = (unsigned char)rd();
	}
	static const char* hex = "0123456789abcdef";
	std::string t;
	for (unsigned char c : b) { t += hex[c >> 4]; t += hex[c & 15]; }
	return t;
}

bool RestServer::tokenEquals(const std::string& a, const std::string& b)
{
	unsigned char d = (unsigned char)(a.size() != b.size());
	size_t n = std::max(a.size(), b.size());
	for (size_t i = 0; i < n; i++)
		d |= (unsigned char)((i < a.size() ? a[i] : 0) ^ (i < b.size() ? b[i] : 0));
	return d == 0;
}

bool RestServer::base64Decode(const std::string& in, std::string& out)
{
	out.clear();
	int val = 0, bits = -8;
	for (char ch : in) {
		int d;
		if (ch >= 'A' && ch <= 'Z') d = ch - 'A';
		else if (ch >= 'a' && ch <= 'z') d = ch - 'a' + 26;
		else if (ch >= '0' && ch <= '9') d = ch - '0' + 52;
		else if (ch == '+' || ch == '-') d = 62;
		else if (ch == '/' || ch == '_') d = 63;
		else if (ch == '=' || ch == ' ' || ch == '\r' || ch == '\n') continue;
		else return false;
		val = (val << 6) | d;
		bits += 6;
		if (bits >= 0) {
			out += (char)((val >> bits) & 0xFF);
			bits -= 8;
		}
	}
	return true;
}

std::string RestServer::urlDecode(const std::string& s)
{
	std::string o;
	for (size_t i = 0; i < s.size(); i++) {
		if (s[i] == '+') o += ' ';
		else if (s[i] == '%' && i + 2 < s.size() && isxdigit((unsigned char)s[i + 1]) && isxdigit((unsigned char)s[i + 2])) {
			o += (char)strtol(s.substr(i + 1, 2).c_str(), nullptr, 16);
			i += 2;
		} else o += s[i];
	}
	return o;
}

std::map<std::string, std::string> RestServer::parseForm(const std::string& s)
{
	std::map<std::string, std::string> m;
	size_t i = 0;
	while (i <= s.size()) {
		size_t amp = s.find('&', i);
		if (amp == std::string::npos) amp = s.size();
		std::string kv = s.substr(i, amp - i);
		if (!kv.empty()) {
			size_t eq = kv.find('=');
			std::string k = urlDecode(kv.substr(0, eq)), v = eq == std::string::npos ? "" : urlDecode(kv.substr(eq + 1));
			for (auto& ch : k) ch = (char)tolower((unsigned char)ch);
			m[k] = v;
		}
		i = amp + 1;
	}
	return m;
}

bool RestServer::authorized(const std::string& sAuth, const std::string& sToken)
{
	if (sAuth.compare(0, 7, "Bearer ") == 0)
		return tokenEquals(sAuth.substr(7), sToken);
	if (sAuth.compare(0, 6, "Basic ") == 0) {
		std::string dec;
		if (!base64Decode(sAuth.substr(6), dec))
			return false;
		size_t c = dec.find(':');
		return c != std::string::npos && tokenEquals(dec.substr(c + 1), sToken);
	}
	return false;
}

#ifndef REST_POSIX

std::string RestServer::start(const std::string&, int, const std::string&, Handler, Logger, PublicPath)
{
	return "REST server is not supported on this platform";
}
void RestServer::stop() {}
void RestServer::run(int) {}
void RestServer::serveClient(int) {}

#else

std::string RestServer::start(const std::string& sBind, int nPort, const std::string& sToken, Handler handler, Logger logger,
                              PublicPath publicPath)
{
	stop();
	if (sToken.size() < 16)
		return "token must be at least 16 characters";
	if (nPort < 1 || nPort > 65535)
		return "invalid port";
	int fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0)
		return std::string("socket: ") + strerror(errno);
	int one = 1;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
	fcntl(fd, F_SETFD, FD_CLOEXEC);
	sockaddr_in a;
	memset(&a, 0, sizeof a);
	a.sin_family = AF_INET;
	a.sin_port = htons((uint16_t)nPort);
	if (inet_pton(AF_INET, sBind.empty() ? "127.0.0.1" : sBind.c_str(), &a.sin_addr) != 1) {
		close(fd);
		return "invalid bind address '" + sBind + "' (IPv4 only)";
	}
	if (bind(fd, (sockaddr*)&a, sizeof a) < 0 || listen(fd, 8) < 0) {
		std::string e = strerror(errno);
		close(fd);
		return "bind " + (sBind.empty() ? std::string("127.0.0.1") : sBind) + ":" + std::to_string(nPort) + ": " + e;
	}
	m_nPort = nPort;
	m_sToken = sToken;
	m_Handler = handler;
	m_Logger = logger;
	m_PublicPath = publicPath;
	m_bStop = false;
	m_bRunning = true;
	m_Thread = std::thread(&RestServer::run, this, fd);
	return "";
}

void RestServer::stop()
{
	if (m_Thread.joinable()) {
		m_bStop = true;
		m_Thread.join();
	}
	m_bRunning = false;
}

void RestServer::run(int fd)
{
	while (!m_bStop) {
		pollfd p = {fd, POLLIN, 0};
		int r = poll(&p, 1, 300);
		if (r <= 0)
			continue;
		int cfd = accept(fd, nullptr, nullptr);
		if (cfd < 0)
			continue;
		fcntl(cfd, F_SETFD, FD_CLOEXEC);
		serveClient(cfd);
		close(cfd);
	}
	close(fd);
	m_bRunning = false;
}

static bool readSome(int cfd, std::string& buf, int timeoutMs)
{
	pollfd p = {cfd, POLLIN, 0};
	if (poll(&p, 1, timeoutMs) <= 0)
		return false;
	char tmp[4096];
	ssize_t n = recv(cfd, tmp, sizeof tmp, 0);
	if (n <= 0)
		return false;
	buf.append(tmp, (size_t)n);
	return true;
}

static void sendAll(int cfd, const std::string& s)
{
	size_t off = 0;
	while (off < s.size()) {
#ifdef MSG_NOSIGNAL
		ssize_t n = send(cfd, s.data() + off, s.size() - off, MSG_NOSIGNAL);
#else
		ssize_t n = send(cfd, s.data() + off, s.size() - off, 0);
#endif
		if (n <= 0)
			return;
		off += (size_t)n;
	}
}

static const char* reason(int code)
{
	switch (code) {
		case 200: return "OK";
		case 400: return "Bad Request";
		case 401: return "Unauthorized";
		case 404: return "Not Found";
		case 405: return "Method Not Allowed";
		case 409: return "Conflict";
		case 413: return "Payload Too Large";
		case 500: return "Internal Server Error";
		case 502: return "Bad Gateway";
		default: return "Status";
	}
}

void RestServer::serveClient(int cfd)
{
	RestResponse resp;
	std::string buf;
	size_t hdrEnd = std::string::npos;
	while ((hdrEnd = buf.find("\r\n\r\n")) == std::string::npos) {
		if (buf.size() > MAX_HEADER || !readSome(cfd, buf, 5000))
			return;
	}
	RestRequest req;
	std::istringstream hs(buf.substr(0, hdrEnd));
	std::string line;
	std::getline(hs, line);
	{
		std::istringstream ls(line);
		ls >> req.method >> req.path;
		size_t q = req.path.find('?');
		if (q != std::string::npos) {
			req.query = req.path.substr(q + 1);
			req.path.resize(q);
		}
	}
	while (std::getline(hs, line)) {
		if (!line.empty() && line.back() == '\r') line.pop_back();
		size_t c = line.find(':');
		if (c == std::string::npos) continue;
		std::string k = line.substr(0, c), v = line.substr(c + 1);
		for (auto& ch : k) ch = (char)tolower((unsigned char)ch);
		size_t b = v.find_first_not_of(" \t");
		req.headers[k] = (b == std::string::npos) ? "" : v.substr(b);
	}
	size_t nLen = 0;
	if (req.headers.count("content-length"))
		nLen = (size_t)strtoul(req.headers["content-length"].c_str(), nullptr, 10);
	if (nLen > MAX_BODY) {
		resp.status = 413;
		resp.contentType = "text/plain";
		resp.body = "body too large";
	} else {
		req.body = buf.substr(hdrEnd + 4);
		while (req.body.size() < nLen)
			if (!readSome(cfd, req.body, 5000))
				return;
		req.body.resize(nLen);
		bool bPublic = m_PublicPath && m_PublicPath(req.path);
		if (!bPublic && !authorized(req.headers["authorization"], m_sToken)) {
			resp.status = 401;
			resp.contentType = "text/plain";
			resp.body = "missing or wrong token (Authorization: Bearer <token>, or Basic with the token as the password)";
			if (m_Logger) m_Logger("[RestServer] rejected " + req.method + " " + req.path + ": bad token");
		} else {
			try {
				resp = m_Handler(req);
			} catch (const std::exception& e) {
				resp.status = 500;
				resp.contentType = "text/plain";
				resp.body = e.what();
			}
		}
	}
	std::ostringstream o;
	o << "HTTP/1.1 " << resp.status << " " << reason(resp.status) << "\r\n"
	  << "Content-Type: " << resp.contentType << "\r\nContent-Length: " << resp.body.size() << "\r\nConnection: close\r\n";
	if (resp.status == 401)
		o << "WWW-Authenticate: Basic realm=\"alpaca\"\r\n";
	o << "\r\n" << resp.body;
	sendAll(cfd, o.str());
}

#endif
