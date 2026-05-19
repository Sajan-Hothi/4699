
#include "Server.h"
#include <iostream>
#include <unistd.h>
#include <arpa/inet.h>
#include <cstring>
#include <sys/socket.h>

CServer::CServer()
    : _server_fd(-1), _client_fd(-1), _running(false) {}

CServer::~CServer() { stop(); }

bool CServer::start(int port)
{
    int opt = 1;
    _server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (_server_fd < 0) { perror("socket failed"); return false; }

    setsockopt(_server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in address{};
    address.sin_family      = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port        = htons(port);

    if (bind(_server_fd, (sockaddr*)&address, sizeof(address)) < 0) {
        perror("bind failed"); return false;
    }
    if (listen(_server_fd, 3) < 0) {
        perror("listen failed"); return false;
    }

    std::cout << "Server listening on port " << port << std::endl;

    // Accept in background so both servers start listening simultaneously
    _accept_thread = std::thread([this, port]() {
        sockaddr_in addr{};
        socklen_t addrlen = sizeof(addr);
        int fd = accept(_server_fd, (sockaddr*)&addr, &addrlen);
        if (fd < 0) {
            if (_server_fd >= 0) perror("accept failed");
            return;
        }
        std::cout << "Client connected on port " << port << std::endl;
        {
            std::lock_guard<std::mutex> lk(_client_mutex);
            _client_fd = fd;
        }
        _running = true;
    });

    return true;
}

void CServer::run()
{
    // Wait for accept thread to finish before reading
    if (_accept_thread.joinable()) _accept_thread.join();

    char buf[1024];
    std::string partial;

    while (_running) {
        memset(buf, 0, sizeof(buf));
        int n = read(_client_fd, buf, sizeof(buf) - 1);

        if (n > 0) {
            partial += std::string(buf, n);

            // Split on newlines — handles multiple commands arriving in one read()
            size_t pos;
            while ((pos = partial.find('\n')) != std::string::npos) {
                std::string cmd = partial.substr(0, pos);
                partial.erase(0, pos + 1);
                if (!cmd.empty() && cmd.back() == '\r') cmd.pop_back();
                if (!cmd.empty()) {
                    std::lock_guard<std::mutex> lk(_cmd_mutex);
                    _cmds.push_back(cmd);
                    std::cout << "Received: " << cmd << std::endl;
                }
            }
        } else if (n == 0) {
            std::cout << "Client disconnected.\n";
            _running = false;
        }
    }
}

void CServer::get_cmd(std::vector<std::string>& cmds)
{
    std::lock_guard<std::mutex> lk(_cmd_mutex);
    cmds = _cmds;
    _cmds.clear();
}

void CServer::send_string(const std::string& msg)
{
    std::lock_guard<std::mutex> lk(_client_mutex);
    if (_client_fd >= 0)
        send(_client_fd, msg.c_str(), msg.size(), MSG_NOSIGNAL);
}

void CServer::send_image(cv::Mat& frame)
{
    std::lock_guard<std::mutex> lk(_client_mutex);
    if (_client_fd < 0 || frame.empty()) return;

    std::vector<uchar> buf;
    std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 30};
    cv::imencode(".jpg", frame, buf, params);

    int size = (int)buf.size();

    // MSG_NOSIGNAL prevents SIGPIPE crash if PC disconnects mid-send
    if (send(_client_fd, (char*)&size, sizeof(int), MSG_NOSIGNAL) < 0 ||
        send(_client_fd, buf.data(), size, MSG_NOSIGNAL) < 0) {
        std::cout << "Image send failed, client disconnected.\n";
        close(_client_fd);
        _client_fd = -1;
        _running   = false;
    }
}

void CServer::stop()
{
    _running = false;
    if (_client_fd >= 0) { close(_client_fd); _client_fd = -1; }
    if (_server_fd >= 0) { close(_server_fd); _server_fd = -1; }
    if (_accept_thread.joinable()) _accept_thread.join();
}
