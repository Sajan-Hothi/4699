
#ifndef SERVER_H
#define SERVER_H
#include <string>
#include <vector>
#include <mutex>
#include <thread>
#include <opencv2/opencv.hpp>

class CServer
{
public:
    CServer();
    ~CServer();

    bool start(int port = 4618);
    void run();
    void stop();
    void get_cmd(std::vector<std::string>& cmds);
    void send_string(const std::string& msg);
    void send_image(cv::Mat& frame);

private:
    int  _server_fd;
    int  _client_fd;
    bool _running;

    std::vector<std::string> _cmds;
    std::mutex               _cmd_mutex;
    std::mutex               _client_mutex;
    std::thread              _accept_thread;
};
#endif
