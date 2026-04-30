#include <iostream>
#include <string>
#include <vector>
#include <thread>
#include <atomic>

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include "opencv2/opencv.hpp"

#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "opencv_world4100d.lib") // Debug

std::atomic<bool> running(true);

// ---------- CONNECT ----------
SOCKET connect_to_pi(std::string ip, int port)
{
    SOCKET sock = socket(AF_INET, SOCK_STREAM, 0);

    sockaddr_in server_addr;
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port);
    inet_pton(AF_INET, ip.c_str(), &server_addr.sin_addr);

    std::cout << "Connecting to Pi on port " << port << "...\n";

    if (connect(sock, (sockaddr*)&server_addr, sizeof(server_addr)) < 0)
    {
        std::cout << "Connection failed on port " << port << "\n";
        return INVALID_SOCKET;
    }

    std::cout << "Connected on port " << port << "\n";
    return sock;
}

// ---------- CAMERA THREAD ----------
void camera_thread(SOCKET cam_sock)
{
    while (running)
    {
        int img_size = 0;
        int bytes = recv(cam_sock, (char*)&img_size, sizeof(int), 0);

        if (bytes <= 0)
        {
            std::cout << "Camera disconnected\n";
            running = false;
            break;
        }

        if (img_size <= 0 || img_size > 10000000)
        {
            std::cout << "Bad image size\n";
            running = false;
            break;
        }

        std::vector<uchar> buffer(img_size);

        int total = 0;
        while (total < img_size && running)
        {
            int r = recv(cam_sock, (char*)buffer.data() + total, img_size - total, 0);
            if (r <= 0)
            {
                running = false;
                break;
            }
            total += r;
        }

        if (!running) break;

        cv::Mat frame = cv::imdecode(buffer, cv::IMREAD_COLOR);

        if (!frame.empty())
            cv::imshow("Forklift Camera Feed", frame);

        cv::waitKey(1);
    }
}

// ---------- MAIN ----------
int main()
{
    std::string pi_ip = "192.168.137.219"; // change if needed

    WSADATA wsaData;
    WSAStartup(MAKEWORD(2, 2), &wsaData);

    SOCKET cmd_sock = connect_to_pi(pi_ip, 4618);
    if (cmd_sock == INVALID_SOCKET) return -1;

    SOCKET cam_sock = connect_to_pi(pi_ip, 4619);
    if (cam_sock == INVALID_SOCKET) return -1;

    std::thread camThread(camera_thread, cam_sock);

    std::cout << "Controls:\n";
    std::cout << "WASD = drive\nU/J/K = fork\nQ = quit\n";

    while (running)
    {
        char cmd = 0;

        // ----- DRIVE -----
        if (GetAsyncKeyState('W') & 0x8000) cmd = 'w';
        else if (GetAsyncKeyState('A') & 0x8000) cmd = 'a';
        else if (GetAsyncKeyState('S') & 0x8000) cmd = 's';
        else if (GetAsyncKeyState('D') & 0x8000) cmd = 'd';

        // ----- SERVO -----
        else if (GetAsyncKeyState('U') & 0x8000) cmd = 'u';
        else if (GetAsyncKeyState('J') & 0x8000) cmd = 'j';
        else if (GetAsyncKeyState('K') & 0x8000) cmd = 'k';

        // ----- STOP -----
        else if (GetAsyncKeyState('X') & 0x8000) cmd = 'x';

        // ----- QUIT -----
        else if (GetAsyncKeyState('Q') & 0x8000)
        {
            std::string quit = "q";
            send(cmd_sock, quit.c_str(), quit.size(), 0);
            running = false;
            break;
        }

        if (cmd != 0)
        {
            std::string msg(1, cmd);
            send(cmd_sock, msg.c_str(), msg.size(), 0);
        }

        Sleep(80); // IMPORTANT: reduces lag + network load
    }

    running = false;

    if (camThread.joinable())
        camThread.join();

    closesocket(cmd_sock);
    closesocket(cam_sock);

    cv::destroyAllWindows();
    WSACleanup();

    return 0;
}