#include <iostream>
#include <string>
#include <vector>

#include <winsock2.h>
#include <ws2tcpip.h>

#include "opencv2/opencv.hpp"

#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "opencv_world4100d.lib") // Debug

int main()
{
    std::string pi_ip = "192.168.137.219"; // change to Pi IP
    int port = 4618;

    WSADATA wsaData;
    SOCKET sock;
    sockaddr_in server_addr;

    WSAStartup(MAKEWORD(2, 2), &wsaData);

    sock = socket(AF_INET, SOCK_STREAM, 0);

    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port);
    inet_pton(AF_INET, pi_ip.c_str(), &server_addr.sin_addr);

    std::cout << "Connecting to Pi...\n";

    if (connect(sock, (sockaddr*)&server_addr, sizeof(server_addr)) < 0)
    {
        std::cout << "Connection failed\n";
        closesocket(sock);
        WSACleanup();
        return -1;
    }

    std::cout << "Connected!\n";
    std::cout << "Hold w/a/s/d to move, release to stop, q to quit\n";

    while (true)
    {
        // ---------- RECEIVE IMAGE SIZE ----------
        int img_size = 0;
        int bytes = recv(sock, (char*)&img_size, sizeof(int), 0);

        if (bytes <= 0)
        {
            std::cout << "Disconnected\n";
            break;
        }

        if (img_size <= 0 || img_size > 10000000)
        {
            std::cout << "Bad image size: " << img_size << std::endl;
            break;
        }

        // ---------- RECEIVE IMAGE DATA ----------
        std::vector<uchar> buffer(img_size);

        int total = 0;
        while (total < img_size)
        {
            int r = recv(sock, (char*)buffer.data() + total, img_size - total, 0);

            if (r <= 0)
            {
                std::cout << "Image receive failed\n";
                closesocket(sock);
                WSACleanup();
                return -1;
            }

            total += r;
        }

        // ---------- SHOW IMAGE ----------
        cv::Mat frame = cv::imdecode(buffer, cv::IMREAD_COLOR);

        if (!frame.empty())
        {
            cv::imshow("Forklift Camera Feed", frame);
        }

        // ---------- SEND KEY COMMAND ----------
        char key = (char)cv::waitKey(30);

        if (key == 'q')
            break;

        // Sends repeated commands while key is held.
        // When released, it sends nothing, and Pi timeout stops the motors.
        if (key == 'w' || key == 'a' || key == 's' || key == 'd' || key == 'x')
        {
            std::string cmd(1, key);
            send(sock, cmd.c_str(), cmd.size(), 0);
            std::cout << "Sent: " << cmd << std::endl;
        }
    }

    closesocket(sock);
    WSACleanup();

    return 0;
}