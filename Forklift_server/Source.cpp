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
#pragma comment(lib, "opencv_world4100d.lib")

std::atomic<bool> running(true);

// ---------- CONNECT ----------
SOCKET connect_to_pi(const std::string& ip, int port)
{
   SOCKET sock = socket(AF_INET, SOCK_STREAM, 0);
   sockaddr_in addr{};
   addr.sin_family = AF_INET;
   addr.sin_port = htons(port);
   inet_pton(AF_INET, ip.c_str(), &addr.sin_addr);

   std::cout << "Connecting to Pi on port " << port << "...\n";
   if (connect(sock, (sockaddr*)&addr, sizeof(addr)) < 0) {
      std::cout << "Connection failed on port " << port << "\n";
      closesocket(sock);
      return INVALID_SOCKET;
   }
   std::cout << "Connected on port " << port << "\n";
   return sock;
}

// ---------- HELPERS ----------
bool recv_all(SOCKET sock, char* buf, int len)
{
   int total = 0;
   while (total < len && running) {
      int r = recv(sock, buf + total, len - total, 0);
      if (r <= 0) return false;
      total += r;
   }
   return total == len;
}

void send_cmd(SOCKET sock, char cmd)
{
   std::string msg(1, cmd);
   msg += '\n';
   send(sock, msg.c_str(), (int)msg.size(), 0);
}

// ---------- CAMERA THREAD ----------
void camera_thread(SOCKET cam_sock)
{
   while (running) {
      int img_size = 0;
      if (!recv_all(cam_sock, (char*)&img_size, sizeof(int))) {
         std::cout << "Camera disconnected\n";
         running = false;
         break;
      }
      if (img_size <= 0 || img_size > 10'000'000) {
         std::cout << "Bad image size: " << img_size << "\n";
         running = false;
         break;
      }
      std::vector<uchar> buf(img_size);
      if (!recv_all(cam_sock, (char*)buf.data(), img_size)) {
         running = false;
         break;
      }
      cv::Mat frame = cv::imdecode(buf, cv::IMREAD_COLOR);
      if (!frame.empty())
         cv::imshow("Forklift Camera Feed", frame);
      cv::waitKey(1);
   }
}

// ---------- MAIN ----------
int main()
{
   const std::string pi_ip = "192.168.137.219"; // change to your Pi's IP

   WSADATA wsaData;
   WSAStartup(MAKEWORD(2, 2), &wsaData);

   SOCKET cmd_sock = connect_to_pi(pi_ip, 4618);
   if (cmd_sock == INVALID_SOCKET) return -1;

   SOCKET cam_sock = connect_to_pi(pi_ip, 4619);
   if (cam_sock == INVALID_SOCKET) return -1;

   std::thread camThread(camera_thread, cam_sock);

   std::cout << "\nControls:\n";
   std::cout << "  WASD  = drive (manual only)\n";
   std::cout << "  U/J/K = fork up / down / center\n";
   std::cout << "  X     = stop motors\n";
   std::cout << "  P     = manual pickup\n";
   std::cout << "  M     = manual mode\n";
   std::cout << "  N     = auto mode\n";
   std::cout << "  Q     = quit\n";
   std::cout << "Starting in MANUAL mode.\n\n";

   // Key repeat suppression — only send once per press for mode/pickup keys
   bool m_was_down = false;
   bool n_was_down = false;
   bool p_was_down = false;

   while (running) {
      char cmd = 0;

      // ----- MODE SWITCH (send once per keypress) -----
      bool m_down = (GetAsyncKeyState('M') & 0x8000) != 0;
      bool n_down = (GetAsyncKeyState('N') & 0x8000) != 0;
      bool p_down = (GetAsyncKeyState('P') & 0x8000) != 0;

      if (m_down && !m_was_down) cmd = 'm';
      if (n_down && !n_was_down) cmd = 'n';
      if (p_down && !p_was_down) cmd = 'p';

      m_was_down = m_down;
      n_was_down = n_down;
      p_was_down = p_down;

      // ----- DRIVE (held keys) -----
      if (cmd == 0) {
         if (GetAsyncKeyState('W') & 0x8000) cmd = 'w';
         else if (GetAsyncKeyState('A') & 0x8000) cmd = 'a';
         else if (GetAsyncKeyState('S') & 0x8000) cmd = 's';
         else if (GetAsyncKeyState('D') & 0x8000) cmd = 'd';
         else if (GetAsyncKeyState('U') & 0x8000) cmd = 'u';
         else if (GetAsyncKeyState('J') & 0x8000) cmd = 'j';
         else if (GetAsyncKeyState('K') & 0x8000) cmd = 'k';
         else if (GetAsyncKeyState('X') & 0x8000) cmd = 'x';
         else if (GetAsyncKeyState('Q') & 0x8000) {
            send_cmd(cmd_sock, 'q');
            running = false;
            break;
         }
      }

      if (cmd != 0)
         send_cmd(cmd_sock, cmd);

      Sleep(80);
   }

   running = false;
   if (camThread.joinable()) camThread.join();
   closesocket(cmd_sock);
   closesocket(cam_sock);
   cv::destroyAllWindows();
   WSACleanup();
   return 0;
}