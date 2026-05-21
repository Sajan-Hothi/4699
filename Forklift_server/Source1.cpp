#define _WINSOCK_DEPRECATED_NO_WARNINGS

#include <iostream>
#include <winsock2.h>

#pragma comment(lib, "ws2_32.lib")

#define SERVER_IP "192.168.0.100"   // change if needed
#define CMD_PORT 4006
#define IMG_PORT 5006

SOCKET connectPort(int port)
{
   SOCKET sock = socket(AF_INET, SOCK_STREAM, 0);

   sockaddr_in server;
   server.sin_addr.s_addr = inet_addr(SERVER_IP);
   server.sin_family = AF_INET;
   server.sin_port = htons(port);

   if (connect(sock, (sockaddr*)&server, sizeof(server)) == SOCKET_ERROR)
   {
      std::cout << "Connect failed on port " << port
         << " error " << WSAGetLastError() << "\n";
      closesocket(sock);
      return INVALID_SOCKET;
   }

   std::cout << "Connected to " << port << "\n";
   return sock;
}

int main()
{
   WSADATA wsa;
   WSAStartup(MAKEWORD(2, 2), &wsa);

   // connect receive first
   SOCKET recvSock = connectPort(IMG_PORT);
   if (recvSock == INVALID_SOCKET) return 1;

   // send command second
   SOCKET cmdSock = connectPort(CMD_PORT);
   if (cmdSock == INVALID_SOCKET) return 1;

   const char* cmd = "G 0\n";   // change to G 1 or G 2
   send(cmdSock, cmd, strlen(cmd), 0);
   std::cout << "Sent: " << cmd;

   char buffer[200000];
   int bytes = recv(recvSock, buffer, sizeof(buffer) - 1, 0);

   if (bytes > 0)
   {
      buffer[bytes] = '\0';
      std::cout << "\nReceived " << bytes << " bytes\n";
      std::cout << buffer << "\n";
   }
   else
   {
      std::cout << "\nNo data received. recv error: "
         << WSAGetLastError() << "\n";
   }

   closesocket(cmdSock);
   closesocket(recvSock);
   WSACleanup();

   return 0;
}