#ifndef __PAVO2_NETTCP_H__
#define __PAVO2_NETTCP_H__

#include "pavo2_common.h"

#ifdef _WIN32
#include <winsock2.h>
#include <Mswsock.h >
#include <WS2tcpip.h>
#include <iostream>
#pragma comment(lib,"ws2_32.lib")
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <cstdlib>
#include <string>
#include <cstring>
#include <unistd.h>
#include <fcntl.h>
#endif

#include <map>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <memory>
#include "utils.h"

#define SINGLE_THREAD_MODEL 1

using namespace std;

#define PARSE_BUFFER_SIZE (BUFFER_SIZE * 2)

struct RecvDataBuffer
{
    RecvDataBuffer();
    RecvDataBuffer(unsigned char* data, std::size_t size);
    std::size_t data_size;
    unsigned char data_buff[PARSE_BUFFER_SIZE];

};



namespace pavo2
{
    class NetConnectTCP
    {
    public:
        static void ReceiveThread(NetConnectTCP* pTcpConnect);
#ifndef SINGLE_THREAD_MODEL
        static void ParseThread(NetConnectTCP* pTcpConnect);
#endif
    public:
        NetConnectTCP();
        virtual ~NetConnectTCP();
        virtual bool open(string lidar_ip, uint16_t lidar_port);
        virtual bool isOpen();
        virtual bool tcpClose();
        virtual std::size_t getScansAvailable();
        virtual std::size_t getPtpDeviationsAvailable();
        virtual bool readPoint(std::unique_ptr<RecvDataBuffer>& pcl_buff, uint16_t time_out = 0);
        virtual bool readPtpDeviation(std::unique_ptr<RecvDataBuffer>& pcl_buff, uint16_t time_out = 0);
        virtual bool readCMD(PAVO2_CMD_INDEX cmd,unsigned char * content, uint16_t &size, uint16_t time_out = 0);
        virtual bool clearCMD(uint16_t cmdType);
        virtual bool write(unsigned char * content, uint16_t size);
        virtual int  getErrorCode();
    private:
        void preParsePacket(std::unique_ptr<RecvDataBuffer>&& recv_buff);
        bool connecTimeout(string lidar_ip,uint16_t lidar_port);
    private:
        bool m_is_receiving;
#ifndef SINGLE_THREAD_MODEL
        SynchronizedQueue<std::unique_ptr<RecvDataBuffer>> m_data_que;
#endif
        SynchronizedQueue<std::unique_ptr<RecvDataBuffer>> m_packet_que;

        SynchronizedQueue<std::unique_ptr<RecvDataBuffer>> m_ptp_deviation_que;

        std::unique_ptr<RecvDataBuffer> m_prepparse_buff;

        std::mutex m_cmd_op_mutx;
        std::condition_variable m_cmd_op_cond;
        map<uint16_t,CmdDataDef*> m_map_cmd;

        std::mutex m_socket_mutx;
        
        
#ifdef _WIN32
        SOCKET m_iSocket;
        int m_iWSACleanupCount;
        SOCKADDR_IN sendAddr;
#else
        int m_iSocket;
        struct sockaddr_in sendAddr;
#endif

        std::thread m_thread_receive;
#ifndef SINGLE_THREAD_MODEL
        std::thread m_thread_parse;
#endif
    };
}
#endif //__PAVO2_NETTCP_H__
