#include <fstream>
#include <sstream>
#include <iostream>
#include "../include/pavo2_nettcp.h"
#include "../include/pavo2_common.h"
#include "../include/pavo2_types.h"
using namespace std;


RecvDataBuffer::RecvDataBuffer(unsigned char* data, std::size_t size)
    :data_size(size)
{
    memcpy(data_buff, data, size);
}

RecvDataBuffer::RecvDataBuffer()
    :data_size(0)
{

}


pavo2::NetConnectTCP::NetConnectTCP() :
    m_is_receiving(false)
{
}

pavo2::NetConnectTCP::~NetConnectTCP()
{
   tcpClose();
}

bool pavo2::NetConnectTCP::open(string lidar_ip,uint16_t lidar_port)
{
    std::unique_lock<std::mutex> guard(this->m_socket_mutx);
#ifdef _WIN32

#ifndef WSA_START_UP_READY
    WSADATA wsadata;
    m_iWSACleanupCount++;
    int nError = WSAStartup(MAKEWORD(2,2),&wsadata);
    if(nError != 0)
    {
        return false;
    }
#endif // !WSA_START_UP_READY

    m_iSocket = socket(AF_INET,SOCK_STREAM,0);
    if(m_iSocket == INVALID_SOCKET)
    {
        closesocket(m_iSocket);
#ifndef WSA_START_UP_READY
        if(m_iWSACleanupCount > 0)
        {
             m_iWSACleanupCount--;
             WSACleanup();
        }
#endif // !WSA_START_UP_READY
        return false;
    }

    if(!connecTimeout(lidar_ip,lidar_port))
    {
        return false;
    }
    int nNetTimeout = 1000;
    setsockopt(m_iSocket,SOL_SOCKET,SO_SNDTIMEO,(char *)&nNetTimeout,sizeof(int));
    setsockopt(m_iSocket,SOL_SOCKET,SO_RCVTIMEO,(char *)&nNetTimeout,sizeof(int));
#else
    m_iSocket = socket(AF_INET,SOCK_STREAM,0);
    if(m_iSocket < 0)
    {
        return false;
    }
    if(!connecTimeout(lidar_ip,lidar_port))
    {
        return false;
    }
    struct timeval timeOut = {3,0};
    //设置发送超时
    setsockopt(m_iSocket,SOL_SOCKET,SO_SNDTIMEO,(char*)&timeOut,sizeof(struct timeval));
    //设置接收超时
    setsockopt(m_iSocket,SOL_SOCKET,SO_RCVTIMEO,(char*)&timeOut,sizeof(struct timeval));
#endif
    m_is_receiving = true;

    m_map_cmd.clear();
    m_thread_receive = std::thread(&pavo2::NetConnectTCP::ReceiveThread, this); ;
#ifndef SINGLE_THREAD_MODEL
    m_thread_parse = std::thread(&pavo2::NetConnectTCP::ParseThread,  this);
#endif
    return true;
}


bool pavo2::NetConnectTCP::connecTimeout(string lidar_ip,uint16_t lidar_port)
{
    bool bRt = false;
#ifdef _WIN32
    int ret = 0;
    timeval tm = {3,0};
    fd_set rset;
    fd_set wset;
    unsigned long mode = 1;

    SOCKADDR_IN receiveAddr;
    receiveAddr.sin_family = AF_INET;
    receiveAddr.sin_port = htons(lidar_port);
    if (inet_pton(AF_INET, lidar_ip.c_str(), &receiveAddr.sin_addr) != 1)
        return false;

    mode = 1;
    ret = ioctlsocket(m_iSocket,FIONBIO,&mode);
    if(ret)
    {
        closesocket(m_iSocket);
#ifndef WSA_START_UP_READY
        if(m_iWSACleanupCount > 0)
        {
            m_iWSACleanupCount--;
            WSACleanup();
        }
#endif // !WSA_START_UP_READY
        return false;
    }
    ret = connect(m_iSocket,(SOCKADDR*)&receiveAddr,sizeof(SOCKADDR));
    if(ret)
    {
        ret = WSAGetLastError();
        if(WSAEWOULDBLOCK == ret)
        {
            FD_ZERO(&rset);
            FD_ZERO(&wset);
            FD_SET(m_iSocket,&rset);
            FD_SET(m_iSocket,&wset);
            ret = select(m_iSocket + 1,&rset,&wset,NULL,&tm);
            if(ret < 0)
            {
                closesocket(m_iSocket);
#ifndef WSA_START_UP_READY
            if(m_iWSACleanupCount > 0)
            {
                m_iWSACleanupCount--;
                WSACleanup();
            }
#endif // !WSA_START_UP_READY
                return false;
            }
            else if(ret == 0)
            {
                closesocket(m_iSocket);
#ifndef WSA_START_UP_READY
                if(m_iWSACleanupCount > 0)
                {
                    m_iWSACleanupCount--;
                    WSACleanup();
                }
#endif // !WSA_START_UP_READY
                return false;
            }
            else
            {
                if(FD_ISSET(m_iSocket,&wset))
                {
                    mode = 0;
                    ret = ioctlsocket(m_iSocket,FIONBIO,&mode);
                    if(ret)
                    {
                        closesocket(m_iSocket);
#ifndef WSA_START_UP_READY
                        if(m_iWSACleanupCount > 0)
                        {
                            m_iWSACleanupCount--;
                            WSACleanup();
                        }
#endif // !WSA_START_UP_READY
                        return false;
                    }
                    return true;
                }
                else
                {
                    closesocket(m_iSocket);
#ifndef WSA_START_UP_READY
                    if(m_iWSACleanupCount > 0)
                    {
                        m_iWSACleanupCount--;
                        WSACleanup();
                    }
#endif // !WSA_START_UP_READY
                    return false;
                }
            }
        }
        else
        {
            closesocket(m_iSocket);
#ifndef WSA_START_UP_READY
            if(m_iWSACleanupCount > 0)
            {
                m_iWSACleanupCount--;
                WSACleanup();
            }
#endif // !WSA_START_UP_READY
            return false;
        }
    }
    else
    {
        return true;
    }
#else
    int flag = fcntl(m_iSocket,F_GETFL);
    flag |= O_NONBLOCK;
    fcntl(m_iSocket,F_SETFL,flag);

    struct sockaddr_in ser;
    ser.sin_family = AF_INET;
    ser.sin_port = htons(lidar_port);
    ser.sin_addr.s_addr = inet_addr(lidar_ip.c_str());
    socklen_t len = sizeof(struct sockaddr_in);

    int ret = connect(m_iSocket, (struct sockaddr*)&ser,len);
    if(ret < 0 && errno == EINPROGRESS)
    {
        fd_set connect_fdset;
        struct timeval timeout;
        FD_ZERO(&connect_fdset);
        FD_SET(m_iSocket, &connect_fdset);
        timeout.tv_sec = 3;
        timeout.tv_usec = 0;
        do
        {
            ret = select(m_iSocket + 1, NULL, &connect_fdset, NULL, &timeout);
        } while (ret < 0 && errno == EINTR);

        if(ret == 1)
        {
            int err;
            socklen_t sockLen = sizeof(err);
            int sockoptret = getsockopt(m_iSocket, SOL_SOCKET, SO_ERROR, &err, &sockLen);
  
            if(sockoptret == -1)
            {
                bRt = false;
            }
            if(err == 0)
            {
                bRt = true;
            }
        }
    }
    int flags = fcntl(m_iSocket, F_GETFL);
    flags &= ~O_NONBLOCK;
    ret = fcntl(m_iSocket, F_SETFL, flags);
    
#endif
 
    return bRt;
}

bool pavo2::NetConnectTCP::isOpen()
{
    return  this->m_is_receiving;
}

bool pavo2::NetConnectTCP::tcpClose()
{
    std::unique_lock<std::mutex> guard(this->m_socket_mutx);
    m_is_receiving = false;
#ifdef _WIN32
    shutdown(m_iSocket,SD_BOTH);
    closesocket(m_iSocket);
#ifndef WSA_START_UP_READY
    if(m_iWSACleanupCount > 0)
    {
        m_iWSACleanupCount--;
        WSACleanup();
    }
#endif // !WSA_START_UP_READY
#else //_WIN32
    shutdown(m_iSocket,SHUT_RDWR);
    close(m_iSocket);

#endif

    if(m_thread_receive.joinable())
        m_thread_receive.join();
#ifndef SINGLE_THREAD_MODEL
    if(m_thread_parse.joinable())
        m_thread_parse.join();
#endif
    return true;
}

std::size_t pavo2::NetConnectTCP::getScansAvailable()
{
	return m_packet_que.size();
}


std::size_t pavo2::NetConnectTCP::getPtpDeviationsAvailable()
{
    return m_ptp_deviation_que.size();
}

bool pavo2::NetConnectTCP::readPoint(std::unique_ptr<RecvDataBuffer>& pcl_buff, uint16_t time_out)
{
    if (!m_packet_que.dequeue(pcl_buff, time_out))
        return false;
    return true;
}

bool pavo2::NetConnectTCP::readPtpDeviation(std::unique_ptr<RecvDataBuffer>& pcl_buff, uint16_t time_out)
{
    if (!m_ptp_deviation_que.dequeue(pcl_buff, time_out))
        return false;
    return true;
}

bool pavo2::NetConnectTCP::readCMD(PAVO2_CMD_INDEX cmd,unsigned char * content, uint16_t &size, uint16_t time_out)
{
    if(!this->m_is_receiving)
        return false;

    std::unique_lock<std::mutex> guard(this->m_cmd_op_mutx);
    if (time_out == 0)
    {
        while(m_map_cmd.find(PAVO2_CMD[cmd][CMD_TYPE_INDEX]) == m_map_cmd.end() && this->m_is_receiving)
        {
            this->m_cmd_op_cond.wait(guard);
        }

    }
    else //timeout > 0
    {
        while (m_map_cmd.find(PAVO2_CMD[cmd][CMD_TYPE_INDEX]) == m_map_cmd.end() && this->m_is_receiving)
        {
            if(m_cmd_op_cond.wait_for(guard,chrono::milliseconds(time_out)) == std::cv_status::timeout)
                return false;
        }
    }

    unsigned char contentTemp[128] = { 0 };
    auto it = m_map_cmd.find(PAVO2_CMD[cmd][CMD_TYPE_INDEX]);
    if(it == m_map_cmd.end())
        return false;

    size = it->second->cmdSize;
    memcpy(contentTemp,it->second->szCmd,size);
    contentTemp[CMD_SET_GET_INDEX] = 0x00;
    if((size >= CMD_LEN) && (memcmp(contentTemp,PAVO2_CMD[cmd],CMD_LEN) == 0))
    {
        memcpy(content,it->second->szCmd,size);
        CmdDataDef* cmdTemp = it->second;
        m_map_cmd.erase(it);
        delete cmdTemp;
        return true;
    }

    return false;
}

bool pavo2::NetConnectTCP::clearCMD(uint16_t cmdType)
{
    std::unique_lock<std::mutex> guard(this->m_cmd_op_mutx);
    m_map_cmd.erase(cmdType);
    return true;
}

bool pavo2::NetConnectTCP::write(unsigned char * content, uint16_t size)
{
    uint16_t send_len;
    unsigned char send_vec[BUFFER_SIZE];

    memset(send_vec, 0, BUFFER_SIZE);
    //add the protocol fixed head
    send_len = 0;
    memcpy(send_vec + send_len, PROTOCOL_HEAD, PROTOCOL_HEAD_LEN);
    send_len = send_len + PROTOCOL_HEAD_LEN;
    //add the version and reserver
    memcpy(send_vec + send_len, PROTOCOL_VERDION_RESERVER, PROTOCOL_VERSION_RESERVER_LEN);
    send_len = send_len + PROTOCOL_VERSION_RESERVER_LEN;
    //add the len
    send_vec[send_len++] = 0x00;
    send_vec[send_len++] = 0x00;
    send_vec[send_len++] = (0xFF & (size >> 8));
    send_vec[send_len++] = (0xFF & (size));
    //add the content
    memcpy(send_vec + send_len, content, size);
    send_len = send_len + size;
    //add the protocol fixed tail
    memcpy(send_vec + send_len, PROTOCOL_END, PROTOCOL_END_LEN);
    send_len = send_len + PROTOCOL_END_LEN;
    //send the data
    int iRt = send(m_iSocket,(char*)send_vec,send_len,0);
    return (iRt > 0);
}

int pavo2::NetConnectTCP::getErrorCode()
{
    return 0;
}

const unsigned char PACKET_DATA_TYPE[4] = { 0xEB,0x90,0xC0,0x00 };
const unsigned int  PACKET_DATA_TYPE_UINT32 = 0xEB90C000;
const unsigned int  PACKET_PTP_DEVIATION_TYPE_UINT32 = 0xEB90E000;
const unsigned char PACKET_CMD_GET_TYPE[4] = { 0xEB,0x90,0xB0,0x00 };
const unsigned int  PACKET_CMD_GET_TYPE_UINT32 = 0xEB90B000;
const unsigned char PACKET_CMD_SET_TYPE[4] = { 0xEB,0x90,0xA0,0x00 };
const unsigned int  PACKET_CMD_SET_TYPE_UINT32 = 0xEB90A000;

void pavo2::NetConnectTCP::preParsePacket(std::unique_ptr<RecvDataBuffer>&& recv_data)
{
    //buffer empty, or recv data > remain buffer size
    if(!m_prepparse_buff || (recv_data->data_size > PARSE_BUFFER_SIZE - m_prepparse_buff->data_size))
    {
        m_prepparse_buff.swap(recv_data);
    }
    else
    {
        memcpy(m_prepparse_buff->data_buff + m_prepparse_buff->data_size, recv_data->data_buff, recv_data->data_size); //copy to tail
        m_prepparse_buff->data_size += recv_data->data_size;
    }

    while (m_prepparse_buff && (m_prepparse_buff->data_size > PROTOCOL_LEAST_LEN))//one packet, one buffer
    {
        protocol_header_t* protocol_ptr = (protocol_header_t*)m_prepparse_buff->data_buff;

        uint32_t protol_head1_uint32 = protocol_ptr->start_tag_1.value();
        uint32_t protol_head2_uint32 = protocol_ptr->start_tag_2.value();
        //if beginning is not header, clear buffer and start from beginning
        if ((PROTOCOL_HEAD1_UINT32 != protol_head1_uint32) || (PROTOCOL_HEAD2_UINT32 != protol_head2_uint32))
        {
            m_prepparse_buff.reset();
            break;
        }

        uint32_t protocol_data_len = protocol_ptr->data_len.value();
        //whole pcl frame not received, continue to receive
        if (protocol_data_len > (m_prepparse_buff->data_size - PROTOCOL_LEAST_LEN))
            break;

        uint32_t protol_end_uint32 = ntohl(*((unsigned int*)(m_prepparse_buff->data_buff + sizeof(protocol_header_t) + protocol_data_len)));
        //wrong pcl frame: protocol end missing
        if (PROTOCOL_END_UINT32 != protol_end_uint32)
        {
            m_prepparse_buff.reset();
            break;
        }

        std::unique_ptr<RecvDataBuffer> trans_buffer;
        //if (size of data in buffer > a protocol frame), copy data of another frame to trans_buffer
        if(m_prepparse_buff->data_size > protocol_data_len + PROTOCOL_LEAST_LEN)
        {
            std::size_t remain_size = m_prepparse_buff->data_size - (protocol_data_len + PROTOCOL_LEAST_LEN);

            trans_buffer.reset(new RecvDataBuffer);
            memcpy(trans_buffer->data_buff, m_prepparse_buff->data_buff + protocol_data_len + PROTOCOL_LEAST_LEN, remain_size);
            trans_buffer->data_size = remain_size;
        }

        point_cloud_packet* packet_ptr = (point_cloud_packet*)(m_prepparse_buff->data_buff + sizeof(protocol_header_t));
        //seperate each type of frames
        uint32_t len  = protocol_ptr->data_len.value();
        uint32_t data_type_uint32 = packet_ptr->header.data_tag.value();
        uint32_t data_type_uint32_cmd = data_type_uint32 & 0xFFFFFF00;
        if(PACKET_DATA_TYPE_UINT32 == data_type_uint32)
        {
            m_prepparse_buff->data_size = protocol_data_len + PROTOCOL_LEAST_LEN; //not include FE FE FE FE
            m_packet_que.enqueue(std::move(m_prepparse_buff));
        }
        else if(PACKET_PTP_DEVIATION_TYPE_UINT32 == data_type_uint32)//combine the 2
        {
            m_prepparse_buff->data_size = protocol_data_len + PROTOCOL_LEAST_LEN;
            m_ptp_deviation_que.enqueue(std::move(m_prepparse_buff));
        }
        else if ((PACKET_CMD_GET_TYPE_UINT32 == data_type_uint32_cmd) || (PACKET_CMD_SET_TYPE_UINT32 == data_type_uint32_cmd)) //command
        {
            std::unique_lock<std::mutex> guard(this->m_cmd_op_mutx);
            CmdDataDef* cmdData = new CmdDataDef();
            cmdData->cmdSize = len;
            memset(cmdData->szCmd, 0, sizeof(cmdData->szCmd));
            memcpy(cmdData->szCmd, m_prepparse_buff->data_buff + sizeof(protocol_header_t), cmdData->cmdSize);
            m_map_cmd[cmdData->szCmd[CMD_TYPE_INDEX]] = cmdData;
            this->m_cmd_op_cond.notify_one();
        }

        m_prepparse_buff.swap(trans_buffer);
    }

}


void pavo2::NetConnectTCP::ReceiveThread(NetConnectTCP* pTcpConnect)
{
    while(pTcpConnect->m_is_receiving)
    {
        auto recv_buff = std::unique_ptr<RecvDataBuffer>(new RecvDataBuffer);
        int iRt = recv(pTcpConnect->m_iSocket, (char*)recv_buff->data_buff, BUFFER_SIZE, 0);
        if(iRt <= 0)
            continue;

        recv_buff->data_size = iRt;
#ifdef SINGLE_THREAD_MODEL
        pTcpConnect->preParsePacket(std::move(recv_buff));
#else
        pTcpConnect->m_data_que.enqueue(std::move(recv_buff));
#endif

    }
}

#ifndef SINGLE_THREAD_MODEL
void pavo2::NetConnectTCP::ParseThread(NetConnectTCP* pTcpConnect)
{
    while (pTcpConnect->m_is_receiving)
    {
        std::unique_ptr<RecvDataBuffer> recv_data;
        if(!pTcpConnect->m_data_que.dequeue(recv_data, 20)) //no data available
            continue;

        pTcpConnect->preParsePacket(std::move(recv_data));
    }
}
#endif
