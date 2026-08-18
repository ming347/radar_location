#include <iostream>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <functional>
#include "../include/pavo2_handletcp.h"
#include "../include/pavo2_filter.h"
#include "../include/pavo2_nettcp.h"
#include "../include/LdrAlgorithm.h"
#include "../include/utils.h"


using namespace std;

pavo2::HandlePacketTCP::HandlePacketTCP(NetConnectTCP * conn_ptr)
{
   conn_ = conn_ptr;
}

pavo2::HandlePacketTCP::~HandlePacketTCP()
{
   conn_ = nullptr;
}


bool pavo2::HandlePacketTCP::recvData(pavo_response_scan_t * data_buffer, uint16_t& count, uint32_t & time_stamp, uint16_t time_out)
{
    pavo_packet_full_scan_t full_scan;
    if (!recvData(full_scan, time_out))
        return false;
    count = uint16_t(full_scan.data.size());
    time_stamp = full_scan.timestamp_h;
    memcpy(data_buffer, &full_scan.data[0], sizeof(pavo_response_scan_t) * count);
    return true;
}



bool pavo2::HandlePacketTCP::recvData(std::vector<pavo_response_scan_t>& vec_buff, uint32_t & time_stamp, uint16_t time_out)
{
    pavo_packet_full_scan_t full_scan;
    if (!recvData(full_scan, time_out))
        return false;
    time_stamp = full_scan.timestamp_h;
    
    vec_buff.swap(full_scan.data);
    return true;
}



bool pavo2::HandlePacketTCP::recvData(pavo_packet_info_scan_t& packet_info_scan, uint16_t time_out/* = 0*/)
{
    pavo_packet_full_scan_t full_scan;
    if (!recvData(full_scan, time_out))
        return false;
    packet_info_scan.time_stamp = full_scan.timestamp_h;
    packet_info_scan.time_delay = full_scan.header.process_delay.value();
    packet_info_scan.vec_buff.swap(full_scan.data);
    return true;
}

bool pavo2::HandlePacketTCP::recvData(pavo_packet_full_scan_t& full_scan, uint16_t time_out)
{
    pavo_response_scan_t point;
    uint32_t cnt;
    
    std::unique_ptr<RecvDataBuffer> buff;
    if (!conn_->readPoint(buff, time_out))
        return false;
    
    point_cloud_packet_t* packet_ptr = (point_cloud_packet_t*)(buff->data_buff + sizeof(protocol_header_t));
    memcpy(&full_scan.header, &packet_ptr->header, sizeof(point_cloud_header_t));
    
    bool ptp_en = ((packet_ptr->header.ptp_en.value() & 0x1) != 0) ? true : false;
    uint16_t start_angle = packet_ptr->header.start_angle.value();
    uint16_t end_angle = packet_ptr->header.end_angle.value();
    uint16_t angle_resolution = packet_ptr->header.angle_resolution.value();
    if (start_angle >= end_angle)
        return false;
    uint32_t point_number = (end_angle - start_angle) / angle_resolution;
    
    uint16_t data_type = packet_ptr->header.data_type.value();
    
    if(ptp_en)
    {
        full_scan.timestamp_h = ntohl(*(unsigned int*)(buff->data_buff +  buff->data_size - 12));
        full_scan.timestamp_l = ntohl(*(unsigned int*)(buff->data_buff +  buff->data_size - 8));
    }
    else
    {
        full_scan.timestamp_h = ntohl(*(unsigned int*)(buff->data_buff + buff->data_size - 8));
    }

    if (data_type == INTENSITY_DISTANCE)
    {
        point_cloud_pointA_t* point_ptr = (point_cloud_pointA_t*)(&packet_ptr->data_payload);
        full_scan.data.resize(point_number);
        for (cnt = 0; cnt < point_number; ++cnt)
        {
            point.angle = start_angle + cnt * angle_resolution;
            point.intensity = point_ptr[cnt].intensity.value();
            point.distance = point_ptr[cnt].distance.value();
            full_scan.data[cnt] = point;
        }
    }
    else if (data_type == CHECK_MODE)
    {
        point_cloud_pointA_t* point_ptr = (point_cloud_pointA_t*)(&packet_ptr->data_payload);
        full_scan.data.resize(point_number);
        for (cnt = 0; cnt < point_number; ++cnt)
        {
            point.angle = start_angle + (cnt / 2) * angle_resolution;
            point.intensity = point_ptr[cnt].intensity.value();
            point.distance = point_ptr[cnt].distance.value();
            full_scan.data[cnt] = point;
        }
    }
    else if (data_type == DISTANCE)
    {
        point_cloud_pointB_t* point_ptr = (point_cloud_pointB_t*)(&packet_ptr->data_payload);
        full_scan.data.resize(point_number);
        for (cnt = 0; cnt < point_number; ++cnt)
        {
            point.angle = start_angle + cnt * angle_resolution;
            point.intensity = 0;
            point.distance = point_ptr[cnt].distance.value();
            full_scan.data[cnt] = point;
        }
    }
    
    if (hr_level == 1)
        algorithm.HighRelectivityPreProcess(&(full_scan.data[0]), (int)full_scan.data.size());
    else if (hr_level == 2)
        algorithm.HighRelectivityFilter(&(full_scan.data[0]), (int)full_scan.data.size());
    
    if (m_pMADataFilter)
    {
        m_pMADataFilter->Filter(&(full_scan.data[0]), (int)full_scan.data.size());
    }
    return true;

}

bool pavo2::HandlePacketTCP::recvData(pavo_point_cloud_scan_t& scan, uint16_t time_out)
{
    pavo_packet_full_scan_t full_scan;
    if (!recvData(full_scan, time_out))
        return false;

    scan.packet_id = full_scan.header.packet_id.value();
    scan.ptp_en = ((full_scan.header.ptp_en.value() & 0x1) != 0) ? true : false;
    scan.process_delay = full_scan.header.process_delay.value();
    scan.angle_resolution = full_scan.header.angle_resolution.value();
    scan.start_angle = full_scan.header.start_angle.value();
    scan.end_angle = full_scan.header.end_angle.value();
    scan.time_stamp = ((uint64_t(full_scan.timestamp_h) << 32) & 0xFFFFFFFF00000000)
            | (uint64_t(full_scan.timestamp_l) & 0xFFFFFFFF);
    scan.data.swap(full_scan.data);

    return true;
}

bool pavo2::HandlePacketTCP::recvPtpDeviation(pavo_ptp_deviation_t& ptp_dev,uint16_t time_out)
{
    std::unique_ptr<RecvDataBuffer> buff;
    if (!conn_->readPtpDeviation(buff, time_out))
        return false;
    pavo_ptp_deviation_t* deviation_ptr = (pavo_ptp_deviation_t*)(buff->data_buff + PACKET_START_LOC + PTP_LEADING_LEN);
    ptp_dev.last_sync_time = Int64Val2HostOrder(&deviation_ptr->last_sync_time);
    ptp_dev.time_offset = Int64Val2HostOrder(&deviation_ptr->time_offset);
    return true;
}

bool pavo2::HandlePacketTCP::recvCMD(PAVO2_CMD_INDEX cmd,unsigned char * content, uint16_t & count, uint16_t time_out)
{
    unsigned char temp[BUFFER_SIZE];
    uint16_t temp_size = BUFFER_SIZE;

    if (time_out == 0)
        time_out = 800;
    if(!conn_->readCMD(cmd,temp,temp_size,time_out))
        return false;

    memcpy(content, temp, temp_size);
    count = temp_size;
    return true;
}

bool pavo2::HandlePacketTCP::sendCMD(unsigned char * content, uint16_t size)
{
    if (content[CMD_SET_GET_INDEX] == CMD_SET)
    {
        if(!enable_Unlock(true))
            return false;
        if (!conn_->write(content, size))
        {
            enable_Unlock(false);
            return false;
        }
        enable_Unlock(false);
    }
    if (content[CMD_SET_GET_INDEX] == CMD_GET)
    {
        conn_->clearCMD(content[CMD_TYPE_INDEX]);
        if (!conn_->write(content, size))
            return false;
    }
    return true;
}

bool pavo2::HandlePacketTCP::enable_Unlock(bool val)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_UNLOCK;;
    memset(send_cmd,0,8);
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    if (val)
        send_cmd[7] = 0x01;
    return conn_->write(send_cmd, 8);
}
