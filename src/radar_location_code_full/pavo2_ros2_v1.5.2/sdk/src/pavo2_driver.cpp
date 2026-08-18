#include <iostream>
#include <string>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <iostream>

#include "../include/pavo2_driver.h"
#include "../include/pavo2_nettcp.h"
#include "../include/pavo2_handle.h"
#include "../include/pavo2_common.h"
#include "../include/pavo2_handletcp.h"


using namespace std;
pavo2::pavo2_driver::pavo2_driver()
{
    conn_ptr_ = new NetConnectTCP();
    handle_packet_ptr_ = new HandlePacketTCP(conn_ptr_);
}

pavo2::pavo2_driver::~pavo2_driver()
{
    if (conn_ptr_)
        delete conn_ptr_;
    if (handle_packet_ptr_)
        delete handle_packet_ptr_;
}

bool pavo2::pavo2_driver::pavo2_open(string lidar_ip, uint16_t lidar_port, uint32_t timeout)
{
    (void)timeout;
    return conn_ptr_->open(lidar_ip,lidar_port);
}

bool pavo2::pavo2_driver::pavo2_is_open()
{
    return conn_ptr_->isOpen();
}

bool pavo2::pavo2_driver::pavo2_close()
{
    return conn_ptr_->tcpClose();
}

std::size_t pavo2::pavo2_driver::get_scans_available() const
{
	return conn_ptr_->getScansAvailable();
}

std::size_t pavo2::pavo2_driver::get_ptp_deviations_available() const
{
    return conn_ptr_->getPtpDeviationsAvailable();
}

bool pavo2::pavo2_driver::get_scanned_data(pavo_response_scan_t * data_buffer, uint16_t & count, uint16_t timeout)
{

    uint32_t time_stamp;
    return handle_packet_ptr_->recvData(data_buffer, count, time_stamp, timeout);
}

bool pavo2::pavo2_driver::get_scanned_data(std::vector<pavo_response_scan_t>& vec_buff, uint16_t timeout)
{
    uint32_t time_stamp;
    return  handle_packet_ptr_->recvData(vec_buff, time_stamp, timeout);
}

bool pavo2::pavo2_driver::get_scanned_data(pavo_response_pcd_t * data_buffer, uint16_t & count, uint16_t timeout)
{
    uint32_t time_stamp;
    uint32_t cnt;
    std::vector<pavo_response_scan_t> cn;
    if(!handle_packet_ptr_->recvData(cn, time_stamp, timeout))
        return false;

    for (cnt = 0; cnt < cn.size() && (cnt < count); cnt++)
    {
        data_buffer[cnt].intensity = cn[cnt].intensity;
        data_buffer[cnt].x = cn[cnt].distance*cos(Degree2Radians(cn[cnt].angle/100.0f));
        data_buffer[cnt].y = cn[cnt].distance*sin(Degree2Radians(cn[cnt].angle/100.0f));
        data_buffer[cnt].z = 0;
    }
    count = cnt;

    return true;
}

bool pavo2::pavo2_driver::get_scanned_data(std::vector<pavo_response_pcd_t>& vec_buff, uint16_t timeout)
{
    uint32_t time_stamp;
    uint32_t cnt;
    std::vector<pavo_response_scan_t> cn;
    pavo_response_pcd_t pcd;
    if(!handle_packet_ptr_->recvData(cn, time_stamp, timeout))
        return false;
    vec_buff.resize(cn.size());
    for (cnt = 0; cnt < cn.size(); cnt++)
    {
        pcd.intensity = cn[cnt].intensity;
        pcd.x = cn[cnt].distance*cos(Degree2Radians(cn[cnt].angle/100.0f));
        pcd.y = cn[cnt].distance*sin(Degree2Radians(cn[cnt].angle/100.0f));
        pcd.z = 0;
        vec_buff[cnt] = pcd;
    }

    return true;
}

bool pavo2::pavo2_driver::get_scanned_data(pavo_response_scan_t * data_buffer,uint16_t & count,uint32_t& timestamp,uint16_t timeout)
{
    return handle_packet_ptr_->recvData(data_buffer,count,timestamp,timeout);
}

bool pavo2::pavo2_driver::get_scanned_data(std::vector<pavo_response_scan_t>& vec_buff,uint32_t& timestamp,uint16_t timeout)
{
    return  handle_packet_ptr_->recvData(vec_buff,timestamp,timeout);
}

bool pavo2::pavo2_driver::get_scanned_data(pavo_response_pcd_t * data_buffer,uint16_t & count,uint32_t& timestamp,uint16_t timeout)
{
    uint32_t cnt;
    std::vector<pavo_response_scan_t> cn;
    if(!handle_packet_ptr_->recvData(cn,timestamp,timeout))
        return false;

    for(cnt = 0; cnt < cn.size() && (cnt < count); cnt++)
    {
        data_buffer[cnt].intensity = cn[cnt].intensity;
        data_buffer[cnt].x = cn[cnt].distance*cos(Degree2Radians(cn[cnt].angle / 100.0f));
        data_buffer[cnt].y = cn[cnt].distance*sin(Degree2Radians(cn[cnt].angle / 100.0f));
        data_buffer[cnt].z = 0;
    }
    count = cnt;

    return true;
}

bool pavo2::pavo2_driver::get_scanned_data(std::vector<pavo_response_pcd_t>& vec_buff,uint32_t& timestamp,uint16_t timeout)
{
    uint32_t cnt;
    std::vector<pavo_response_scan_t> cn;
    pavo_response_pcd_t pcd;
    if(!handle_packet_ptr_->recvData(cn,timestamp,timeout))
        return false;
    vec_buff.resize(cn.size());
    for(cnt = 0; cnt < cn.size(); cnt++)
    {
        pcd.intensity = cn[cnt].intensity;
        pcd.x = cn[cnt].distance*cos(Degree2Radians(cn[cnt].angle / 100.0f));
        pcd.y = cn[cnt].distance*sin(Degree2Radians(cn[cnt].angle / 100.0f));
        pcd.z = 0;
        vec_buff[cnt] = pcd;
    }

    return true;
}

bool pavo2::pavo2_driver::get_scanned_data(pavo_packet_info_scan_t& packet_info_scan,uint16_t timeout/* = 0*/)
{
    return handle_packet_ptr_->recvData(packet_info_scan,timeout);
}


bool pavo2::pavo2_driver::get_scanned_data(pavo_packet_info_pcd_t& packet_info_pcd, uint16_t timeout/* = 0*/)
{
    pavo_packet_info_scan_t packet_info_scan;
    if (!handle_packet_ptr_->recvData(packet_info_scan, timeout))
        return false;
    
    pavo_response_pcd_t pcd;
    for (uint32_t cnt = 0; cnt < packet_info_scan.vec_buff.size(); cnt++)
    {
        pcd.intensity = packet_info_scan.vec_buff[cnt].intensity;
        pcd.x = packet_info_scan.vec_buff[cnt].distance*cos(Degree2Radians(packet_info_scan.vec_buff[cnt].angle / 100.0f));
        pcd.y = packet_info_scan.vec_buff[cnt].distance*sin(Degree2Radians(packet_info_scan.vec_buff[cnt].angle / 100.0f));
        pcd.z = 0;
        packet_info_pcd.vec_buff.push_back(pcd);
    }
    packet_info_pcd.time_stamp = packet_info_scan.time_stamp;
    packet_info_pcd.time_delay = packet_info_scan.time_delay;
    
    return true;
}


bool pavo2::pavo2_driver::recv_point_cloud(pavo_point_cloud_scan_t& scan, uint16_t timeout)
{
    return handle_packet_ptr_->recvData(scan, timeout);
}

bool pavo2::pavo2_driver::recv_ptp_deviation_data(pavo_ptp_deviation_t& ptp_deviation, uint16_t timeout)
{
    return handle_packet_ptr_->recvPtpDeviation(ptp_deviation, timeout);
}

bool pavo2::pavo2_driver::get_device_sn(string & sn)
{
    return get_cmd_value(CMD_SN, sn);
}

bool pavo2::pavo2_driver::get_device_pn(string & pn)
{
    return get_cmd_value(CMD_PN, pn);
}

bool pavo2::pavo2_driver::get_sdk_ver(string & ver)
{
    ver = string(SDK_VER);
    return true;
}

bool pavo2::pavo2_driver::get_os_ver(string & ver)
{
    return get_cmd_value(CMD_OS_VER, ".", ver);
}

bool pavo2::pavo2_driver::get_firmware_ver(string & ver)
{
    return get_cmd_value(CMD_FW_VER, ".", ver);
}

bool pavo2::pavo2_driver::get_os_error(uint32_t& errCode,uint8_t iIndex/* = 0*/)
{
    unsigned char send_cmd[8];
    unsigned char recv_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_OS_EX;
    uint16_t recv_len = sizeof(recv_cmd) / sizeof(unsigned char);
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_GET;
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,CMD_LEN))
        return false;
    //recvice the cmd
    if(!handle_packet_ptr_->recvCMD(cmd_type,recv_cmd,recv_len))
        return false;
    //check the type and arg len
    if(!check_cmd(cmd_type,recv_cmd,recv_len))
        return false;
    //check the value
    errCode = 0;
    if(iIndex < 4)
    {
        errCode = recv_cmd[CMD_LEN + iIndex];
    }
    else
    {
        uint32_t errTemp = 0;
        for(uint8_t i = CMD_LEN; i < recv_len; i++)
        {
            errTemp = recv_cmd[i];
            for(uint8_t k = 0; k < (i - CMD_LEN); k++)
            {
                errTemp = errTemp << 8;
            }
            errCode |= errTemp;
        }
    }
    return true;
}

int  pavo2::pavo2_driver::get_error_code()
{
    return conn_ptr_->getErrorCode();
}

bool pavo2::pavo2_driver::enable_data(bool en)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_ENABLE_DATA;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd, 0, send_len);
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    if (en)
        send_cmd[send_len - 1] = 0x01;
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::set_intensity_mode(bool en)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_INTENSITY_MODE;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd, 0, send_len);
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    if (en)
        send_cmd[send_len - 1] = 0x01;
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, send_len))
        return false;
    return true;
}



bool pavo2::pavo2_driver::get_intensity_mode(bool & en)
{
    return get_cmd_value(CMD_INTENSITY_MODE, en);
}

bool pavo2::pavo2_driver::set_angle_range(uint16_t start, uint16_t end)
{
    //ANGLE_RANGE_MIN <= start < end <= ANGLE_RANGE_MAX
    if(end > ANGLE_RANGE_MAX || start >= end)
        return false;

    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_ANGLE_RANGE;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd, 0, send_len);
    //set the content
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_cmd[CMD_LEN] = 0xFF & (start >> 8);
    send_cmd[CMD_LEN + 1] = 0xFF & (start);
    send_cmd[CMD_LEN + 2] = 0xFF & (end >> 8);
    send_cmd[CMD_LEN + 3] = 0xFF & (end);
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_angle_range(uint16_t & start, uint16_t & end)
{
    return get_cmd_value(CMD_ANGLE_RANGE, start, end);
}


bool pavo2::pavo2_driver::get_max_angle_range(uint32_t & val)
{
    return get_cmd_value(CMD_ANGLE_RANGE_ENABLE, val);
}

bool pavo2::pavo2_driver::set_motor_speed(uint8_t val)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_MOTOR_SPEED;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);
    memset(send_cmd,0,send_len);
    //set the content
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;

    send_cmd[CMD_LEN + 3] = 0xFF & (val);
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_motor_speed(uint8_t & val)
{
    return get_cmd_value(CMD_MOTOR_SPEED, val);
}

bool pavo2::pavo2_driver::get_motor_speed_enable(uint32_t & val)
{
    return get_cmd_value(CMD_MOTOR_SPEED_ENABLE, val);
}

bool pavo2::pavo2_driver::set_angle_resolution(uint16_t val)
{
    if(val != 8 && val != 16 && val != 32) return false;

    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_ANGLE_RESOLUTION;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);
    memset(send_cmd, 0, send_len);
    //set the content
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;

    send_cmd[CMD_LEN + 2] = 0xFF & (val >> 8);
    send_cmd[CMD_LEN + 3] = 0xFF & (val);
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_angle_resolution(uint16_t & val)
{
    return get_cmd_value(CMD_ANGLE_RESOLUTION, val);
}

bool pavo2::pavo2_driver::get_angle_resolution_enable(uint32_t & val)
{
    return get_cmd_value(CMD_ANGLE_RESOLUTION_ENABLE, val);
}

bool pavo2::pavo2_driver::set_device_ip(string ip)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_IP;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd, 0, send_len);
    //set the content
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    if(!string2Byte(ip, send_cmd + CMD_LEN))
        return false;
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_device_ip(string & ip)
{
    std::string response;
    if(!get_cmd(CMD_IP, response))
        return false;
    if(!bytes2String(ip, (const unsigned char*)&response[CMD_LEN]))
        return false;
    return true;
}

bool pavo2::pavo2_driver::set_tcp_port(uint16_t val)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_TCPPORT;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd, 0, send_len);
    //set the content
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_cmd[CMD_LEN + 2] = 0xFF & (val >> 8);
    send_cmd[CMD_LEN + 3] = 0xFF & (val);
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_tcp_port(uint16_t & val)
{

    return get_cmd_value(CMD_TCPPORT, val);
}

bool pavo2::pavo2_driver::set_os_restart()
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_SLEEP_RESTART;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd, 0, send_len);
    //set the content
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_cmd[CMD_LEN + 3] = 0x02;
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::enable_tail_filter(uint16_t method)
{
    return handle_packet_ptr_->enable_tail_filter(method);
}

bool pavo2::pavo2_driver::enable_front_filter(uint16_t iLevel)
{
    return handle_packet_ptr_->enable_front_filter(iLevel);
}

bool pavo2::pavo2_driver::enable_hr_filter(uint16_t hrLevel)
{
    return handle_packet_ptr_->enable_hr_filter(hrLevel);
}

bool pavo2::pavo2_driver::get_device_mac(string& mac) //FIX bug
{
    std::string response;
    if(!get_cmd(CMD_MAC, response))
        return false;

    stringstream ss;
    for(uint8_t i = CMD_LEN + 2; i < response.size(); i++)
    {
        uint16_t value = (uint16_t)response[i] & 0xFF;
        ss <<std::hex<<value;
        if(i == (response.size() - 1))
            continue;
        ss << ":";
    }
    mac = ss.str();
    return true;
}

bool pavo2::pavo2_driver::set_echo_mode(bool en)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_ECHO_MODE;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd,0,send_len);
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    if(en)
        send_cmd[send_len - 1] = 0x01;
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_echo_mode(bool& en)
{
    return get_cmd_value(CMD_ECHO_MODE, en);
}

bool pavo2::pavo2_driver::set_outdoor_mode(bool en)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_OUTDOOR;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd,0,send_len);
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    if(en)
        send_cmd[send_len - 1] = 0x01;
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_outdoor_mode(bool& en)
{
    return get_cmd_value(CMD_OUTDOOR, en);
}

bool pavo2::pavo2_driver::set_calibrate_horizontal_angle(uint32_t angle)
{
    //0 < angle < 36000
    if(angle >= 36000)
        return false;

    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_CAL_HOR_ANGLE;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);
    memset(send_cmd,0,send_len);
    //set the content
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;

    send_cmd[CMD_LEN] = 0xFF & (angle >> 24);
    send_cmd[CMD_LEN + 1] = 0xFF & (angle >> 16);
    send_cmd[CMD_LEN + 2] = 0xFF & (angle >> 8);
    send_cmd[CMD_LEN + 3] = 0xFF & (angle);
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_calibrate_horizontal_angle(uint32_t& angle)
{
    return get_cmd_value(CMD_CAL_HOR_ANGLE, angle);
}

bool pavo2::pavo2_driver::get_max_angle_distance(uint32_t & val)
{
    return get_cmd_value(CMD_MAX_DISTANCE, val);
}

std::string & pavo2::pavo2_driver::TrimSpace(std::string & str)
{
    if (str.empty())
    {
        return str;
    }
    str.erase(0, str.find_first_not_of(" "));  //trim white space
    str.erase(str.find_last_not_of(" ") + 1);

    str.erase(0, str.find_first_not_of("\t"));  //trim tab
    str.erase(str.find_last_not_of("\t") + 1);

    return str;
}

bool pavo2::pavo2_driver::string2Byte(const std::string & ip_str, unsigned char * ip_bytes)
{
    if (ip_str.empty())  //empty string
        return false;

    if (count(ip_str.begin(), ip_str.end(), '.') != 3)
        return false;

    std::string ip_str_copy(ip_str);
    TrimSpace(ip_str_copy); //remove leading and tail space

    std::string str_tmp;
    std::size_t prev_pos = 0;

    int dot_num = 0;
    int byte_single = 0;
    char tmp_bytes[4];

    for (std::size_t i = 0; i < ip_str_copy.length(); i++)
    {
        if (ip_str_copy[i] == '.')
        {
            if (dot_num++ > 3)
                return false;

            str_tmp = ip_str_copy.substr(prev_pos, i - prev_pos);
            prev_pos = i + 1;

            byte_single = atoi(str_tmp.c_str());  //invalid value
            if (byte_single > 255)
                return false;
            tmp_bytes[dot_num - 1] = static_cast<char>(byte_single);

            continue;
        }
        if ((ip_str_copy[i] < '0') || (ip_str_copy[i] > '9')) //invalid character
            return false;

    }

    str_tmp = ip_str_copy.substr(prev_pos);
    byte_single = atoi(str_tmp.c_str());
    tmp_bytes[dot_num] = static_cast<char>(byte_single);

    memcpy(ip_bytes, tmp_bytes, 4);

    return true;
}

bool pavo2::pavo2_driver::bytes2String(std::string & ip_str, const unsigned char * ip_bytes)
{
    if (ip_bytes == 0)
        return false;

    ip_str = std::to_string(static_cast<unsigned char>(ip_bytes[0])) + "." +
        std::to_string(static_cast<unsigned char>(ip_bytes[1])) + "." +
        std::to_string(static_cast<unsigned char>(ip_bytes[2])) + "." +
        std::to_string(static_cast<unsigned char>(ip_bytes[3]));
    return true;
}



bool pavo2::pavo2_driver::set_warn_angle_range(uint16_t start,uint16_t end)
{
    //ANGLE_RANGE_MIN <= start < end <= ANGLE_RANGE_MAX
    if(end > ANGLE_RANGE_MAX || start >= end)
        return false;

    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_CAL_WARN_ANGLE_RANGE;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd,0,send_len);
    //set the content
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_cmd[CMD_LEN] = 0xFF & (end >> 8);
    send_cmd[CMD_LEN + 1] = 0xFF & (end);
    send_cmd[CMD_LEN + 2] = 0xFF & (start >> 8);
    send_cmd[CMD_LEN + 3] = 0xFF & (start);
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_warn_angle_range(uint16_t& start,uint16_t& end)
{
    return get_cmd_value(CMD_CAL_WARN_ANGLE_RANGE, start, end);
}

bool pavo2::pavo2_driver::set_warn_intensity_distance(uint16_t distance,uint16_t intensity)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_CAL_WARN_INTENSITY_DIS;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd,0,send_len);
    //set the content
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_cmd[CMD_LEN] = 0xFF & (distance >> 8);
    send_cmd[CMD_LEN + 1] = 0xFF & (distance);
    send_cmd[CMD_LEN + 2] = 0xFF & (intensity >> 8);
    send_cmd[CMD_LEN + 3] = 0xFF & (intensity);
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_warn_intensity_distance(uint16_t& distance,uint16_t& intensity)
{
    return get_cmd_value(CMD_CAL_WARN_INTENSITY_DIS, intensity, distance);
}

bool pavo2::pavo2_driver::set_warn_point_number(uint16_t number)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_CAL_WARN_DOT_NUMBER;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd,0,send_len);
    //set the content
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_cmd[CMD_LEN] = 0xFF & (number >> 8);
    send_cmd[CMD_LEN + 1] = 0xFF & (number);
    //set the send len
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_warn_point_number(uint16_t& number)
{
    return get_cmd_value(CMD_CAL_WARN_DOT_NUMBER, number);
}

bool pavo2::pavo2_driver::enable_ptp(bool en)
{
    unsigned char send_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_ENABLE_PTP;
    uint16_t send_len = sizeof(send_cmd) / sizeof(unsigned char);;
    memset(send_cmd, 0, send_len);
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_SET;
    send_len = CMD_LEN + PAVO2_CMD_ARG_LEN[cmd_type];
    if (en)
        send_cmd[send_len - 1] = 0x01;
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, send_len))
        return false;
    return true;
}

bool pavo2::pavo2_driver::is_ptp_enabled(bool &en)
{
    return get_cmd_value(CMD_ENABLE_PTP, en);
}

bool pavo2::pavo2_driver::get_heartbeat()
{
    unsigned char send_cmd[8];
    unsigned char recv_cmd[8];
    PAVO2_CMD_INDEX cmd_type = CMD_OS_VER;
    uint16_t recv_len = sizeof(recv_cmd) / sizeof(unsigned char);
    memcpy(send_cmd,PAVO2_CMD[cmd_type],CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_GET;
    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd,CMD_LEN))
        return false;
    //recvice the cmd
    if(!handle_packet_ptr_->recvCMD(cmd_type,recv_cmd,recv_len))
        return false;
    //check the type and arg len
    return check_cmd(cmd_type,recv_cmd,recv_len);
}

bool pavo2::pavo2_driver::check_cmd(PAVO2_CMD_INDEX cmd, unsigned char * content, uint16_t size)
{
    content[CMD_SET_GET_INDEX] = 0x00;
    if (size < CMD_LEN)
        return false;
    if (memcmp(content, PAVO2_CMD[cmd], CMD_LEN))
        return false;
    uint16_t arg_len;
    arg_len = size - CMD_LEN;
    if (arg_len != PAVO2_CMD_ARG_LEN[cmd])
        return false;
    return true;
}

bool pavo2::pavo2_driver::get_cmd(PAVO2_CMD_INDEX cmd_type, std::string& response)
{
    unsigned char send_cmd[8];
    unsigned char recv_cmd[256];

    uint16_t recv_len = sizeof(recv_cmd) / sizeof(unsigned char);
    memcpy(send_cmd, PAVO2_CMD[cmd_type], CMD_LEN);
    send_cmd[CMD_SET_GET_INDEX] = CMD_GET;

    //send the cmd
    if(!handle_packet_ptr_->sendCMD(send_cmd, CMD_LEN))
        return false;
    //recvice the cmd
    if(!handle_packet_ptr_->recvCMD(cmd_type, recv_cmd, recv_len))
        return false;

    //check the type and arg len
    if(!check_cmd(cmd_type, recv_cmd, recv_len))
        return false;

    response = std::string((char*)&recv_cmd[0], recv_len);
    return true;
}

bool pavo2::pavo2_driver::get_cmd_value(PAVO2_CMD_INDEX cmd_type, std::string& response)
{
    std::string tmp_str;
    if(!get_cmd(cmd_type, tmp_str))
        return false;

    stringstream ss;
    for (uint8_t i = CMD_LEN; i < tmp_str.size(); i++)
    {
        uint16_t value = ((uint16_t)tmp_str[i]) & 0x00FF;
        ss << std::hex << setw(2) << setfill('0') << setiosflags(ios::uppercase) << value;
    }
    response = ss.str();
    return true;
}

bool pavo2::pavo2_driver::get_cmd_value(PAVO2_CMD_INDEX cmd_type, const std::string& del, std::string& response)
{
    std::string tmp_str;
    if(!get_cmd(cmd_type, tmp_str))
        return false;

    stringstream ss;
    for (uint8_t i = CMD_LEN; i < tmp_str.size(); i++)
    {
        uint16_t value = ((uint16_t)tmp_str[i]) & 0x00FF;
        ss << value;
        if (i == (tmp_str.size() - 1))
            break;
        ss << del;
    }
    response = ss.str();
    return true;
}

bool pavo2::pavo2_driver::get_cmd_value(PAVO2_CMD_INDEX cmd_type, bool& en)
{
    std::string tmp_str;
    if(!get_cmd(cmd_type, tmp_str))
        return false;

    //check the value
    if (tmp_str.back())
    {
        en = true;
    }
    else
    {
        en = false;
    }
    return true;
}

bool pavo2::pavo2_driver::get_cmd_value(PAVO2_CMD_INDEX cmd_type, uint32_t& val)
{
    std::string response;
    if(!get_cmd(cmd_type, response))
        return false;
    val = ((uint32_t)response[CMD_LEN + 3] & 0xFF) | (((uint32_t)response[CMD_LEN + 2] & 0xFF) << 8)
            | (((uint32_t)response[CMD_LEN + 1] & 0xFF) << 16) | (((uint32_t)response[CMD_LEN] & 0xFF) << 24);
    return true;
}

//left:bytes 0-1, right:bytes 2-3; big endian
bool pavo2::pavo2_driver::get_cmd_value(PAVO2_CMD_INDEX cmd_type, uint16_t& left, uint16_t& right)
{
    uint32_t tmp_val;
    if(!get_cmd_value(cmd_type, tmp_val))
        return false;

    left = (uint16_t) ((tmp_val & 0xFFFF0000) >> 16);
    right = (uint16_t) (tmp_val & 0x0000FFFF);
    return true;
}

bool pavo2::pavo2_driver::get_cmd_value(PAVO2_CMD_INDEX cmd_type, uint16_t& val)
{
    uint32_t tmp_val;
    if(!get_cmd_value(cmd_type, tmp_val))
        return false;
    val = tmp_val & 0xFFFF;
    return true;
}

bool pavo2::pavo2_driver::get_cmd_value(PAVO2_CMD_INDEX cmd_type, uint8_t& val)
{
    uint32_t tmp_val;
    if(!get_cmd_value(cmd_type, tmp_val))
        return false;
    val = tmp_val & 0xFF;
    return true;
}
