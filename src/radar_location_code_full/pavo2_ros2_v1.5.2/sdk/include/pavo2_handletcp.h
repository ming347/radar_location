#ifndef __PAVO2_HANDLETCP_H__
#define __PAVO2_HANDLETCP_H__

#include <vector>
#include "pavo2_handle.h"
#include "pavo2_common.h"

namespace pavo2
{
    class pavo_driver;
    class NetConnectTCP;
    class HandlePacketTCP :public HandlePacket
    {
    public:
        HandlePacketTCP(NetConnectTCP * conn_ptr);
        virtual ~HandlePacketTCP();
        virtual bool recvData(pavo_response_scan_t* data_buffer, uint16_t& count, uint32_t &time_stamp, uint16_t time_out = 0);
        virtual bool recvData(std::vector<pavo_response_scan_t>& vec_buff, uint32_t &time_stamp, uint16_t time_out = 0);
        virtual bool recvData(pavo_packet_info_scan_t& packet_info_scan, uint16_t time_out = 0);
        virtual bool recvData(pavo_packet_full_scan_t& full_scan,uint16_t time_out = 0);
        virtual bool recvData(pavo_point_cloud_scan_t& scan,uint16_t time_out = 0);
        virtual bool recvPtpDeviation(pavo_ptp_deviation_t& ptp_dev,uint16_t time_out = 0);
        virtual bool recvCMD(PAVO2_CMD_INDEX cmd,unsigned char * content, uint16_t& count, uint16_t time_out=0);
        virtual bool sendCMD(unsigned char * content, uint16_t size);
    protected:
    private:
        bool enable_Unlock(bool val);
        NetConnectTCP * conn_;
    };
}
#endif //__PAVO2_HANDLETCP_H__
