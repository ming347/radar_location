#ifndef __PAVO2_TYPES_H__
#define __PAVO2_TYPES_H__

#include <cstdint>
#include <vector>
#include "boost/endian/buffers.hpp"

using namespace std;
using namespace boost::endian;

typedef struct pavo_response_scan
{
    uint16_t angle;
    uint16_t distance;
    uint16_t intensity;
}  pavo_response_scan_t;

typedef struct pavo_point_cloud_scan
{
    uint32_t packet_id;
    bool ptp_en;
    uint16_t process_delay;
    uint16_t angle_resolution;
    uint16_t start_angle;
    uint16_t end_angle;
    vector<pavo_response_scan_t> data;
    uint64_t time_stamp;
} pavo_point_cloud_scan_t;

typedef struct pavo_response_pcd
{
    double x;
    double y;
    double z;  //fixed as 0 for single-laser device
    uint16_t  intensity;
}  pavo_response_pcd_t;


typedef struct pavo_packet_info_pcd
{
    vector<pavo_response_pcd_t> vec_buff;
    uint32_t time_stamp;
    uint32_t time_delay;
}pavo_packet_info_pcd_t;

typedef struct pavo_packet_info_scan
{
    vector<pavo_response_scan_t> vec_buff;
    uint32_t time_stamp;
    uint32_t time_delay;
}pavo_packet_info_scan_t;

typedef struct pavo_ptp_deviation
{
    int64_t last_sync_time;
    int64_t time_offset;
}pavo_ptp_deviation_t;

typedef struct protocol_header{
    big_uint32_buf_t start_tag_1;
    big_uint32_buf_t start_tag_2;
    big_uint8_buf_t version;
    big_uint24_buf_t reserved;
    big_uint32_buf_t data_len;
}  protocol_header_t;


typedef struct point_cloud_header{
    big_uint32_buf_t data_tag;
    big_uint32_buf_t packet_id;
    big_uint8_buf_t reserver;
    big_uint8_buf_t ptp_en;
    big_uint16_buf_t process_delay;
    big_uint16_buf_t data_type;
    big_uint16_buf_t angle_resolution;
    big_uint16_buf_t start_angle;
    big_uint16_buf_t end_angle;
}  point_cloud_header_t;

//intensity, distance
typedef struct point_cloud_pointA{
    big_uint16_buf_t intensity;
    big_uint16_buf_t distance;
}  point_cloud_pointA_t;

typedef struct point_cloud_pointB{
    big_uint16_buf_t distance;
}  point_cloud_pointB_t;

typedef struct point_cloud_packet{
    point_cloud_header_t header;
    big_uint32_buf_t data_payload; //just a place holder
}  point_cloud_packet_t;

typedef struct pavo_packet_full_scan
{
    point_cloud_header_t header;
    vector<pavo_response_scan_t> data;
    uint32_t timestamp_h;
    uint32_t timestamp_l;
} pavo_packet_full_scan_t;


//when the distance is 0 ,set the output value is 0 or 50000(100m) that is out of the valid range 
#define DISTANCE_ZERO 0
#if DISTANCE_ZERO
const int distance_max = 50000; //100m
#else
const int distance_max = 0; //0m
#endif

#endif //__PAVO2_TYPES_H__
